import math
from typing import Any

import numpy as np
import pytest

from openpilot.selfdrive.controls.lib import nap_model_speed as nms
from openpilot.selfdrive.ev.flashing_red import departure as dep
from openpilot.selfdrive.ev.flashing_red import placement
from openpilot.selfdrive.ev.flashing_red.detect import FlashingRedDetector, FlashingYellowDetector, LampObs
from openpilot.selfdrive.ev.flashing_red.runtime import FlashingRedWatcher
from openpilot.selfdrive.ev.map_personal import PersonalMapStore
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.nap_stopverify import pathregion as PR

MPH = 0.44704
W, H = 1928, 1208
YUV = {
  "red": (235, 128 - 28, 128 + 105),
  "green": (235, 128 + 35, 128 - 110),
  "yellow": (235, 128 - 85, 128 + 70),
}


class FakeParams:
  def __init__(self, calibrated=True):
    self.d: dict[str, Any] = {"EVFlashingRed": True}
    if calibrated:
      self.d["CalibrationParams"] = b"calibration"

  def get(self, key, return_default=False):
    return self.d.get(key)

  def put(self, key, value):
    self.d[key] = value


def lamp_frame(color=None, d=40.0, alternating=False):
  y = np.full((H // 2, W // 2), 60, np.uint8)
  u = np.full_like(y, 128)
  v = np.full_like(y, 128)
  if color is not None:
    cam = PR.camera_for_width(W)
    assert cam is not None
    head = PR.HEAD_HEIGHT_M - (0.8 if alternating else 0.0)
    px = PR.project(cam, PR.view_from_calib(0.0, 0.0, 0.0), (d, 0.0, 1.22 - head))
    assert px is not None
    cx, cy = px[0] / 2.0, px[1] / 2.0
    r = max(3.0, cam.focal * 0.30 / d / 4.0)
    x0, x1 = int(cx - r - 2), int(cx + r + 3)
    y0, y1 = int(cy - r - 2), int(cy + r + 3)
    yy, xx = np.mgrid[y0:y1, x0:x1]
    disc = (yy - cy) ** 2 + (xx - cx) ** 2 <= r * r
    for plane, value in zip((y, u, v), YUV[color], strict=True):
      plane[y0:y1, x0:x1][disc] = value
  return (y, u, v), W


@pytest.fixture
def env(tmp_path, monkeypatch):
  import openpilot.selfdrive.ev.map_personal as mp
  import openpilot.selfdrive.nap_stopverify.stopverifyd as sd

  path = str(tmp_path / "map_user.sqlite")
  monkeypatch.setattr(mp, "PersonalMapStore", lambda: PersonalMapStore(path))
  monkeypatch.setattr(sd, "calib_from_params", lambda params: (0.0, 0.0, 0.0, 1.22))

  def rows():
    s = PersonalMapStore(path)
    try:
      return s.list_learned_controls()
    finally:
      s.close()

  return rows


def feed(w, color, pattern="flash", hz=10.0, seconds=5.0, high_speed=False):
  lit = lamp_frame(color)
  lower = lamp_frame(color, alternating=True)
  dark = lamp_frame(None)
  steps = max(2, int(round(hz)))
  for k in range(int(seconds * hz)):
    on = (k % steps) < steps / 2
    if pattern == "solid":
      f = lit
    elif pattern == "dropout":
      f = dark if k in (12, 31) else lit
    elif pattern == "alternate":
      f = lit if on else lower
    else:
      f = lit if on else dark
    t = 100.0 + k / hz
    if high_speed:
      w.observe_high_speed(t, f)
      w.publish(t, False)
    else:
      w.publish(t, w.observe(t, f))
  return t


@pytest.mark.parametrize("heading,north,east", [(0.0, 1, 0), (90.0, 0, 1), (180.0, -1, 0), (270.0, 0, -1)])
def test_flashing_red_is_saved_at_the_light(env, heading, north, east):
  p = FakeParams()
  w = FlashingRedWatcher(p)
  w.gps = (45.0, -95.0, heading)
  feed(w, "red")
  rows = env()
  assert len(rows) == 1
  r = rows[0]
  assert r.status == "pending"
  dn = (r.lat - 45.0) * 111320.0
  de = (r.lon + 95.0) * 111320.0 * math.cos(math.radians(45.0))
  forward = dn * north + de * east
  sideways = -dn * east + de * north
  assert forward == pytest.approx(40.0, abs=3.0)
  assert abs(sideways) < 0.01


def test_distance_uses_size_without_calibration(env):
  p = FakeParams(calibrated=False)
  w = FlashingRedWatcher(p)
  w.gps = (45.0, -95.0, 0.0)
  feed(w, "red")
  d, source = placement.estimate_distance(p, w.det)
  assert source == "camera_size"
  assert d == pytest.approx(40.0, abs=4.0)
  assert len(env()) == 1
  assert env()[0].lat > 45.0


def test_distance_fallback_is_still_ahead():
  d, source = placement.estimate_distance(FakeParams(calibrated=False), FlashingRedDetector())
  assert (d, source) == (placement.FALLBACK_M, "fallback")
  lat, lon = placement.place_light(45.0, -95.0, 0.0, d)
  assert lat > 45.0 and lon == pytest.approx(-95.0)


@pytest.mark.parametrize("hz,pattern", [(10.0, "flash"), (10.0, "alternate"), (5.0, "flash"), (5.0, "alternate")])
def test_flashing_yellow_is_detected_and_not_saved(env, hz, pattern):
  p = FakeParams()
  w = FlashingRedWatcher(p)
  w.gps = (45.0, -95.0, 0.0)
  t = feed(w, "yellow", pattern, hz=hz)
  assert w.yellow.confirmed
  assert not w.det.confirmed
  assert dep.flashing_yellow_confirmed(p, t)
  assert not dep.flashing_confirmed(p, t)
  assert not dep.flashing_yellow_confirmed(p, t + 3.1)
  assert env() == []
  w.idle(t + 0.1)
  assert not dep.flashing_yellow_confirmed(p, t + 0.1)


@pytest.mark.parametrize("pattern", ["solid", "dropout"])
def test_solid_yellow_is_not_flashing(env, pattern):
  p = FakeParams()
  w = FlashingRedWatcher(p)
  t = feed(w, "yellow", pattern)
  assert not dep.flashing_yellow_confirmed(p, t)
  assert env() == []


def test_flashing_yellow_ends_when_it_becomes_solid():
  d = FlashingYellowDetector()
  for k in range(40):
    d.update(k / 10.0, [LampObs(900.0, 400.0, 20.0)] if k % 10 < 5 else [])
  assert d.confirmed
  for k in range(40, 60):
    d.update(k / 10.0, [LampObs(900.0, 400.0, 20.0)])
  assert not d.confirmed


def test_irregular_or_slow_yellow_is_not_a_beacon():
  d = FlashingYellowDetector()
  for k in range(120):
    lit = (k % 50) < 25
    assert not d.update(k / 10.0, [LampObs(900.0, 400.0, 20.0)] if lit else [])


def test_flashing_yellow_above_30_mph(env):
  p = FakeParams()
  w = FlashingRedWatcher(p)
  speed = 45.0 * MPH
  assert not w.wants_frame(100.0, speed, True)
  assert w.wants_high_speed_yellow(speed, True)
  assert not w.wants_high_speed_yellow(speed, False)
  t = feed(w, "yellow", hz=5.0, high_speed=True)
  assert dep.flashing_yellow_confirmed(p, t)
  assert not w.det.confirmed
  assert env() == []
  p.d["EVFlashingRed"] = False
  assert not w.wants_frame(110.0, speed, True)
  assert not w.wants_high_speed_yellow(speed, True)


def plan(b, light, flashing_yellow=False, v=12.0, distance=50.0, **kw):
  ts = tuple(ModelConstants.T_IDXS)
  decel = v * v / (2.0 * distance)
  vp = tuple(max(0.0, v - decel * t) for t in ts)
  return b.step(
    nms.BlendInputs(
      dt=0.05,
      v_ego=v,
      v_limit=20.0,
      a_cmd=0.3,
      a_model=-1.0,
      t_plan=ts,
      v_plan=vp,
      ans_req=b.v_req,
      ans_age=0.0,
      ans_light=light,
      ans_light_dist=distance + 15.0,
      flashing_yellow=flashing_yellow,
      **kw,
    )
  )


def test_flashing_yellow_does_not_stop_or_slow():
  b = nms.ModelSpeedBlend()
  for _ in range(60):
    out = plan(b, nms.LIGHT_YELLOW, True)
    assert out.a_ceiling is None
    assert not out.should_stop
    assert out.indication == nms.IND_NONE
  assert out.verify_why == "flashing_yellow"


def test_confirming_flashing_yellow_cancels_the_initial_yellow_stop():
  b = nms.ModelSpeedBlend()
  for _ in range(20):
    out = plan(b, nms.LIGHT_YELLOW)
  assert out.verify_why == "yellow"
  assert out.a_ceiling is not None and out.a_ceiling < 0.0
  out = plan(b, nms.LIGHT_YELLOW, True)
  assert out.a_ceiling is None and not out.should_stop
  assert out.indication == nms.IND_NONE


def test_flashing_yellow_cancels_stop_hold():
  b = nms.ModelSpeedBlend()
  for _ in range(20):
    plan(b, nms.LIGHT_YELLOW)
  plan(b, nms.LIGHT_YELLOW, v=0.0, distance=2.0)
  assert b.stopped
  out = plan(b, nms.LIGHT_NONE, True, v=0.0, distance=2.0)
  assert not out.should_stop and out.a_ceiling is None


def test_solid_yellow_still_stops():
  b = nms.ModelSpeedBlend()
  for _ in range(40):
    out = plan(b, nms.LIGHT_YELLOW, False)
  assert out.verify_state == nms.VERIFY_LIGHT and out.verify_why == "yellow"
  assert out.a_ceiling < 0.0


@pytest.mark.parametrize("already_yellow", [False, True])
def test_red_and_stop_signs_still_win_over_flashing_yellow(already_yellow):
  for light, sign in ((nms.LIGHT_RED, False), (nms.LIGHT_NONE, True)):
    b = nms.ModelSpeedBlend()
    plan(b, nms.LIGHT_NONE)
    if already_yellow:
      plan(b, nms.LIGHT_YELLOW, True)
    for _ in range(30):
      out = plan(b, light, True, ans_stop_sign=sign, ans_sign_dist=50.0)
    assert out.verify_state == (nms.VERIFY_SIGN if sign else nms.VERIFY_LIGHT)
    assert out.a_ceiling is not None and out.a_ceiling < 0.0


def test_mapped_stop_sign_still_stops_at_flashing_yellow():
  b = nms.ModelSpeedBlend()
  for _ in range(40):
    out = plan(b, nms.LIGHT_YELLOW, True, node_kind=nms.NODE_STOP, node_dist=60.0)
  assert out.verify_state == nms.VERIFY_MAP
  assert out.a_ceiling is not None and out.a_ceiling < 0.0


@pytest.mark.parametrize("speed", [7.0 * MPH, 0.5 * MPH])
def test_learner_does_not_save_flashing_yellow(tmp_path, speed):
  from openpilot.selfdrive.ev.learn_stops import ApproachTick, FrameDetection, SlowStopLearner
  from openpilot.selfdrive.ev.map_bundle import KIND_SIGNAL

  s = PersonalMapStore(str(tmp_path / "learn.sqlite"))
  try:
    learner = SlowStopLearner(s, "drive")
    for k in range(6):
      tick = ApproachTick(t=float(k), lat=45.0, lon=-95.0, heading=0.0, speed_ms=speed)
      learner.step(tick, lambda phase: [FrameDetection(KIND_SIGNAL, 0.95, 30.0, 0.0, "flashing_yellow")])
    assert s.list_learned_controls() == []
  finally:
    s.close()
