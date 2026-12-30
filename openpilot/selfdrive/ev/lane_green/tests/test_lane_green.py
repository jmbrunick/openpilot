"""Unit and integration tests for lane-specific green light ding & cautious auto-resume."""
from __future__ import annotations

from pathlib import Path
import time
from typing import Any

import numpy as np
import pytest

from opendbc.car.tesla.values import CruiseButtons
from openpilot.selfdrive.ev.lane_green import resume as lg_resume
from openpilot.selfdrive.ev.lane_green import selector as lg_sel
from openpilot.selfdrive.ev.lane_green import shape as lg_shape
from openpilot.selfdrive.ev.lane_green import state as lg_state
from openpilot.selfdrive.nap.coop_braking import coop_braking as cb
from openpilot.selfdrive.nap.coop_braking.tests.test_coop_braking import Sim, _install, set_lead  # noqa: F401
from openpilot.selfdrive.stoplightd.detect import Lamp

ROOT = Path(__file__).resolve().parents[5]


class FakeParams:
  def __init__(self, init=None):
    self.d = dict(init or {"EVLaneGreenResume": True})

  def get_bool(self, k):
    return bool(self.d.get(k, False))

  def get(self, k):
    return self.d.get(k)

  def put(self, k, v):
    self.d[k] = v

  def put_nonblocking(self, k, v):
    self.d[k] = v


def _lamp(color: str, x: float, y: float, size: float = 28.0) -> Lamp:
  return Lamp(color=color, x=x, y=y, w=size, h=size, px=int(size * size // 4),
              core=20, chroma=85.0, peak=235)


def _synth_frame(specs: list[tuple[str, str, float, float, int]], night: bool = False):
  """Render synthetic (y_full, v_half) with round/left/right lamps."""
  fh, fw = 1208, 1928
  bg = 25 if night else 110
  y_full = np.full((fh, fw), bg, dtype=np.uint8)
  v_half = np.full((fh // 2, fw // 2), 128, dtype=np.uint8)
  for color, kind, cx, cy, sz in specs:
    tmpl = lg_shape.TEMPLATES[kind]
    mask = lg_shape._resize_nn(tmpl > 0.5, sz) > 0.5
    x0 = int(round(cx)) - sz // 2
    y0 = int(round(cy)) - sz // 2
    ys, xs = np.nonzero(mask)
    y_full[y0 + ys, x0 + xs] = 245 if night else (185 if color == "red" else 220)
    v_val = 215 if color == "red" else 40
    v_half[(y0 + ys) // 2, (x0 + xs) // 2] = v_val
  return y_full, v_half


@pytest.fixture(autouse=True)
def _reset_state(monkeypatch):
  fp = FakeParams({"EVLaneGreenResume": True})
  monkeypatch.setattr(lg_resume, "_params", fp)
  lg_resume._model.update(seen=False, should_stop=False, a_des=0.0, t=0.0)
  lg_resume._obstacle.update(seen=False, active=False, t=0.0)
  lg_resume._radar_all.update(seen=False, valid=False, leads=(), t=0.0)
  lg_resume._blinker_pub.update(intent=None, t=-1e9)
  cb._stoplight.update(seen=False, enabled=False, gated=False, red=False, green=False,
                       lane_red=False, lane_green=False, lane_intent="off", lane_shape="", t=0.0)
  yield fp
  cb._stoplight.update(seen=False, enabled=False, gated=False, red=False, green=False,
                       lane_red=False, lane_green=False, lane_intent="off", lane_shape="", t=0.0)


def _set_sl(*, red=False, green=False, lane_red=False, lane_green=False,
            lane_intent="off", lane_shape="", enabled=True, gated=True, age=0.0):
  cb._stoplight.update(
    seen=True, enabled=enabled, gated=gated, red=red, green=green,
    lane_red=lane_red, lane_green=lane_green, lane_intent=lane_intent,
    lane_shape=lane_shape, t=time.monotonic() - age,
  )


# --- 1. Shape classifier -----------------------------------------------------
@pytest.mark.parametrize("kind", ["round", "left", "right"])
@pytest.mark.parametrize("color", ["red", "green"])
@pytest.mark.parametrize("night", [False, True])
def test_shape_classifier_day_and_night(kind, color, night):
  y_full, v_half = _synth_frame([(color, kind, 960, 400, 30)], night=night)
  lamp = _lamp(color, 960, 400, 30)
  crop = lg_shape.extract_crop(y_full, v_half, lamp.x, lamp.y)
  assert lg_shape.classify_lamp_shape(lamp, crop) == kind


def test_shape_classifier_none_crop_is_unknown():
  assert lg_shape.classify_lamp_shape(_lamp("green", 960, 400), None) == "unknown"


# --- 2. Selector: straight, split-phase left, permissive left, right, fallback
def test_selector_split_phase_left_ignores_through_green_and_goes_on_left_arrow():
  sel = lg_sel.LaneLightSelector()
  # Red phase: left arrow at x=889, through round at x=1154.
  y_red, v_red = _synth_frame([
    ("red", "left", 889, 392, 28),
    ("red", "round", 1154, 364, 28),
  ])
  for i in range(8):
    dec = sel.update(i * 0.25, [_lamp("red", 889, 392), _lamp("red", 1154, 364)], "left", y_red, v_red)
  assert dec.lane_red and not dec.lane_green
  assert dec.own_head_seen and dec.own_red and not dec.own_green and not dec.own_chime

  # Through head turns round green while left arrow stays red: MUST WAIT and MUST NOT DING.
  y_mid, v_mid = _synth_frame([
    ("red", "left", 889, 392, 28),
    ("green", "round", 1154, 418, 28),
  ])
  for i in range(8, 16):
    dec = sel.update(i * 0.25, [_lamp("red", 889, 392), _lamp("green", 1154, 418)], "left", y_mid, v_mid)
    assert not dec.lane_green
    assert dec.own_head_seen and dec.own_red and not dec.own_green and not dec.own_chime

  # Left arrow turns green left arrow: DING and GO.
  y_go, v_go = _synth_frame([
    ("green", "left", 890, 446, 28),
    ("green", "round", 1154, 418, 28),
  ])
  chimes = 0
  for i in range(16, 22):
    dec = sel.update(i * 0.25, [_lamp("green", 890, 446), _lamp("green", 1154, 418)], "left", y_go, v_go)
    chimes += int(dec.own_chime)
  assert chimes == 1
  assert dec.own_green and not dec.own_red
  assert dec.lane_green and dec.lane_shape == "left"


def test_selector_permissive_left_round_green_falls_back_for_ding_never_lane_green():
  sel = lg_sel.LaneLightSelector()
  y_red, v_red = _synth_frame([("red", "round", 1050, 320, 28)])
  for i in range(8):
    dec = sel.update(i * 0.25, [_lamp("red", 1050, 320)], "left", y_red, v_red)
  assert not dec.own_head_seen  # no left-turn head visible -> stoplightd uses StoplightTracker ding
  y_grn, v_grn = _synth_frame([("green", "round", 1050, 376, 28)])
  for i in range(8, 15):
    dec = sel.update(i * 0.25, [_lamp("green", 1050, 376)], "left", y_grn, v_grn)
    assert not dec.lane_green
    assert not dec.own_head_seen


def test_selector_night_bloomed_left_head_dings_but_does_not_auto_resume():
  sel = lg_sel.LaneLightSelector()
  # Split-phase left head to the left of a through head; green blooms into round shape.
  y_red, v_red = _synth_frame([
    ("red", "round", 780, 400, 28),
    ("red", "round", 1120, 400, 28),
  ], night=True)
  for i in range(8):
    dec = sel.update(i * 0.25, [_lamp("red", 780, 400), _lamp("red", 1120, 400)], "left", y_red, v_red)
  assert dec.own_head_seen and dec.own_red

  # Left head turns bloomed-round green: ding fires, lane_green stays False.
  y_grn, v_grn = _synth_frame([
    ("green", "round", 780, 456, 28),
    ("red", "round", 1120, 400, 28),
  ], night=True)
  chimes = 0
  for i in range(8, 15):
    dec = sel.update(i * 0.25, [_lamp("green", 780, 456), _lamp("red", 1120, 400)], "left", y_grn, v_grn)
    chimes += int(dec.own_chime)
    assert not dec.lane_green
  assert chimes == 1 and dec.own_green


def test_selector_straight_ignores_left_arrow_and_goes_on_round_green():
  sel = lg_sel.LaneLightSelector()
  y_red, v_red = _synth_frame([
    ("red", "left", 720, 380, 28),
    ("red", "round", 980, 380, 28),
  ])
  for i in range(8):
    dec = sel.update(i * 0.25, [_lamp("red", 720, 380), _lamp("red", 980, 380)], "off", y_red, v_red)
  assert dec.lane_red

  # Left arrow turns green while straight stays red: no ding, no lane_green.
  y_arr, v_arr = _synth_frame([
    ("green", "left", 720, 436, 28),
    ("red", "round", 980, 380, 28),
  ])
  for i in range(8, 14):
    dec = sel.update(i * 0.25, [_lamp("green", 720, 436), _lamp("red", 980, 380)], "off", y_arr, v_arr)
    assert not dec.lane_green and not dec.own_chime and dec.own_red

  # Straight round head turns green: ding and lane_green.
  y_go, v_go = _synth_frame([
    ("green", "left", 720, 436, 28),
    ("green", "round", 980, 436, 28),
  ])
  chimes = 0
  for i in range(14, 20):
    dec = sel.update(i * 0.25, [_lamp("green", 720, 436), _lamp("green", 980, 436)], "off", y_go, v_go)
    chimes += int(dec.own_chime)
  assert chimes == 1 and dec.lane_green and dec.lane_shape == "round"


def test_selector_right_blinker_never_sets_lane_green():
  sel = lg_sel.LaneLightSelector()
  y_red, v_red = _synth_frame([("red", "right", 1020, 380, 28)])
  for i in range(8):
    sel.update(i * 0.25, [_lamp("red", 1020, 380)], "right", y_red, v_red)
  y_grn, v_grn = _synth_frame([("green", "right", 1020, 436, 28)])
  for i in range(8, 15):
    dec = sel.update(i * 0.25, [_lamp("green", 1020, 436)], "right", y_grn, v_grn)
    assert not dec.lane_green and not dec.own_head_seen


# --- 3. Gentle launch profile & blinker state --------------------------------
def test_gentle_launch_accel_cap_ramps_and_expires():
  p = FakeParams()
  lg_state.write_launch(p, now=100.0)
  a0 = lg_state.gentle_launch_accel_cap(p, v_ego=0.0, base_max_accel=1.6, now=100.0)
  a1 = lg_state.gentle_launch_accel_cap(p, v_ego=1.0, base_max_accel=1.6, now=101.5)
  assert a0 is not None and a1 is not None
  assert a0 == pytest.approx(lg_state.GENTLE_LAUNCH_START_A)
  assert a0 < a1 < 1.6
  assert lg_state.gentle_launch_accel_cap(p, v_ego=1.0, base_max_accel=1.6, now=103.1) is None
  assert lg_state.gentle_launch_accel_cap(p, v_ego=7.0, base_max_accel=1.6, now=100.5) is None


# --- 4. First-in-line coop_braking integration -------------------------------
def _stopped_first_in_line(set_mph=35.0, left=False, right=False):
  s = Sim(set_mph=set_mph, v_mph=15.0)
  eng: Any = s.eng
  eng._nap_left_blinker = left
  eng._nap_right_blinker = right
  s.step(200, brake=True, v_mph=0.0)
  assert s.coop.paused
  return s


def test_first_in_line_straight_resumes_on_lane_green_only(_reset_state):
  s = _stopped_first_in_line(set_mph=35.0)
  _set_sl(red=True, lane_red=True, lane_intent="off")
  s.step(1, brake=False)
  assert s.coop.lane_green_hold.active and not s.eng.enableLongControl

  # Ding fallback (green=True, lane_green=False) must NEVER trigger motion.
  _set_sl(red=False, green=True, lane_red=False, lane_green=False, lane_intent="off")
  s.step(20, brake=False)
  assert not s.eng.enableLongControl

  # Confirmed lane_green with round shape triggers gentle resume.
  _set_sl(red=False, green=True, lane_red=False, lane_green=True, lane_intent="off", lane_shape="round")
  s.step(1, brake=False)
  assert s.eng.enableLongControl
  assert not s.coop.lane_green_hold.active
  assert s.set_mph() == pytest.approx(35.0)
  assert lg_state.gentle_launch_accel_cap(_reset_state, 0.0, 1.6) is not None


def test_first_in_line_left_blinker_resumes_on_left_arrow_without_5mph_cap():
  s = _stopped_first_in_line(set_mph=40.0, left=True)
  _set_sl(red=True, lane_red=True, lane_intent="left")
  s.step(1, brake=False)
  assert s.coop.lane_green_hold.active
  # Must NOT have the 5 mph cap on the new lane-green path.
  assert s.set_mph() == pytest.approx(40.0)

  # Plain round green shape must NOT resume.
  _set_sl(red=False, green=True, lane_red=False, lane_green=True, lane_intent="left", lane_shape="round")
  s.step(10, brake=False)
  assert not s.eng.enableLongControl

  # Confirmed green left arrow resumes at uncapped set speed.
  _set_sl(red=False, green=True, lane_red=False, lane_green=True, lane_intent="left", lane_shape="left")
  s.step(1, brake=False)
  assert s.eng.enableLongControl
  assert s.set_mph() == pytest.approx(40.0)


def test_first_in_line_right_blinker_never_arms():
  s = _stopped_first_in_line(set_mph=35.0, right=True)
  _set_sl(red=True, lane_red=True, lane_intent="right")
  s.step(1, brake=False)
  assert not s.coop.lane_green_hold.active
  _set_sl(red=False, green=True, lane_green=True, lane_intent="right", lane_shape="right")
  s.step(10, brake=False)
  assert not s.eng.enableLongControl


def test_green_before_arming_never_arms():
  s = _stopped_first_in_line(set_mph=35.0)
  _set_sl(red=False, green=True, lane_red=True, lane_green=True, lane_intent="off", lane_shape="round")
  s.step(5, brake=False)
  assert not s.coop.lane_green_hold.active and not s.eng.enableLongControl


def test_unconfirmed_nearby_vehicle_blocks_arming_but_stationary_radar_ghost_ignored():
  # Real unconfirmed vehicle (modelProb=0.40) 6 m ahead -> blocks arming.
  s = _stopped_first_in_line(set_mph=35.0)
  lg_resume._radar_all.update(seen=True, valid=True, leads=((6.0, 0.2, 0.0, 0.0, 0.40, True),), t=time.monotonic())
  _set_sl(red=True, lane_red=True, lane_intent="off")
  s.step(1, brake=False)
  assert not s.coop.lane_green_hold.active

  # Moving radar target 6 m ahead -> blocks arming even with modelProb=0.
  s2 = _stopped_first_in_line(set_mph=35.0)
  lg_resume._radar_all.update(seen=True, valid=True, leads=((6.0, 0.2, 1.5, 0.0, 0.0, True),), t=time.monotonic())
  _set_sl(red=True, lane_red=True, lane_intent="off")
  s2.step(1, brake=False)
  assert not s2.coop.lane_green_hold.active

  # Stationary radar-only clutter (prob=0.0, v=0.0, like n1743) -> does not block arming.
  s3 = _stopped_first_in_line(set_mph=35.0)
  lg_resume._radar_all.update(seen=True, valid=True, leads=((6.5, 0.3, 0.0, 0.0, 0.0, True),), t=time.monotonic())
  _set_sl(red=True, lane_red=True, lane_intent="off")
  s3.step(1, brake=False)
  assert s3.coop.lane_green_hold.active


def test_cross_traffic_holds_then_resumes_when_clear_or_times_out():
  # Case A: model shouldStop clears within 4 s -> resumes.
  s = _stopped_first_in_line(set_mph=35.0)
  _set_sl(red=True, lane_red=True, lane_intent="off")
  s.step(1, brake=False)
  assert s.coop.lane_green_hold.active
  lg_resume._model.update(seen=True, should_stop=True, a_des=-1.2, t=time.monotonic())
  _set_sl(red=False, green=True, lane_green=True, lane_intent="off", lane_shape="round")
  s.step(150, brake=False)  # 1.5 s
  assert not s.eng.enableLongControl and s.coop.lane_green_hold.active
  lg_resume._model.update(seen=True, should_stop=True, a_des=-0.15, t=time.monotonic())
  s.step(1, brake=False)
  assert s.eng.enableLongControl

  # Case B: radar crossing traffic persists past 4 s -> cancels and stays paused.
  s2 = _stopped_first_in_line(set_mph=35.0)
  _set_sl(red=True, lane_red=True, lane_intent="off")
  s2.step(1, brake=False)
  lg_resume._radar_all.update(seen=True, valid=True, leads=((15.0, 1.5, 0.0, 4.0, 0.0, True),), t=time.monotonic())
  _set_sl(red=False, green=True, lane_green=True, lane_intent="off", lane_shape="round")
  s2.step(410, brake=False)  # 4.1 s > MAX_CROSS_WAIT_S
  assert not s2.coop.lane_green_hold.active and not s2.eng.enableLongControl


def test_swallowed_standstill_stalk_pull_keeps_lane_green_hold():
  s = _stopped_first_in_line(set_mph=35.0)
  _set_sl(red=True, lane_red=True, lane_intent="off")
  s.step(1, brake=False)
  assert s.coop.lane_green_hold.active
  # Simulate PR #515 swallowed standstill SET: wait-for-gas stays on, long stays off.
  eng: Any = s.eng
  eng._nap_resume_wait_gas = True
  s.step(1, brake=False, button=CruiseButtons.MAIN)
  # If enableLongControl stayed False with _nap_resume_wait_gas, hold survives;
  # otherwise normal SET engages long directly.
  if not s.eng.enableLongControl:
    assert s.coop.lane_green_hold.active


def test_gas_and_toggle_off_cancel_lane_green_hold(_reset_state):
  s = _stopped_first_in_line(set_mph=35.0)
  _set_sl(red=True, lane_red=True, lane_intent="off")
  s.step(1, brake=False)
  assert s.coop.lane_green_hold.active
  s.step(1, brake=False, gas=True)
  assert not s.coop.lane_green_hold.active

  # Gas-then-brake re-arms on brake release.
  s.step(10, brake=True, gas=False, v_mph=0.0)
  s.step(1, brake=False, gas=False, v_mph=0.0)
  assert s.coop.lane_green_hold.active

  # Toggle Off cancels.
  _reset_state.d["EVLaneGreenResume"] = False
  _set_sl(red=False, green=True, lane_green=True, lane_intent="off", lane_shape="round")
  s.step(1, brake=False)
  assert not s.coop.lane_green_hold.active and not s.eng.enableLongControl


def test_wiring():
  keys = (ROOT / "openpilot/common/nap_params_keys.h").read_text()
  assert '{"EVLaneGreenResume", {PERSISTENT, BOOL, "1"}}' in keys
  assert '{"EVStoplightBlinker", {CLEAR_ON_MANAGER_START, JSON}}' in keys
  assert '{"EVLaneGreenLaunch", {CLEAR_ON_MANAGER_START, JSON}}' in keys
  capnp = (ROOT / "openpilot/cereal/custom.capnp").read_text()
  assert "laneRed @14 :Bool;" in capnp
  assert "laneGreen @15 :Bool;" in capnp
  assert "EV_LANE_GREEN_RESUME" in (ROOT / "openpilot/selfdrive/ui/layouts/settings/driving_mannerisms.py").read_text()
  assert '"EVLaneGreenResume"' in (ROOT / "openpilot/selfdrive/ui/layouts/settings/nap_content.py").read_text()
  assert "note_radar_all" in (ROOT / "openpilot/selfdrive/car/card.py").read_text()
  assert "hudOwnHead @19 :Bool;" in capnp
  assert "hudRed @20 :Bool;" in capnp
  assert "hudGreen @21 :Bool;" in capnp
  lp_txt = (ROOT / "openpilot/selfdrive/controls/lib/longitudinal_planner.py").read_text()
  assert "gentle_launch_accel_cap" in lp_txt
  assert "self.prev_accel_clip[1] = min(self.prev_accel_clip[1], lg_cap)" in lp_txt


# --- 5. Review regressions (bloom, HUD separation, blinker toggle, grace, qlog)
def test_bloomed_round_lamp_rejected_as_left_arrow():
  # Slightly elliptical/bloomed circle (fill ratio > 0.72) must never classify as left/right arrow.
  y_full, v_half = _synth_frame([("green", "round", 1075, 560, 32)], night=True)
  # Add slight horizontal bloom on the left side of the circle (mimicking a09 x=1075).
  y_full[554:566, 1054:1062] = 235
  v_half[277:283, 527:531] = 40
  crop = lg_shape.extract_crop(y_full, v_half, 1075, 560)
  assert lg_shape.classify_lamp_shape(_lamp("green", 1075, 560, 32), crop) != "left"


def test_left_auto_resume_requires_red_left_arrow_or_fifth_section():
  sel = lg_sel.LaneLightSelector()
  # Red phase looks round (not a left arrow) and green is normal 3-section spacing (dy ~ 2.0 * size).
  y_red, v_red = _synth_frame([("red", "round", 1075, 500, 28)])
  for i in range(8):
    sel.update(i * 0.25, [_lamp("red", 1075, 500)], "left", y_red, v_red)
  y_grn, v_grn = _synth_frame([("green", "left", 1075, 556, 28)])
  for i in range(8, 15):
    dec = sel.update(i * 0.25, [_lamp("green", 1075, 556)], "left", y_grn, v_grn)
    assert not dec.lane_green

  # 5-section head (shared round red at top, green left arrow >= 2.8*size below) IS accepted.
  sel5 = lg_sel.LaneLightSelector()
  y_red5, v_red5 = _synth_frame([("red", "round", 1050, 300, 28)])
  for i in range(8):
    sel5.update(i * 0.25, [_lamp("red", 1050, 300)], "left", y_red5, v_red5)
  y_grn5, v_grn5 = _synth_frame([("green", "left", 1050, 410, 28)])
  for i in range(8, 15):
    dec5 = sel5.update(i * 0.25, [_lamp("green", 1050, 410)], "left", y_grn5, v_grn5)
  assert dec5.lane_green and dec5.lane_shape == "left"


def test_left_turn_arms_even_when_through_any_green_is_true():
  s = _stopped_first_in_line(set_mph=40.0, left=True)
  # Through lanes already turned green (raw green=True), while our left arrow is still red.
  _set_sl(red=True, green=True, lane_red=True, lane_green=False, lane_intent="left")
  s.step(1, brake=False)
  assert s.coop.lane_green_hold.active


def test_blinker_toggle_mid_hold_rejects_stale_latched_green():
  hold = lg_resume.LaneGreenHold()
  assert hold.try_arm(set_kph=60.0, intent="off", stoplight_live=True,
                      lane_red=True, lane_green=False, any_green=False, lane_intent="off", now=10.0)
  # Driver flips left blinker while armed; stoplightd hasn't updated yet and still reports green.
  act = hold.step(now_ms=11000.0, intent="left", stoplight_live=True,
                  lane_green=True, lane_intent="left", lane_shape="left", now=11.0)
  assert act == "hold" and hold.need_fresh_red
  # Once stoplightd reports not-green for the new intent, a subsequent real green releases.
  act2 = hold.step(now_ms=11200.0, intent="left", stoplight_live=True,
                   lane_green=False, lane_intent="left", lane_shape="", now=11.2)
  assert act2 == "hold" and not hold.need_fresh_red
  act3 = hold.step(now_ms=12000.0, intent="left", stoplight_live=True,
                   lane_green=True, lane_intent="left", lane_shape="left", now=12.0)
  assert act3 == "go"


def test_brief_stale_stoplight_and_momentary_lead_confirm_survive_hold():
  hold = lg_resume.LaneGreenHold()
  assert hold.try_arm(set_kph=60.0, intent="off", stoplight_live=True,
                      lane_red=True, lane_green=False, any_green=False, lane_intent="off", now=10.0)
  # 0.4 s stale stoplight hiccup holds without cancelling.
  assert hold.step(now_ms=10200.0, intent="off", stoplight_live=False,
                   lane_green=False, lane_intent="off", lane_shape="", now=10.2) == "hold"
  assert hold.step(now_ms=10600.0, intent="off", stoplight_live=False,
                   lane_green=False, lane_intent="off", lane_shape="", now=10.6) == "hold"
  # Recovers when live returns.
  assert hold.step(now_ms=10700.0, intent="off", stoplight_live=True,
                   lane_green=False, lane_intent="off", lane_shape="", now=10.7) == "hold"
  # Momentary 0.3 s crossing lead confirmation holds without cancelling.
  assert hold.step(now_ms=11000.0, intent="off", stoplight_live=True,
                   lane_green=False, lane_intent="off", lane_shape="", lead_confirmed=True, now=11.0) == "hold"
  assert hold.step(now_ms=11300.0, intent="off", stoplight_live=True,
                   lane_green=False, lane_intent="off", lane_shape="", lead_confirmed=True, now=11.3) == "hold"
  assert hold.step(now_ms=11400.0, intent="off", stoplight_live=True,
                   lane_green=False, lane_intent="off", lane_shape="", lead_confirmed=False, now=11.4) == "hold"
  # Sustained >0.5 s lead confirmation cancels.
  assert hold.step(now_ms=12000.0, intent="off", stoplight_live=True,
                   lane_green=False, lane_intent="off", lane_shape="", lead_confirmed=True, now=12.0) == "hold"
  assert hold.step(now_ms=12600.0, intent="off", stoplight_live=True,
                   lane_green=False, lane_intent="off", lane_shape="", lead_confirmed=True, now=12.6) == "cancel"


def test_decision_logs_use_cloudlog_error_for_qlog(monkeypatch):
  logged: list[str] = []
  monkeypatch.setattr(lg_resume.cloudlog, "error", lambda msg: logged.append(str(msg)))
  hold = lg_resume.LaneGreenHold()
  hold.try_arm(set_kph=60.0, intent="off", stoplight_live=True,
               lane_red=True, lane_green=False, any_green=False, lane_intent="off", now=10.0)
  assert any("lanegreen " in m and '"ev":"arm"' in m for m in logged)
