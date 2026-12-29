"""On-demand stop verification (stopverifyd): lamp colors over the path, request handling, wiring."""
import os

import numpy as np
import pytest

from openpilot.common.basedir import BASEDIR
from openpilot.selfdrive.nap_stopverify import lights as L
from openpilot.selfdrive.nap_stopverify import pathregion as PR
from openpilot.selfdrive.nap_stopverify.verify import CONFIRM_FRAMES, CameraVerifier, blank_out

W, H = 1928, 1208
CALIB = (0.0, 0.0, 0.0, 1.22)
YUV = {  # lamp colour as (Y, U, V) uint8, measured ranges from stoplightd/detect.py and lights.py
  "red": (235, 128 - 28, 128 + 105),
  "green": (235, 128 + 35, 128 - 110),
  "yellow": (235, 128 - 85, 128 + 70),
  "pure_yellow": (226, 128 - 111, 128 + 25),
}


def straight_path():
  xs = np.linspace(0.0, 120.0, 33)
  return PR.path_from_lists(xs, np.zeros_like(xs), np.full_like(xs, 1.22))


def frame_with_lamp(color=None, d=50.0, lateral=0.0, lens_m=0.30):
  """Half-res NV12 planes with one lit lamp where a head over the path at d metres projects."""
  y = np.full((H // 2, W // 2), 60, np.uint8)
  u = np.full((H // 2, W // 2), 128, np.uint8)
  v = np.full((H // 2, W // 2), 128, np.uint8)
  if color is not None:
    cam = PR.camera_for_width(W)
    view = PR.view_from_calib(*CALIB[:3])
    px = PR.project(cam, view, (d, lateral, 1.22 - PR.HEAD_HEIGHT_M))
    assert px is not None
    cx, cy = px[0] / 2.0, px[1] / 2.0
    r = max(2.0, cam.focal * lens_m / d / 4.0)  # half-res radius
    yy, xx = np.mgrid[0:H // 2, 0:W // 2]
    disc = (yy - cy) ** 2 + (xx - cx) ** 2 <= r * r
    yv, uv, vv = YUV[color]
    y[disc], u[disc], v[disc] = yv, uv, vv
  return (y, u, v), W


def frames(color=None, **kw):
  calls = []

  def fn(now):
    calls.append(now)
    return frame_with_lamp(color, **kw), ""
  return fn, calls


@pytest.mark.parametrize("color", ["red", "green", "yellow"])
def test_scan_finds_the_head_over_the_path(color):
  (y, u, v), w = frame_with_lamp(color, d=50.0)
  fl = L.scan(y, u, v, PR.camera_for_width(w), straight_path(), PR.view_from_calib(0.0, 0.0, 0.0))
  assert fl.color == color
  assert 35.0 < fl.hit.dist_m < 70.0


def test_corner_pole_head_counts_a_far_off_one_does_not():
  cam, view = PR.camera_for_width(W), PR.view_from_calib(0.0, 0.0, 0.0)
  (y, u, v), _ = frame_with_lamp("red", d=50.0, lateral=4.5)
  assert L.scan(y, u, v, cam, straight_path(), view).color == "red"  # corner pole beside our lane
  (y, u, v), _ = frame_with_lamp("red", d=50.0, lateral=11.0)
  assert L.scan(y, u, v, cam, straight_path(), view).color == ""  # another road's signal


def test_amber_mask_is_between_yellow_and_red():
  def px(c):
    yv, uv, vv = YUV[c]
    return (np.array([[yv]], np.uint8), np.array([[uv - 128]], np.int16), np.array([[vv - 128]], np.int16))
  assert L.amber_mask(*px("yellow"))[0, 0]
  assert not L.amber_mask(*px("red"))[0, 0]
  assert not L.amber_mask(*px("green"))[0, 0]
  assert not L.amber_mask(*px("pure_yellow"))[0, 0]  # paint / sign yellow has almost no V


@pytest.mark.parametrize("color,code", [("red", 3), ("green", 1), ("yellow", 2)])
def test_verdict_needs_consecutive_frames(color, code):
  cv = CameraVerifier()
  fn, _ = frames(color, d=50.0)
  # Alternating passes: lights scan on even frames (0, 2, 4, ...), confirming on frame 2*(n-1).
  n_steps = 2 * CONFIRM_FRAMES[color] - 1
  outs = [cv.step(0.2 * k, 7, straight_path(), CALIB, fn) for k in range(n_steps)]
  assert all(o["light"] == 0 for o in outs[:-1])
  assert outs[-1]["light"] == code and outs[-1]["reqId"] == 7 and outs[-1]["active"]
  assert outs[-1]["lightDistM"] > 0.0


def test_no_request_never_reads_the_camera():
  cv = CameraVerifier()
  fn, calls = frames("red")
  for k in range(20):
    out = cv.step(0.1 * k, 0, straight_path(), CALIB, fn)
  assert calls == [] and out == blank_out(0)


def test_a_new_request_starts_from_scratch():
  cv = CameraVerifier()
  fn, _ = frames("red")
  for k in range(4):
    out = cv.step(0.2 * k, 1, straight_path(), CALIB, fn)
  assert out["light"] == 3 and out["redSeen"]
  out = cv.step(1.0, 2, straight_path(), CALIB, fn)
  assert out["light"] == 0 and not out["redSeen"] and out["frames"] == 1


def test_green_seen_is_sticky_for_the_request():
  cv = CameraVerifier()
  g, _ = frames("green")
  n, _ = frames(None)
  for k in range(3):
    cv.step(0.2 * k, 3, straight_path(), CALIB, g)
  # Next light scan is on frame 4 (step index 4); step 3 is a stop-sign pass.
  cv.step(0.6, 3, straight_path(), CALIB, n)
  out = cv.step(0.8, 3, straight_path(), CALIB, n)
  assert out["greenSeen"] and out["light"] == 0


def test_verifier_alternates_light_and_stopsign_passes(monkeypatch):
  from openpilot.selfdrive.nap_stopverify import verify as V
  calls = []
  orig_light = V.L.scan
  orig_sign = V.SS.find_stop_signs
  monkeypatch.setattr(V.L, "scan", lambda *a, **k: (calls.append("light"), orig_light(*a, **k))[1])
  monkeypatch.setattr(V.SS, "find_stop_signs", lambda *a, **k: (calls.append("sign"), orig_sign(*a, **k))[1])
  cv = CameraVerifier()
  fn, _ = frames("red", d=50.0)
  outs = [cv.step(0.2 * k, 11, straight_path(), CALIB, fn) for k in range(4)]
  assert calls == ["light", "sign", "light", "sign"]
  # Confirmed red light from frame 2 stays reported on odd frame 3 (no flicker to 0).
  assert outs[2]["light"] == 3 and outs[3]["light"] == 3 and outs[3]["lightDistM"] > 0.0


def test_tightened_light_region_boxes_skip_near_off_frame():
  cam, view = PR.camera_for_width(W), PR.view_from_calib(0.0, 0.0, 0.0)
  boxes = L.region_boxes(straight_path(), cam, view, L.LATERAL_MAX_M)
  assert boxes and min(b[0] for b in boxes) >= L.ROI_MIN_DIST_M


def test_no_path_or_no_frame_is_reported_not_guessed():
  cv = CameraVerifier()
  fn, calls = frames("red")
  out = cv.step(0.0, 4, None, CALIB, fn)
  assert out["frameReason"] == "no_path" and calls == [] and out["light"] == 0
  out = cv.step(0.2, 4, straight_path(), CALIB, lambda now: (None, "no_connection"))
  assert out["frameReason"] == "no_connection" and out["light"] == 0


def test_stop_sign_is_forwarded_only_from_a_working_reader():
  cv = CameraVerifier()
  fn, _ = frames(None)
  assert cv.step(0.0, 5, straight_path(), CALIB, fn, ("stop", True, 0.9, True, 0.3))["stopSign"]
  assert not cv.step(0.2, 5, straight_path(), CALIB, fn, ("stop", True, 0.9, False, 0.3))["stopSign"]
  assert not cv.step(0.4, 5, straight_path(), CALIB, fn, ("stop", False, 0.9, True, 0.3))["stopSign"]
  assert not cv.step(0.6, 5, straight_path(), CALIB, fn, ("stop", True, 0.9, True, 5.0))["stopSign"]
  assert not cv.step(0.8, 5, straight_path(), CALIB, fn, ("yield", True, 0.9, True, 0.3))["stopSign"]


def test_slow_scans_pause_the_camera(monkeypatch):
  from openpilot.selfdrive.nap_stopverify import verify as V
  cv = CameraVerifier()
  fn, calls = frames(None)
  ticks = iter(range(0, 10_000, 1))
  monkeypatch.setattr(V.time, "monotonic", lambda: next(ticks) * 1.0)  # every scan "takes" 1 s
  for k in range(3):
    cv.step(0.2 * k, 6, straight_path(), CALIB, fn)
  n = len(calls)
  out = cv.step(0.8, 6, straight_path(), CALIB, fn)
  assert out["frameReason"] == "budget_pause" and len(calls) == n


def _read(rel):
  with open(os.path.join(BASEDIR, "openpilot", rel)) as f:
    return f.read()


def test_wiring_model_speed_only_and_optional():
  pc = _read("system/manager/process_config.py")
  line = next(ln for ln in pc.splitlines() if '"stopverifyd"' in ln)
  assert "nap_model_speed" in line and "optional=True" in line
  gate = pc[pc.index("def nap_model_speed"):].split("\n\n")[0]
  assert 'params.get_bool("EVModelSpeed")' in gate and "started" in gate and "TESLA_MODEL_S_PREAP" in gate
  from openpilot.system.manager.optional_procs import OPTIONAL_PROCESS_NAMES
  assert "stopverifyd" in OPTIONAL_PROCESS_NAMES
  from openpilot.cereal.services import SERVICE_LIST
  assert "stopVerifyNAP" in SERVICE_LIST
  assert "'stopVerifyNAP'" in _read("selfdrive/controls/plannerd.py")


def test_publish_fills_every_message_field():
  from openpilot.cereal import messaging
  from openpilot.selfdrive.nap_stopverify.stopverifyd import _publish

  class PM:
    def send(self, name, msg):
      self.name, self.msg = name, msg
  pm = PM()
  out = blank_out(9)
  out.update(active=True, light=3, lightDistM=55.0, frameReason="x")
  _publish(pm, messaging, out)
  assert pm.name == "stopVerifyNAP"
  sv = pm.msg.stopVerifyNAP
  assert (sv.reqId, sv.active, sv.light, round(sv.lightDistM, 1), sv.frameReason) == (9, True, 3, 55.0, "x")


def test_path_extended_past_a_stopping_trajectory():
  # Slowing for a light: the 10 s trajectory ends 30 m out, the head is 60 m out.
  xs = np.linspace(0.0, 30.0, 33)
  p = PR.path_from_lists(xs, 0.02 * xs, np.full_like(xs, 1.22))
  assert p is not None and p.x[-1] >= PR.MAX_DIST_M
  assert abs(p.at(60.0)[0] - 1.2) < 0.05  # keeps the last heading
  # Stopped: every point at the car, then a straight path ahead.
  s = PR.path_from_lists(np.zeros(33), np.zeros(33), np.full(33, 1.22))
  assert s is not None and s.x[-1] >= PR.MAX_DIST_M and s.at(80.0)[0] == 0.0
  # A trajectory that bends back on itself is cut at the first step back.
  xb = np.concatenate([np.linspace(0.0, 40.0, 20), np.linspace(39.0, 20.0, 13)])
  b = PR.path_from_lists(xb, np.zeros(33), np.full(33, 1.22))
  assert b is not None and np.all(np.diff(b.x) > 0)
  assert PR.path_from_lists([0, 1, float("nan"), 3], [0, 0, 0, 0], None) is None


def test_slowing_trajectory_still_sees_the_light():
  (y, u, v), w = frame_with_lamp("red", d=60.0)
  xs = np.linspace(0.0, 25.0, 33)
  p = PR.path_from_lists(xs, np.zeros_like(xs), np.full_like(xs, 1.22))
  assert L.scan(y, u, v, PR.camera_for_width(w), p, PR.view_from_calib(0.0, 0.0, 0.0)).color == "red"
