"""radard fold-in for the path obstacle detector.

radarState bytes must not move when the scan is on, and a detector that
throws must not stop radarState. The camera helper must not open VisionIPC
until a candidate is active.
"""
from __future__ import annotations

import math
import sys
import time
import types
from types import SimpleNamespace

import numpy as np


def _install_stubs() -> None:
  """Let these tests import radard without a built msgq or params lib."""
  try:
    import openpilot.common.params  # noqa: F401
  except Exception:
    mod = types.ModuleType("openpilot.common.params")

    class Params:
      def __init__(self, *args, **kwargs):
        pass

      def get_bool(self, key, block=False):
        return True

      def get(self, *args, **kwargs):
        return None

      def put(self, *args, **kwargs):
        pass

      def put_bool(self, *args, **kwargs):
        pass

      def remove(self, *args, **kwargs):
        pass

    mod.Params = Params
    mod.ParamKeyFlag = SimpleNamespace(PERSISTENT=1)
    mod.ParamKeyType = SimpleNamespace(BOOL=1)
    mod.UnknownKeyName = type("UnknownKeyName", (Exception,), {})
    sys.modules["openpilot.common.params"] = mod

  try:
    from msgq import _ipc  # noqa: F401  (upstream msgq: nanobind _ipc replaced ipc_pyx)
    return
  except Exception:
    pass
  for key in list(sys.modules):
    if key == "msgq" or key.startswith("msgq."):
      del sys.modules[key]

  msgq = types.ModuleType("msgq")

  class _Sock:
    def connect(self, *args, **kwargs):
      pass

    def setTimeout(self, *args, **kwargs):
      pass

    def receive(self, non_blocking=False):
      return None

    def send(self, data):
      pass

  class Poller:
    def registerSocket(self, sock):
      pass

    def poll(self, timeout):
      return []

  class SocketEventHandle:
    def __init__(self, *args, **kwargs):
      self.enabled = False

  msgq.Context = type("Context", (), {})
  msgq.Poller = Poller
  msgq.SubSocket = _Sock
  msgq.PubSocket = _Sock
  msgq.SocketEventHandle = SocketEventHandle
  msgq.MultiplePublishersError = type("MultiplePublishersError", (Exception,), {})
  msgq.IpcError = type("IpcError", (Exception,), {})
  msgq.toggle_fake_events = lambda *a, **k: None
  msgq.set_fake_prefix = lambda *a, **k: None
  msgq.get_fake_prefix = lambda: b""
  msgq.delete_fake_prefix = lambda *a, **k: None
  msgq.wait_for_one_event = lambda *a, **k: None
  msgq.context = msgq.Context()

  def pub_sock(endpoint, segment_size=0):
    return _Sock()

  def sub_sock(endpoint, poller=None, addr="127.0.0.1", conflate=False, timeout=None, segment_size=0):
    sock = _Sock()
    if poller is not None:
      poller.registerSocket(sock)
    return sock

  def drain_sock_raw(sock, wait_for_one=False):
    return []

  def fake_event_handle(endpoint, identifier=None, override=True, enable=False):
    return SocketEventHandle()

  msgq.pub_sock = pub_sock
  msgq.sub_sock = sub_sock
  msgq.drain_sock_raw = drain_sock_raw
  msgq.fake_event_handle = fake_event_handle
  msgq.NO_TRAVERSAL_LIMIT = 2**64 - 1
  sys.modules["msgq"] = msgq
  sys.modules["msgq._ipc"] = msgq


_install_stubs()

from openpilot.selfdrive.controls.lib.path_obstacle import (
  BUDGET_S,
  MAX_POINTS,
  ObstacleStage,
  PathObstacleDetector,
  _Hit,
  hit_from_msg,
  hit_to_msg,
)
from openpilot.selfdrive.controls.radard import RadarD
from openpilot.selfdrive.controls.tests.test_radard import RadarScenario
from openpilot.selfdrive.pathobstacled.pathobstacled import (
  VISION_FAIL_REASONS,
  Helper,
  _Cameras,
  _crop,
  _vision_for,
)
import openpilot.cereal.messaging as messaging
class _Capture:
  def __init__(self):
    self.sent = []

  def send(self, name, msg):
    self.sent.append((name, bytes(msg.to_bytes()), bool(msg.valid)))


def _radar_bytes(rd: RadarD):
  state = rd.radar_state
  raw = bytes(state.to_bytes())
  clear = getattr(state, "clear_write_flag", None)
  if clear is not None:
    clear()
  return bool(rd.radar_state_valid), raw


def _drive(enabled: bool):
  scenario = RadarScenario(v_ego=20.0)
  scenario.radar._obstacle._log_override = enabled
  real_stash = scenario.radar._stash_obstacle

  def wrapped(*args, **kwargs):
    before_stash = _radar_bytes(scenario.radar)
    real_stash(*args, **kwargs)
    after_stash = _radar_bytes(scenario.radar)
    assert before_stash == after_stash, "obstacle stash changed radarState"

  scenario.radar._stash_obstacle = wrapped
  pm = _Capture()
  frames = []
  samples = [
    (30.0, [(7, 30.0, 0.0, 0.0), (9, 18.0, -0.2, -20.0)]),
    (30.2, [(7, 30.1, 0.0, 0.0), (9, 17.4, -0.1, -20.0)]),
    (28.0, [(7, 28.0, 0.1, -0.4), (4, 22.0, 1.2, -19.5)]),
    (40.0, None),
    (36.0, [(11, 16.0, 0.2, -19.0)]),
  ]
  t = 1.0
  for _repeat in range(3):
    for vision, points in samples:
      scenario.step(t, vision_d_rel=vision, radar_points=points)
      before = _radar_bytes(scenario.radar)
      scenario.radar.run_obstacle(pm)
      after = _radar_bytes(scenario.radar)
      assert before == after, "run_obstacle changed radarState"
      frames.append(before)
      t += 0.05
  return frames, pm


def test_radar_state_bytes_match_with_detector_on_or_off():
  on, pm_on = _drive(True)
  off, _pm_off = _drive(False)
  assert on == off
  assert any(name == "pathObstacleNAP" and valid for name, _raw, valid in pm_on.sent)


def test_raising_detector_still_publishes_radar_state_and_breaker_trips():
  scenario = RadarScenario()
  scenario.radar._obstacle._log_override = True
  calls = {"n": 0}

  def boom(*args, **kwargs):
    calls["n"] += 1
    raise RuntimeError("obstacle scan failed")

  scenario.radar._obstacle.det.begin = boom
  pm = _Capture()
  for i in range(6):
    lead = scenario.step(1.0 + i * 0.1, vision_d_rel=30.0, radar_points=[(7, 30.0, 0.0, 0.0)])
    assert scenario.radar.radar_state is not None
    assert lead.present
    scenario.radar.publish(pm)
    scenario.radar.run_obstacle(pm)
  assert calls["n"] == 3
  assert scenario.radar._obstacle._disabled
  radar_sends = [item for item in pm.sent if item[0] == "radarState"]
  assert len(radar_sends) == 6


def test_past_deadline_is_over_budget_and_stage_skips():
  det = PathObstacleDetector()
  points = [SimpleNamespace(dRel=20.0, yRel=0.0, vRel=-20.0, measured=True, trackId=1, yvRel=0.0, rcs=5.0)]
  hit = det.begin(points, 20.0, [0.0, 50.0], [0.0, 0.0], 0.08, deadline=time.monotonic() - 1.0)
  assert hit.reject_reason == "over_budget"
  assert hit.active is False

  stage = ObstacleStage()
  stage._log_override = True
  calls = {"n": 0}
  real_begin = stage.det.begin

  def slow_begin(*args, **kwargs):
    calls["n"] += 1
    time.sleep(0.009)
    return stage.det._miss([], "over_budget", 1.0)

  stage.det.begin = slow_begin
  now = time.monotonic()
  hit = stage.step(points, 20.0, [0.0, 50.0], [0.0, 0.0], 0.08, [], None, [], now)
  assert hit is not None and hit.reject_reason == "over_budget"
  assert stage._skip >= 1
  assert stage._skip == max(1, math.ceil(0.009 / BUDGET_S)) or stage._skip >= 2
  skipped = stage._skip
  for i in range(skipped):
    stage.step(points, 20.0, [0.0, 50.0], [0.0, 0.0], 0.08, [], None, [], now + i + 1)
  assert calls["n"] == 1
  stage.det.begin = real_begin


def test_hit_round_trip():
  hit = _Hit(
    True, 7, (3, 11), 20.0, 1.25, -0.4, -2.0, 0.3, 1.2, 0.8,
    "animal", "entering", 4.0, 1.5, 2, 0.6, "none", 0.7, 0.4,
  )
  msg = messaging.new_message("pathObstacleNAP", valid=True)
  hit_to_msg(hit, msg.pathObstacleNAP)
  msg.pathObstacleNAP.laneProbMin = 0.42
  msg.pathObstacleNAP.pathYStd3s = 0.9
  back = hit_from_msg(msg)
  assert back.active == hit.active
  assert back.track_id == hit.track_id
  assert back.member_ids == hit.member_ids
  assert back.radar_class == hit.radar_class
  assert back.zone == hit.zone
  assert back.reject_reason == hit.reject_reason
  assert back.cluster_count == hit.cluster_count
  for got, want in (
    (back.x, hit.x), (back.y, hit.y), (back.lateral, hit.lateral),
    (back.v_rel, hit.v_rel), (back.v_lat, hit.v_lat), (back.along, hit.along),
    (back.radar_conf, hit.radar_conf), (back.time_to_reach, hit.time_to_reach),
    (back.time_to_enter, hit.time_to_enter), (back.span_m, hit.span_m),
    (back.lighting, hit.lighting), (back.lively, hit.lively),
  ):
    assert math.isclose(got, want, rel_tol=0.0, abs_tol=1e-5)
  assert bool(msg.valid)


def test_helper_without_trigger_does_not_open_visionipc(monkeypatch):
  opened = []

  class VisionIpcClient:
    def __init__(self, *args, **kwargs):
      opened.append(args)
      raise AssertionError("VisionIPC opened")

  vipc = types.ModuleType("msgq.visionipc")
  vipc.VisionIpcClient = VisionIpcClient
  vipc.VisionStreamType = SimpleNamespace(VISION_STREAM_NARROW_ROAD=0, VISION_STREAM_WIDE_ROAD=2)  # real cereal.visionipc values
  # Scoped to this test: a leaked stub breaks later imports of msgq.visionipc
  # (e.g. modeld's VisionBuf in test_manager) on the same xdist worker.
  monkeypatch.setitem(sys.modules, "msgq.visionipc", vipc)

  helper = Helper()
  assert helper.on_radar(None, time.monotonic()) is None
  idle = messaging.new_message("pathObstacleNAP", valid=True)
  idle.pathObstacleNAP.active = False
  idle.pathObstacleNAP.heartbeat = True
  assert helper.on_radar(idle, time.monotonic()) is None
  assert opened == []
  assert helper.cams.road is None and helper.cams.wide is None
  low = messaging.new_message("pathObstacleNAP", valid=True)
  low.pathObstacleNAP.active = False
  low.pathObstacleNAP.rejectReason = "lowSpeed"
  assert helper.on_radar(low, time.monotonic()) is None
  assert opened == []


def _y_buffer(width, height, stamp=0):
  return SimpleNamespace(
    width=width, height=height, stride=width,
    data=bytes(width * height), timestamp_eof=stamp,
  )


def _install_vipc(client_cls, stream_type):
  previous = sys.modules.get("msgq.visionipc")
  vipc = types.ModuleType("msgq.visionipc")
  vipc.VisionIpcClient = client_cls
  vipc.VisionStreamType = stream_type
  sys.modules["msgq.visionipc"] = vipc
  return previous


def _active_hit_msg():
  hit = _Hit(
    True, 1, (1,), 20.0, 0.0, 0.0, -12.0, 0.0, 0.0, 0.8,
    "unknown", "inPath", float("nan"), 0.0, 1, 0.0, "none", 1.0, 0.0,
  )
  msg = messaging.new_message("pathObstacleNAP", valid=True)
  hit_to_msg(hit, msg.pathObstacleNAP)
  return msg


def test_failed_camera_connection_is_reported_and_retried():
  connects = {"n": 0}
  streams = SimpleNamespace(VISION_STREAM_NARROW_ROAD=0, VISION_STREAM_WIDE_ROAD=2)  # real cereal.visionipc values

  class VisionIpcClient:
    def __init__(self, *args, **kwargs):
      self.args = args

    @staticmethod
    def available_streams(name, block=False):
      assert name == "camerad"
      return [streams.VISION_STREAM_NARROW_ROAD]

    def connect(self, blocking):
      assert blocking is False
      connects["n"] += 1
      return False

    def is_connected(self):
      return False

    def recv(self, timeout_ms=0):
      raise AssertionError("recv on a failed connection")

  previous = _install_vipc(VisionIpcClient, streams)
  try:
    helper = Helper()
    msg = _active_hit_msg()
    now = 1000.0
    sample, _us = helper.on_radar(msg, now)
    assert sample.vision_evaluated is False
    assert sample.vision_fail_reason == "no_connection"
    assert sample.vision_fail_reason in VISION_FAIL_REASONS
    assert math.isnan(sample.vision_conf)
    assert connects["n"] == 1
    assert helper.cams.road is None

    # Next 5 Hz slot is still inside the connect backoff.
    sample, _us = helper.on_radar(msg, now + 0.25)
    assert sample.vision_fail_reason == "no_connection"
    assert connects["n"] == 1

    sample, _us = helper.on_radar(msg, now + 0.70)
    assert sample.vision_fail_reason == "no_connection"
    assert connects["n"] == 2
  finally:
    if previous is None:
      sys.modules.pop("msgq.visionipc", None)
    else:
      sys.modules["msgq.visionipc"] = previous


def test_valid_frame_yields_a_vision_score():
  streams = SimpleNamespace(VISION_STREAM_NARROW_ROAD=0, VISION_STREAM_WIDE_ROAD=2)  # real cereal.visionipc values
  frame = _y_buffer(1344, 760, stamp=0)

  class VisionIpcClient:
    def __init__(self, *args, **kwargs):
      self.num_buffers = 4

    @staticmethod
    def available_streams(name, block=False):
      return [streams.VISION_STREAM_NARROW_ROAD]

    def connect(self, blocking):
      assert blocking is False
      return True

    def is_connected(self):
      return True

    def recv(self, timeout_ms=0):
      return frame

  previous = _install_vipc(VisionIpcClient, streams)
  try:
    helper = Helper()
    sample, vision_us = helper.on_radar(_active_hit_msg(), time.monotonic())
    assert sample.vision_evaluated is True
    assert sample.vision_fail_reason == ""
    assert math.isfinite(sample.vision_conf)
    assert vision_us > 0.0
    assert helper.cams.road is not None

    behind = _Hit(
      True, 2, (2,), -10.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.5,
      "unknown", "inPath", float("nan"), 0.0, 1, 0.0, "none", 1.0, 0.0,
    )
    score, _us, patch, reason = _vision_for(behind, None, None, _Cameras(), 50.0)
    assert score is None and patch is None and reason == "roi_out_of_frame"

    cams = _Cameras()
    plane, reason = cams.grab(False, now=10.0, deadline=10.0)
    assert plane is None and reason == "budget"
    assert reason in VISION_FAIL_REASONS

    stale = _y_buffer(1344, 760, stamp=1)
    cams = _Cameras()

    class Fresh(VisionIpcClient):
      def recv(self, timeout_ms=0):
        return stale

    cams.road = Fresh()
    plane, reason = cams._recv("road", 0)
    assert plane is None and reason == "stale_frame"
  finally:
    if previous is None:
      sys.modules.pop("msgq.visionipc", None)
    else:
      sys.modules["msgq.visionipc"] = previous


def test_wide_camera_is_used_when_road_is_absent():
  streams = SimpleNamespace(VISION_STREAM_NARROW_ROAD=0, VISION_STREAM_WIDE_ROAD=2)  # real cereal.visionipc values
  seen = []
  frame = _y_buffer(1344, 760)

  class VisionIpcClient:
    def __init__(self, endpoint, kind, conflate):
      seen.append(kind)
      self.num_buffers = 2

    @staticmethod
    def available_streams(name, block=False):
      return [streams.VISION_STREAM_WIDE_ROAD]

    def connect(self, blocking):
      return True

    def is_connected(self):
      return True

    def recv(self, timeout_ms=0):
      return frame

  previous = _install_vipc(VisionIpcClient, streams)
  try:
    hit = _Hit(
      True, 3, (3,), 12.0, 0.0, 0.0, -12.0, 0.0, 0.0, 0.8,
      "unknown", "inPath", float("nan"), 0.0, 1, 0.0, "none", 1.0, 0.0,
    )
    score, _us, patch, reason = _vision_for(hit, None, None, _Cameras(), time.monotonic())
    assert reason == "" and patch is not None and score is not None and score.evaluated
    assert seen == [streams.VISION_STREAM_WIDE_ROAD]
  finally:
    if previous is None:
      sys.modules.pop("msgq.visionipc", None)
    else:
      sys.modules["msgq.visionipc"] = previous


def test_calibration_is_read_from_params():
  import openpilot.cereal.messaging as messaging
  from openpilot.selfdrive.pathobstacled.pathobstacled import _DEFAULT_CALIB, _calibration_from_params

  class _Empty:
    def get(self, _key):
      return None

  assert _calibration_from_params(_Empty()) == _DEFAULT_CALIB

  msg = messaging.new_message("extrinsicsCalibration", valid=True)
  msg.extrinsicsCalibration.rpyCalib = [0.1, -0.2, 0.3]
  msg.extrinsicsCalibration.wideFromDeviceEuler = [0.01, 0.02, -0.03]
  msg.extrinsicsCalibration.height = [1.41]

  class _Stored:
    def get(self, key):
      assert key == "CalibrationParams"
      return msg.to_bytes()

  roll, pitch, yaw, height, wr, wp, wy = _calibration_from_params(_Stored())
  for got, want in (
    (roll, 0.1), (pitch, -0.2), (yaw, 0.3), (height, 1.41),
    (wr, 0.01), (wp, 0.02), (wy, -0.03),
  ):
    assert math.isclose(got, want, rel_tol=0.0, abs_tol=1e-5)


def test_crop_is_detached_from_the_camera_buffer():
  plane = np.arange(400, dtype=np.uint8).reshape(20, 20)
  before = plane.copy()
  patch, road = _crop(plane, (2.2, 2.2, 12.8, 14.4))
  assert patch is not None and road is not None
  patch[:] = 3
  road[:] = 9
  assert np.array_equal(plane, before)


def test_scan_timing_on_a_full_frame():
  """Print p50/p99 for the scan radard runs. Hard budget is 4 ms."""
  det = PathObstacleDetector()
  points = [
    SimpleNamespace(
      dRel=8.0 + (i % 20) * 4.0,
      yRel=((i % 9) - 4) * 0.4,
      vRel=-20.0,
      measured=True,
      trackId=i + 1,
      yvRel=0.05 * ((i % 5) - 2),
      rcs=5.0,
    )
    for i in range(MAX_POINTS)
  ]
  path_x = [0.0, 10.0, 20.0, 40.0, 80.0]
  path_y = [0.0, 0.0, 0.0, 0.0, 0.0]
  # Warm the tracks so the timed calls include history, not first-seen setup only.
  for _ in range(4):
    det.begin(points, 20.0, path_x, path_y, 0.08)
  samples = []
  for _ in range(80):
    t0 = time.perf_counter()
    det.begin(points, 20.0, path_x, path_y, 0.08, deadline=time.monotonic() + BUDGET_S)
    samples.append((time.perf_counter() - t0) * 1000.0)
  samples.sort()
  p50 = samples[len(samples) // 2]
  p99 = samples[int(len(samples) * 0.99)]
  print(f"radard obstacle scan n={MAX_POINTS} p50 {p50:.3f} ms p99 {p99:.3f} ms max {samples[-1]:.3f} ms")
  assert p50 < BUDGET_S * 1000.0
