#!/usr/bin/env python3
"""Stoplight-green chime helper. Little cores, nice 19, camera only.

While the car is stopped in Drive, look for lit signal lamps in the top of
the road camera frame about 4 times a second. A confirmed red raises the
HUD red flag. When that red goes out and a new green comes on in the same
signal head, publish stoplightNAP.chime once; soundd plays the ding.

Gate inputs are deviceMotion (speed) and onroadEvents (gear), not carState:
carState is at the msgq reader cap. Nothing here brakes, steers, or
changes engagement. Manager starts this process as optional, so a crash
cannot block engage.
"""
from __future__ import annotations

import os
import time

from openpilot.selfdrive.stoplightd.detect import find_lamps
from openpilot.selfdrive.ev.stop_light_layer import StoplightMapTrigger
from openpilot.selfdrive.stoplightd.gate import StoppedInDrive, speed_from_pose
from openpilot.selfdrive.ev.lane_green.selector import LaneLightSelector
from openpilot.selfdrive.ev.lane_green.state import read_blinker
from openpilot.selfdrive.stoplightd.tracker import REF_WIDTH, StoplightTracker

PARAM = "EVStoplightChime"
HZ = 4.0
IDLE_HZ = 1.0
RECV_TIMEOUT_MS = 20
CONNECT_BACKOFF_S = 0.5
CONNECT_BACKOFF_MAX_S = 5.0
STALE_FRAME_NS = 500_000_000
PARAM_REFRESH_S = 2.0
NICE = 19
CORES = [0, 1, 2, 3]


def _bool_param(params, key: str, default: bool) -> bool:
  try:
    value = params.get_bool(key)
  except Exception:
    return default
  return bool(value)


def planes_from_nv12(buf):
  """(y_half, u, v) on the half-res grid from an NV12 VisionBuf, or None.

  The UV plane starts at buf.uv_offset when camerad sets it (3X Venus
  buffers are page aligned), else stride * height.
  """
  try:
    import numpy as np
    from openpilot.selfdrive.speedsignd.nv12 import nv12_uv_offset
    width = int(buf.width)
    height = int(buf.height)
    stride = int(buf.stride) if getattr(buf, "stride", 0) else width
    if width < 8 or height < 8 or stride < width:
      return None
    data = buf.data
    uv_off = nv12_uv_offset(buf, stride, height)
    uv_rows = height // 2
    if data is None or len(data) < max(stride * height, uv_off + stride * uv_rows):
      return None
    y = np.frombuffer(data, dtype=np.uint8, count=stride * height).reshape(height, stride)
    uv = np.frombuffer(data, dtype=np.uint8, count=stride * uv_rows, offset=uv_off).reshape(uv_rows, stride)
    y_half = y[0:uv_rows * 2:2, 0:width:2]
    return y_half, uv[:, 0:width:2], uv[:, 1:width:2]
  except Exception:
    return None


def y_full_from_nv12(buf):
  """Zero-copy full-res luma view (height, width) from an NV12 VisionBuf, or None."""
  try:
    import numpy as np
    width = int(buf.width)
    height = int(buf.height)
    stride = int(buf.stride) if getattr(buf, "stride", 0) else width
    if width < 8 or height < 8 or stride < width:
      return None
    data = buf.data
    if data is None or len(data) < stride * height:
      return None
    return np.frombuffer(data, dtype=np.uint8, count=stride * height).reshape(height, stride)[:, 0:width]
  except Exception:
    return None


def _buf_stale(buf) -> bool:
  ts = getattr(buf, "timestamp_eof", None)
  try:
    stamp = int(ts) if ts is not None else 0
  except (TypeError, ValueError):
    return False
  if stamp <= 0:
    return False
  try:
    age = time.clock_gettime_ns(time.CLOCK_BOOTTIME) - stamp
  except Exception:
    return False
  return age > STALE_FRAME_NS


class RoadCamera:
  """VisionIPC road stream. Connects lazily, only once the gate opens."""

  def __init__(self):
    self.client = None
    self._next = 0.0
    self._backoff = CONNECT_BACKOFF_S
    self.last_y_full = None

  def _ensure(self, now: float) -> bool:
    if self.client is not None:
      try:
        if self.client.is_connected():
          return True
      except Exception:
        pass
      self.client = None
    if now < self._next:
      return False
    self._next = now + self._backoff
    self._backoff = min(CONNECT_BACKOFF_MAX_S, self._backoff * 2.0)
    try:
      from msgq.visionipc import VisionIpcClient
      from openpilot.cereal.visionipc import VisionStreamType
      client = VisionIpcClient("camerad", VisionStreamType.VISION_STREAM_NARROW_ROAD, True)
      if client.connect(False) is not True:
        return False
    except Exception:
      return False
    self.client = client
    self._backoff = CONNECT_BACKOFF_S
    return True

  def grab(self, now: float):
    """((y_half, u, v), width) or (None, reason)."""
    if not self._ensure(now):
      return None, "no_connection"
    try:
      buf = self.client.recv(timeout_ms=RECV_TIMEOUT_MS)
    except Exception:
      self.client = None
      return None, "no_frame"
    if buf is None:
      return None, "no_frame"
    if _buf_stale(buf):
      return None, "stale_frame"
    planes = planes_from_nv12(buf)
    if planes is None:
      self.last_y_full = None
      return None, "no_frame"
    self.last_y_full = y_full_from_nv12(buf)
    return (planes, int(buf.width)), ""


class Stoplight:
  """Gate + detector + tracker. step() is pure enough to test with fakes."""

  def __init__(self):
    self.gate = StoppedInDrive()
    self.tracker = StoplightTracker()
    self.lane = LaneLightSelector()
    self.was_gated = False
    self.chime_count = 0

  def step(self, now: float, enabled: bool, frame_fn, *, intent: str = "off", y_full=None):
    """Returns a dict for the stoplightNAP message.

    frame_fn(now) -> ((y_half, u, v), width) or ((y_half, u, v), width, y_full) or (None, reason);
    only called while the gate is open.
    """
    gated = bool(enabled) and self.gate.update(now)
    out = {"enabled": bool(enabled), "gated": gated, "redLight": False, "green": False, "chime": False,
           "redCount": 0, "greenCount": 0, "redX": -1.0, "redY": -1.0, "reason": "",
           "frameReason": "", "scanMs": 0.0, "speed": float(self.gate.speed or 0.0),
           "laneRed": False, "laneGreen": False, "laneIntent": str(intent), "laneShape": "", "laneReason": "",
           "hudOwnHead": False, "hudRed": False, "hudGreen": False}
    if not gated:
      if self.was_gated:
        self.tracker.reset()
        self.lane.reset()
      self.was_gated = False
      out["chimeCount"] = self.chime_count
      return out
    self.was_gated = True
    frame, reason = frame_fn(now)
    v_half = None
    if frame is None:
      out["frameReason"] = reason
      lamps = None
    else:
      if len(frame) == 3:
        (y_half, u, v), width, y_full = frame
      else:
        (y_half, u, v), width = frame
      v_half = v
      if width > 0:
        self.tracker.scale = width / REF_WIDTH
        self.tracker.height = float(y_half.shape[0] * 2)
        self.lane.scale = self.tracker.scale
        self.lane.height = self.tracker.height
      t0 = time.monotonic()
      try:
        lamps = find_lamps(y_half, u, v)
      except Exception:
        lamps = None
        out["frameReason"] = "model_error"
      out["scanMs"] = (time.monotonic() - t0) * 1e3
    if lamps is not None:
      res = self.tracker.update(now, lamps)
      dec = self.lane.update(now, lamps, intent, y_full=y_full, v_half=v_half)
      chime_out = dec.own_chime if dec.own_head_seen else res.chime
      reason_out = dec.own_reason if (dec.own_head_seen and dec.own_reason) else res.reason
      if chime_out:
        self.chime_count += 1
      # Keep redLight / green identical to StoplightTracker so behind-lead consumers
      # (coop red_hold, #506 red-light creep) are unchanged; HUD reads hudRed/hudGreen.
      out.update(redLight=res.red, green=res.green, chime=chime_out, redCount=min(res.red_count, 255),
                 greenCount=min(res.green_count, 255), redX=res.red_x, redY=res.red_y, reason=reason_out,
                 laneRed=dec.lane_red, laneGreen=dec.lane_green, laneIntent=dec.lane_intent,
                 laneShape=dec.lane_shape, laneReason=dec.lane_reason,
                 hudOwnHead=dec.own_head_seen, hudRed=dec.own_red, hudGreen=dec.own_green)
    else:
      # No frame this tick: hold the last flags for the HUD, never ding.
      last = self.tracker.last_out
      ldec = self.lane.last
      out.update(redLight=last.red, green=last.green,
                 laneRed=ldec.lane_red, laneGreen=ldec.lane_green, laneIntent=ldec.lane_intent,
                 laneShape=ldec.lane_shape, laneReason=ldec.lane_reason,
                 hudOwnHead=ldec.own_head_seen, hudRed=ldec.own_red, hudGreen=ldec.own_green)
    out["chimeCount"] = self.chime_count
    return out


def _publish(pm, messaging, out: dict) -> None:
  msg = messaging.new_message("stoplightNAP", valid=True)
  body = msg.stoplightNAP
  for key, value in out.items():
    setattr(body, key, value)
  pm.send("stoplightNAP", msg)


_flash_watcher = None
_flash_last = -1e9


def flashing_red_hook(now, core, cam) -> None:
  """EVFlashingRed: one call; see ev/flashing_red/runtime.py. Never raises."""
  global _flash_watcher, _flash_last
  try:
    from openpilot.selfdrive.ev.flashing_red.runtime import SCAN_HZ, YELLOW_HIGH_SPEED_HZ, FlashingRedWatcher
    if _flash_watcher is None:
      from openpilot.common.params import Params
      _flash_watcher = FlashingRedWatcher(Params())
    w = _flash_watcher
    if not w.wants_frame(now, core.gate.speed, core.gate.drive):
      if w.wants_high_speed_yellow(core.gate.speed, core.gate.drive):
        # Red beacon watching stays <= 30 mph; a flashing yellow is also checked at cruising speed.
        if w.det.tracks or w.det.confirmed:
          w.det.reset()
        w.was_confirmed = False
        if now - _flash_last >= 1.0 / YELLOW_HIGH_SPEED_HZ:
          _flash_last = now
          got, _ = cam.grab(now)
          w.observe_high_speed(now, got)
        w.publish(now, False)
        return
      w.idle(now)
      return
    w.refresh_gps(now)
    if now - _flash_last < 1.0 / SCAN_HZ:
      return
    _flash_last = now
    got, _ = cam.grab(now)
    w.publish(now, w.observe(now, got))
  except Exception:
    pass


def _run() -> None:
  import openpilot.cereal.messaging as messaging
  from openpilot.common.params import Params

  params = Params()
  # deviceMotion and onroadEvents are far below the msgq reader cap; carState is at it.
  pose_sock = messaging.sub_sock("deviceMotion", conflate=True)
  events_sock = messaging.sub_sock("onroadEvents", conflate=True)
  stopmap_sock = messaging.sub_sock("stopMapNAP", conflate=True)
  pm = messaging.PubMaster(["stoplightNAP"])
  core = Stoplight()
  map_trig = StoplightMapTrigger()
  cam = RoadCamera()
  enabled = _bool_param(params, PARAM, True)
  next_param = 0.0
  next_idle_pub = 0.0

  while True:
    start = time.monotonic()
    if start >= next_param:
      enabled = _bool_param(params, PARAM, True)
      next_param = start + PARAM_REFRESH_S
    pose = messaging.recv_one_or_none(pose_sock)
    if pose is not None:
      try:
        vel = pose.deviceMotion.velocityDevice
        core.gate.on_pose(start, speed_from_pose(vel.x, vel.y, bool(vel.valid)))
      except Exception:
        core.gate.on_pose(start, None)
    events = messaging.recv_one_or_none(events_sock)
    if events is not None:
      try:
        core.gate.on_events(start, [str(e.name) for e in events.onroadEvents])
      except Exception:
        pass
    sm_msg = messaging.recv_one_or_none(stopmap_sock)
    if sm_msg is not None:
      try:
        sm_b = sm_msg.stopMapNAP
        map_trig.on_stop_map(start, bool(sm_b.signalActive), float(sm_b.signalDistM))
      except Exception:
        pass
    if not core.gate.open and map_trig.pre_armed(start, core.gate.speed, core.gate.drive):
      core.gate.open = True
    def _grab_with_luma(t):
      got, rsn = cam.grab(t)
      if got is None:
        return None, rsn
      return (got[0], got[1], cam.last_y_full), rsn
    out = core.step(start, enabled, _grab_with_luma, intent=read_blinker(params, start))
    flashing_red_hook(start, core, cam)  # EVFlashingRed (ev/flashing_red)
    if out["gated"] or start >= next_idle_pub:
      try:
        _publish(pm, messaging, out)
      except Exception:
        pass
      next_idle_pub = start + 1.0 / IDLE_HZ
    period = 1.0 / HZ
    if _flash_watcher is not None and _flash_watcher.enabled and core.gate.drive and \
        core.gate.speed is not None and core.gate.speed <= 13.5:
      period = 1.0 / 10.0  # EVFlashingRed scans at 10 Hz while slowing / stopped
    elif _flash_watcher is not None and _flash_watcher.wants_high_speed_yellow(core.gate.speed, core.gate.drive):
      period = 1.0 / 5.0
    time.sleep(max(0.0, period - (time.monotonic() - start)))


def main() -> None:
  from openpilot.common.realtime import drop_realtime, set_core_affinity
  drop_realtime()
  set_core_affinity(CORES)
  try:
    os.nice(NICE)
  except OSError:
    pass
  _run()


if __name__ == "__main__":
  main()
