#!/usr/bin/env python3
"""Red light in our path, observe and log only. Experiment, default On on nap-dev.

About once a second, look for a lit red signal head in the part of the road
camera frame where the planned path (modelV2.position) leads, and log what
was found as redLightPathNAP. It never brakes, steers, alerts, or changes
engagement; nothing reads the message but the log and the viewer script.

Load, on purpose small:
  * 1 Hz, one frame, numpy on a cropped region of the frame, nice 19.
  * Three conflated reads per tick (modelV2, livePose, GPS). No carState,
    no liveCalibration socket: both are at the msgq reader cap.
  * Two gates run before the camera: speed (default <= 70 mph) and the map
    (when signal data exists, only with a signal within ~10 s ahead).
  * No mapped signal ahead: one scan every 2 s, every tick for 8 s after a red head is found;
    confirmed unmapped signals are learned (signal_layer.LearnTracker, signals_learned.sqlite).
  * Point of no return: inside gate.COMMIT_S (3.5 s) of a mapped stop line the light is no
    longer checked unless a red was already found farther out; a late amber or red is ignored.
  * A scan over BUDGET_MS three times in a row pauses the check for 10 s.
  * Manager starts it as optional, so a crash cannot block engage.
Reuses the stoplightd lamp finder and lamp tests; only the region, head
pick, and 1 Hz cadence are new.
"""
from __future__ import annotations

import dataclasses
import math
import os
import time

from openpilot.selfdrive.redlightpathd import gate as G
from openpilot.selfdrive.redlightpathd import pathregion as PR
from openpilot.selfdrive.redlightpathd import signal_layer as SL

PARAM = "NAPRedLightPathExp"
PARAM_MAX_MPH = "NAPRedLightPathMaxMph"
HZ = 1.0
PARAM_REFRESH_S = 2.0
CAL_REFRESH_S = 10.0
POSE_STALE_S = 1.5
MODEL_STALE_S = 1.5
BUDGET_MS = 60.0
BUDGET_STRIKES = 3
BUDGET_PAUSE_S = 10.0
NICE = 19
CORES = [0, 1, 2, 3]
_DEFAULT_CALIB = (0.0, 0.0, 0.0, 1.22)
ROW_MARGIN_PX = 60.0
# Where no signal is mapped ahead (map says none, or has no data) the camera is a safety net for
# unmapped signals, not the main check: one scan every LOW_RATE_S, and every tick (1 Hz) for ESCALATE_S
# after a red head is found. With a mapped signal ahead it scans every tick, as before.
LOW_RATE_S = 2.0
LOW_RATE_SLACK_S = 0.25   # tick jitter: a scan due in 1.75 s may run on the 2.0 s tick
ESCALATE_S = 8.0


def _bool_param(params, key: str, default: bool) -> bool:
  try:
    return bool(params.get_bool(key))
  except Exception:
    return default


def calib_from_params(params):
  """(roll, pitch, yaw, height) from CalibrationParams. Defaults when missing."""
  try:
    raw = params.get("CalibrationParams")
  except Exception:
    raw = None
  if not raw:
    return _DEFAULT_CALIB
  try:
    from cereal import log
    with log.Event.from_bytes(raw) as msg:
      cal = msg.liveCalibration
      rpy = [float(v) for v in cal.rpyCalib]
      heights = [float(v) for v in cal.height]
  except Exception:
    return _DEFAULT_CALIB
  if len(rpy) < 3 or not all(math.isfinite(v) for v in rpy[:3]):
    return _DEFAULT_CALIB
  height = heights[0] if heights and math.isfinite(heights[0]) and heights[0] > 0.2 else 1.22
  return (rpy[0], rpy[1], rpy[2], height)


def blank_out() -> dict:
  return {
    "enabled": True, "gate": G.NO_DATA, "speed": 0.0, "maxSpeed": 0.0,
    "mapState": G.MAP_UNKNOWN, "mapSignalM": -1.0, "mapRangeM": 0.0,
    "redInPath": False, "confidence": 0.0, "streak": 0, "distM": -1.0, "pathM": -1.0,
    "lateralM": 0.0, "pickX": -1.0, "pickY": -1.0, "pickSize": 0.0,
    "headsInPath": 0, "redTotal": 0, "frameReason": "", "scanMs": 0.0, "reason": "",
  }


class RedLightPath:
  """Gates, region, detector, head pick. step() takes plain values so tests can fake every input."""

  def __init__(self):
    self.streak = 0
    self.strikes = 0
    self.pause_until = -1e9
    self.commit = G.CommitRule()
    self.next_scan = -1e9          # unmapped surroundings: earliest next scan
    self.escalate_until = -1e9     # unmapped surroundings: scan every tick until then
    self.sighting = None           # {dist_m, conf, suppressed} for the learner, unmapped red heads only

  def step(self, now: float, *, speed, max_ms: float, map_fn, path, calib, frame_fn) -> dict:
    out = blank_out()
    self.sighting = None
    out["speed"] = float(speed) if speed is not None and math.isfinite(speed) else 0.0
    out["maxSpeed"] = float(max_ms)
    state = G.speed_gate(speed, max_ms)
    if state is not None:
      self.streak = 0
      self.commit.reset()
      out["gate"] = state
      return out
    mres = map_fn()
    out["mapState"] = mres.state
    out["mapSignalM"] = float(mres.signal_m)
    out["mapRangeM"] = float(mres.range_m)
    mapped = mres.state == G.MAP_SIGNAL_AHEAD
    out["gate"] = G.SKIPPED_NO_MAP_SIGNAL if mres.state == G.MAP_NONE else G.NO_DATA
    if not mapped:
      self.commit.reset()
      if now < self.escalate_until:
        pass                                            # a red head was just found: every tick
      elif now < self.next_scan - LOW_RATE_SLACK_S:
        out["frameReason"] = "low_rate"                 # between 2 s scans
        return out
      self.next_scan = now + LOW_RATE_S
    elif self.commit.committed(mres, speed):
      # Point of no return (gate.COMMIT_S): no new reaction to a late change. noData + frameReason, no new enum.
      self.streak = 0
      out["frameReason"] = "committed"
      return out
    out["gate"] = G.NO_DATA
    if now < self.pause_until:
      self.streak = 0
      out["frameReason"] = "budget_pause"
      return out
    if path is None:
      self.streak = 0
      out["frameReason"] = "no_path"
      return out
    roll, pitch, yaw, _height = calib
    view = PR.view_from_calib(roll, pitch, yaw)
    # Region columns and rows come from the camera size, which only the frame knows.
    frame, reason = frame_fn(now)
    if frame is None:
      self.streak = 0
      out["frameReason"] = reason
      return out
    (y_half, u, v), width = frame
    cam = PR.camera_for_width(int(width))
    if cam is None:
      self.streak = 0
      out["frameReason"] = "unknown_camera"
      return out
    out["gate"] = G.CHECKED
    t0 = time.monotonic()
    reds = self._reds(y_half, u, v, cam, path, view)
    out["scanMs"] = (time.monotonic() - t0) * 1e3
    if out["scanMs"] > BUDGET_MS:
      self.strikes += 1
      if self.strikes >= BUDGET_STRIKES:
        self.pause_until = now + BUDGET_PAUSE_S
        self.strikes = 0
    else:
      self.strikes = 0
    out["redTotal"] = min(len(reds), 255)
    pick, n_in = PR.pick_head(reds, path, cam, view)
    out["headsInPath"] = min(n_in, 255)
    self.commit.note_red(pick is not None, mres)
    if pick is None:
      self.streak = 0
      return out
    if not mapped:
      # No mapped line: the head's own distance stands in for it. A first sighting inside the point of
      # no return is not reacted to (but still reported to the learner); a stop already in progress is.
      late = speed >= G.COMMIT_MIN_MS and G.time_to_line(pick.dist_m, speed) < G.COMMIT_S and now >= self.escalate_until
      self.sighting = {"dist_m": float(pick.dist_m), "conf": PR.confidence(pick, self.streak + 1), "suppressed": late}
      if late:
        self.streak = 0
        out["frameReason"] = "committed"
        return out
      self.escalate_until = now + ESCALATE_S
    self.streak = min(self.streak + 1, 255)
    lamp = pick.lamp
    out.update(redInPath=True, streak=self.streak, distM=float(pick.dist_m), pathM=float(pick.path_m),
               lateralM=float(pick.lateral_m), pickX=float(lamp.x), pickY=float(lamp.y), pickSize=float(lamp.size),
               confidence=PR.confidence(pick, self.streak),
               reason=(f"head({lamp.x:.0f},{lamp.y:.0f}) d={pick.dist_m:.0f}m lat={pick.lateral_m:+.1f}m"
                       + f" size_ratio={pick.size_ratio:.2f}"))
    return out

  def _reds(self, y_half, u, v, cam, path, view):
    """Sane red lamps in the path region only, in full-frame pixels."""
    from openpilot.selfdrive.stoplightd.detect import find_lamps
    from openpilot.selfdrive.stoplightd.tracker import REF_WIDTH, lamp_filter
    boxes = PR.path_region_boxes(path, cam, view)
    cols = PR.region_columns(boxes)
    if cols is None:
      return []
    rows_half = y_half.shape[0]
    full_h = rows_half * 2
    top = max(0.0, min(b[2] - b[4] for b in boxes) - ROW_MARGIN_PX)
    bottom = min(float(full_h), max(b[2] + b[4] for b in boxes) + ROW_MARGIN_PX)
    if bottom - top < 32.0:
      return []
    # Half-res column window aligned to the detector's 4 px cells.
    width_half = y_half.shape[1]
    c0 = max(0, int(cols[0] / 2.0) // 4 * 4)
    c1 = min(width_half, int(math.ceil(cols[1] / 2.0 / 4.0)) * 4)
    if c1 - c0 < 16:
      return []
    sub = (y_half[:, c0:c1], u[:, c0:c1], v[:, c0:c1])
    lamps = find_lamps(*sub, roi_top=top / full_h, roi_bottom=bottom / full_h)
    shifted = [dataclasses.replace(lp, x=lp.x + c0 * 2.0) for lp in lamps if lp.color == "red"]
    reds, _greens = lamp_filter(shifted, cam.width / REF_WIDTH, float(full_h))
    return reds


def _publish(pm, messaging, out: dict) -> None:
  msg = messaging.new_message("redLightPathNAP", valid=True)
  body = msg.redLightPathNAP
  for key, value in out.items():
    setattr(body, key, value)
  pm.send("redLightPathNAP", msg)


def _run() -> None:
  import cereal.messaging as messaging
  from openpilot.common.gps import get_gps_location_service
  from openpilot.common.params import Params
  from openpilot.selfdrive.mapd.db_paths import osm_dir
  from openpilot.selfdrive.stoplightd.gate import speed_from_pose
  from openpilot.selfdrive.stoplightd.stoplightd import RoadCamera

  params = Params()
  # Conflated: the socket keeps only the newest message, so a 1 Hz loop never
  # wakes for or drains a 20 Hz stream. livePose, GPS and modelV2 are all under
  # the msgq reader cap (test_msgq_reader_budget counts these).
  model_sock = messaging.sub_sock("modelV2", conflate=True)
  pose_sock = messaging.sub_sock("livePose", conflate=True)
  gps_sock = messaging.sub_sock(get_gps_location_service(params), conflate=True)
  pm = messaging.PubMaster(["redLightPathNAP"])
  core = RedLightPath()
  cam = RoadCamera()
  sigmap = G.SignalMap()
  heading = G.Heading()
  learner = SL.LearnTracker(osm_dir)
  enabled = _bool_param(params, PARAM, False)
  max_ms = G.max_ms_from_param(None)
  calib = _DEFAULT_CALIB
  path = None
  path_t = -1e9
  speed = None
  speed_t = -1e9
  next_param = 0.0
  next_cal = 0.0

  while True:
    start = time.monotonic()
    if start >= next_param:
      enabled = _bool_param(params, PARAM, False)
      try:
        max_ms = G.max_ms_from_param(params.get(PARAM_MAX_MPH, return_default=True))
      except Exception:
        max_ms = G.max_ms_from_param(None)
      next_param = start + PARAM_REFRESH_S
    if start >= next_cal:
      calib = calib_from_params(params)
      next_cal = start + CAL_REFRESH_S

    pose = messaging.recv_one_or_none(pose_sock)
    if pose is not None:
      try:
        vel = pose.livePose.velocityDevice
        speed = speed_from_pose(vel.x, vel.y, bool(vel.valid))
        speed_t = start
      except Exception:
        speed = None
    fix = messaging.recv_one_or_none(gps_sock)
    if fix is not None:
      try:
        g = getattr(fix, fix.which())
        heading.update(start, g.latitude, g.longitude, g.bearingDeg, g.speed, bool(getattr(g, "hasFix", True)))
      except Exception:
        pass
    mdl = messaging.recv_one_or_none(model_sock)
    if mdl is not None and enabled:
      try:
        pos = mdl.modelV2.position
        path = PR.path_from_lists(pos.x, pos.y, pos.z, calib[3])
        path_t = start
      except Exception:
        path = None

    if enabled:
      v_now = speed if (start - speed_t) <= POSE_STALE_S else None
      cur_path = path if (start - path_t) <= MODEL_STALE_S else None

      def _map(now=start, v=v_now):
        if not heading.fresh(now) or v is None:
          return G.MapResult(G.MAP_UNKNOWN, -1.0, G.map_range_m(v or 0.0))
        return sigmap.lookup(now, heading.lat, heading.lon, heading.bearing, v)

      try:
        out = core.step(start, speed=v_now, max_ms=max_ms, map_fn=_map, path=cur_path, calib=calib,
                        frame_fn=cam.grab)
        out["enabled"] = True
        _publish(pm, messaging, out)
      except Exception:
        pass
      try:
        learner.update(start, core.sighting, heading.lat, heading.lon, heading.bearing, heading.fresh(start))
      except Exception:
        pass
    time.sleep(max(0.0, 1.0 / HZ - (time.monotonic() - start)))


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
