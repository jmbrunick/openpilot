"""On-demand camera check behind a model stop request (Experimental Mode, Pre-AP).

The planner's model-speed blend (controls/lib/nap_model_speed.py) raises a
request id in longitudinalPlan.napStopVerifyReq the moment the driving
model's plan turns toward a stop. While a request is up, stopverifyd reads
the road camera at RATE_HZ and answers with what it sees over the planned
path: a lit red, yellow or green signal head (lights.scan) and a stop sign,
from the red-octagon finder (selfdrive/nap_stopsign) on the same frame or
from the optional other-sign reader (speedsignd EVSignOthers) when it is
installed and confirms one. With no request the camera is not read at all.

This module only reports; the planner decides (time to the line, the late
yellow rule, timeouts). Streaks reset with each new request id so an answer
always belongs to the request it echoes.
"""
from __future__ import annotations

import math
import time

from openpilot.selfdrive.nap_stopverify import lights as L
from openpilot.selfdrive.nap_stopverify import pathregion as PR
from openpilot.selfdrive.nap_stopsign import detect as SS

RATE_HZ = 5.0
IDLE_POLL_S = 0.1
CONFIRM_FRAMES = {L.RED: 2, L.YELLOW: 3, L.GREEN: 2}
LIGHT_CODE = {"": 0, L.GREEN: 1, L.YELLOW: 2, L.RED: 3}
BUDGET_MS = 120.0           # one scan over this, three times running, pauses the camera for PAUSE_S
BUDGET_STRIKES = 3
PAUSE_S = 5.0
SIGN_STALE_S = 2.0
STOP_SIGN_CAM = True        # camera octagon finder (Experimental Mode already gates the daemon)


def blank_out(req_id: int = 0) -> dict:
  return {
    "reqId": int(req_id), "active": False, "light": 0, "lightStreak": 0, "lightDistM": -1.0, "lightLateralM": 0.0,
    "lightConf": 0.0, "greenSeen": False, "redSeen": False, "yellowSeen": False, "stopSign": False,
    "stopSignConf": 0.0, "signReader": False, "frames": 0, "scanMs": 0.0, "frameReason": "",
    "nRed": 0, "nYellow": 0, "nGreen": 0, "stopSignDistM": -1.0, "stopSignSource": 0, "stopSignHits": 0,
  }


class CameraVerifier:
  """step() takes plain values so tests can fake every input."""

  def __init__(self, lateral_max_m: float | None = None, stop_sign_cam: bool = STOP_SIGN_CAM):
    self.lateral_max_m = lateral_max_m  # None: lights.LATERAL_MAX_M
    self.stop_sign_cam = bool(stop_sign_cam)
    self.signs = SS.StopSignTracker()
    self.req = 0
    self._new_request(0)
    self.strikes = 0
    self.pause_until = -1e9

  def _new_request(self, req_id: int) -> None:
    self.req = int(req_id)
    self.color = ""
    self.streak = 0
    self.frames = 0
    self.seen = {L.RED: False, L.YELLOW: False, L.GREEN: False}
    if hasattr(self, "signs"):
      self.signs.reset()
    self.sign_dist = -1.0
    self.sign_conf = 0.0
    self.last_hit = None
    self.last_counts = (0, 0, 0)

  def step(self, now: float, req_id: int, path, calib, frame_fn, sign=None) -> dict:
    """One check. sign: (family, confirmed, conf, reader_ok, age_s) from otherSignsNAP, or None."""
    req_id = int(req_id or 0)
    if req_id != self.req:
      self._new_request(req_id)
    out = blank_out(req_id)
    if req_id == 0:
      return out
    out["active"] = True
    if sign is not None:
      family, confirmed, conf, reader_ok, age = sign
      out["signReader"] = bool(reader_ok)
      if reader_ok and family == "stop" and confirmed and age <= SIGN_STALE_S:
        out["stopSign"] = True
        out["stopSignConf"] = float(conf)
        out["stopSignSource"] = 2
    self._fill(out)
    if now < self.pause_until:
      out["frameReason"] = "budget_pause"
      return out
    if path is None:
      out["frameReason"] = "no_path"
      return out
    frame, reason = frame_fn(now)
    if frame is None:
      out["frameReason"] = reason
      return out
    (y_half, u, v), width = frame
    cam = PR.camera_for_width(int(width))
    if cam is None:
      out["frameReason"] = "unknown_camera"
      return out
    roll, pitch, yaw = calib[0], calib[1], calib[2]
    t0 = time.monotonic()
    view = PR.view_from_calib(roll, pitch, yaw)
    # Alternate light and stop-sign passes across scans so each scan stays well under BUDGET_MS.
    run_sign = self.stop_sign_cam and (self.frames % 2 == 1)
    if run_sign:
      try:
        _, self.sign_dist, self.sign_conf = self.signs.update(SS.find_stop_signs(y_half, u, v, cam, view, path))
      except Exception:
        self.sign_dist, self.sign_conf = -1.0, 0.0
    else:
      fl = L.scan(y_half, u, v, cam, path, view, self.lateral_max_m)
      if fl.color and fl.color == self.color:
        self.streak = min(self.streak + 1, 255)
      else:
        self.color, self.streak = fl.color, (1 if fl.color else 0)
      if self.color and self.streak >= CONFIRM_FRAMES[self.color]:
        self.seen[self.color] = True
      self.last_hit = fl.hit
      self.last_counts = (min(fl.n_red, 255), min(fl.n_yellow, 255), min(fl.n_green, 255))
    out["scanMs"] = (time.monotonic() - t0) * 1e3
    self._budget(now, out["scanMs"])
    self.frames = min(self.frames + 1, 65535)
    self._fill(out)
    out.update(nRed=self.last_counts[0], nYellow=self.last_counts[1], nGreen=self.last_counts[2])
    if self.last_hit is not None:
      out["lightDistM"] = float(self.last_hit.dist_m)
      out["lightLateralM"] = float(self.last_hit.lateral_m)
      out["lightConf"] = float(PR.confidence(self.last_hit, self.streak))
    return out

  def _fill(self, out: dict) -> None:
    confirmed = bool(self.color) and self.streak >= CONFIRM_FRAMES[self.color]
    out["light"] = LIGHT_CODE[self.color] if confirmed else 0
    out["lightStreak"] = int(self.streak)
    out["greenSeen"] = self.seen[L.GREEN]
    out["redSeen"] = self.seen[L.RED]
    out["yellowSeen"] = self.seen[L.YELLOW]
    out["frames"] = int(self.frames)
    out["stopSignHits"] = sum(1 for s in self.signs.hist if s is not None)
    if self.signs.confirmed:
      out["stopSign"] = True
      out["stopSignConf"] = max(float(out["stopSignConf"]), float(self.sign_conf))
      out["stopSignDistM"] = float(self.sign_dist)
      out["stopSignSource"] = 1

  def _budget(self, now: float, ms: float) -> None:
    if not math.isfinite(ms) or ms > BUDGET_MS:
      self.strikes += 1
      if self.strikes >= BUDGET_STRIKES:
        self.pause_until = now + PAUSE_S
        self.strikes = 0
    else:
      self.strikes = 0
