#!/usr/bin/env python3
"""stopverifyd: camera check on demand for the model-speed blend's stop requests.

Runs only while Experimental Mode is on (process_config). Idle it reads one
conflated longitudinalPlan message every 0.1 s and never touches the camera.
When the planner raises napStopVerifyReq it reads the road camera at 5 Hz
(nice 19, cores 0-3, only the path-region columns) and publishes
stopVerifyNAP until the request drops. Optional in the manager: a crash
cannot block engage, and the planner treats a silent verifier as "not
verified" (the blend then only eases off up to 5 mph).
"""
from __future__ import annotations

import math
import os
import time

from openpilot.selfdrive.nap_stopverify import pathregion as PR
from openpilot.selfdrive.ev.stop_light_layer import MAP_STALE_S, effective_verify_req
from openpilot.selfdrive.nap_stopverify.verify import IDLE_POLL_S, RATE_HZ, CameraVerifier

PLAN_STALE_S = 0.5
MODEL_STALE_S = 0.5
CAL_REFRESH_S = 10.0
NICE = 19
CORES = [0, 1, 2, 3]
_DEFAULT_CALIB = (0.0, 0.0, 0.0, 1.22)


def calib_from_params(params):
  """(roll, pitch, yaw, height) from CalibrationParams. Defaults when missing."""
  try:
    raw = params.get("CalibrationParams")
  except Exception:
    raw = None
  if not raw:
    return _DEFAULT_CALIB
  try:
    from openpilot.cereal import log
    with log.Event.from_bytes(raw) as msg:
      cal = msg.extrinsicsCalibration
      rpy = [float(v) for v in cal.rpyCalib]
      heights = [float(v) for v in cal.height]
  except Exception:
    return _DEFAULT_CALIB
  if len(rpy) < 3 or not all(math.isfinite(v) for v in rpy[:3]):
    return _DEFAULT_CALIB
  height = heights[0] if heights and math.isfinite(heights[0]) and heights[0] > 0.2 else 1.22
  return (rpy[0], rpy[1], rpy[2], height)


def _publish(pm, messaging, out: dict) -> None:
  msg = messaging.new_message("stopVerifyNAP", valid=True)
  body = msg.stopVerifyNAP
  for key, value in out.items():
    setattr(body, key, value)
  pm.send("stopVerifyNAP", msg)


def _run() -> None:
  import openpilot.cereal.messaging as messaging
  from openpilot.common.params import Params
  from openpilot.selfdrive.stoplightd.stoplightd import RoadCamera

  params = Params()
  plan_sock = messaging.sub_sock("longitudinalPlan", conflate=True)
  model_sock = messaging.sub_sock("modelV2", conflate=True)
  sign_sock = messaging.sub_sock("otherSignsNAP", conflate=True)
  stopmap_sock = messaging.sub_sock("stopMapNAP", conflate=True)
  pm = messaging.PubMaster(["stopVerifyNAP"])
  core = CameraVerifier()
  cam = RoadCamera()
  calib = calib_from_params(params)
  next_cal = time.monotonic() + CAL_REFRESH_S
  req, req_t = 0, -1e9
  path, path_t = None, -1e9
  sign, sign_t = None, -1e9
  map_stop_active, map_stop_dist, map_sig_active, map_sig_dist, map_t = False, -1.0, False, -1.0, -1e9
  was_active = False

  while True:
    start = time.monotonic()
    plan = messaging.recv_one_or_none(plan_sock)
    if plan is not None:
      try:
        req = int(plan.longitudinalPlan.napStopVerifyReq)
        req_t = start
      except Exception:
        req = 0
    sm_msg = messaging.recv_one_or_none(stopmap_sock)
    if sm_msg is not None:
      try:
        sm_b = sm_msg.stopMapNAP
        map_stop_active, map_stop_dist = bool(sm_b.active), float(sm_b.distM)
        map_sig_active, map_sig_dist = bool(sm_b.signalActive), float(sm_b.signalDistM)
        map_t = start
      except Exception:
        pass
    plan_req = req if (start - req_t) <= PLAN_STALE_S else 0
    cur_req = effective_verify_req(
      plan_req,
      stop_active=map_stop_active,
      stop_dist_m=map_stop_dist,
      signal_active=map_sig_active,
      signal_dist_m=map_sig_dist,
      map_fresh=(start - map_t) <= MAP_STALE_S,
    )
    if cur_req == 0:
      if was_active:
        try:
          _publish(pm, messaging, core.step(start, 0, None, calib, cam.grab))
        except Exception:
          pass
        was_active = False
      time.sleep(IDLE_POLL_S)
      continue

    if start >= next_cal:
      calib = calib_from_params(params)
      next_cal = start + CAL_REFRESH_S
    mdl = messaging.recv_one_or_none(model_sock)
    if mdl is not None:
      try:
        pos = mdl.modelV2.position
        path = PR.path_from_lists(pos.x, pos.y, pos.z, calib[3])
        path_t = start
      except Exception:
        path = None
    so = messaging.recv_one_or_none(sign_sock)
    if so is not None:
      try:
        o = so.otherSignsNAP
        sign = (str(o.family), bool(o.confirmed), float(o.conf), bool(o.enabled) and not bool(o.readerMissing))
        sign_t = start
      except Exception:
        sign = None
    sign_in = None if sign is None else (*sign, start - sign_t)
    cur_path = path if (start - path_t) <= MODEL_STALE_S else None
    try:
      _publish(pm, messaging, core.step(start, cur_req, cur_path, calib, cam.grab, sign_in))
      was_active = True
    except Exception:
      pass
    time.sleep(max(0.0, 1.0 / RATE_HZ - (time.monotonic() - start)))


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
