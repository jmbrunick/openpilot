#!/usr/bin/env python3
"""EV Draggy daemon (draghyd). Onroad only. Reads car state, bus 0 drive-unit CAN
and pitch; runs the on-command timer; writes status + completed runs to
/data/media/0/ev/. Never publishes anything and never touches controls.

Pitch: deviceMotion.orientationNED.y is in the device frame, so the comma's
mount tilt is removed with live calibration:
  pitch = deviceMotion.orientationNED.y + extrinsicsCalibration.rpyCalib[1]
which matches carControl.orientationNED[1] used by the EV hill logic
(positive = uphill).
"""
from __future__ import annotations

import time

from openpilot.selfdrive.ev.draggy import store
from openpilot.selfdrive.ev.draggy.can_power import DI_TORQUE1_ADDR, DI_TORQUE1_BUS, decode_di_torque1
from openpilot.selfdrive.ev.draggy.timer import DONE, IDLE, RUNNING, DraggyTimer

ENABLED_PARAM = "EVDraggyEnabled"
PARAM_REFRESH_S = 1.0
IDLE_STATUS_PERIOD_S = 0.25
ACTIVE_STATUS_PERIOD_S = 0.1


def _pitch_from(sm) -> float | None:
  try:
    pitch = float(sm["deviceMotion"].orientationNED.y)
  except Exception:
    return None
  try:
    rpy = list(sm["extrinsicsCalibration"].rpyCalib)
    if len(rpy) == 3:
      pitch += float(rpy[1])
  except Exception:
    pass
  return pitch


def main() -> None:
  import openpilot.cereal.messaging as messaging
  from openpilot.common.params import Params
  from openpilot.common.realtime import Ratekeeper
  from openpilot.common.swaglog import cloudlog

  params = Params()
  sm = messaging.SubMaster(["carState", "can", "deviceMotion", "extrinsicsCalibration"])
  rk = Ratekeeper(100, print_delay_threshold=None)
  timer = DraggyTimer()
  base = store.data_dir()
  last_param = 0.0
  last_status = 0.0
  last_status_key = None

  while True:
    sm.update(10)
    now = time.monotonic()

    if now - last_param >= PARAM_REFRESH_S:
      last_param = now
      try:
        timer.enabled = params.get_bool(ENABLED_PARAM) if params.get(ENABLED_PARAM) is not None else True
      except Exception:
        timer.enabled = True
      try:
        timer.metric = params.get_bool("IsMetric")
      except Exception:
        timer.metric = False

    for c in store.pop_commands(base, now):
      cmd = c.get("cmd")
      if cmd == "delete":
        store.delete_run(str(c.get("id", "")), base)
      elif cmd == "clear":
        store.clear_runs(base)
      elif cmd in ("arm", "cancel", "again", "dismiss"):
        timer.command(cmd, now)

    if sm.updated["can"]:
      for evt in sm["can"]:
        if evt.address == DI_TORQUE1_ADDR and evt.src == DI_TORQUE1_BUS:
          dec = decode_di_torque1(evt.dat)
          if dec is not None:
            timer.set_power(now, dec[0], dec[1])

    if sm.updated["deviceMotion"] or sm.updated["extrinsicsCalibration"]:
      timer.set_pitch(_pitch_from(sm))

    if sm.updated["carState"]:
      cs = sm["carState"]
      t = sm.logMonoTime["carState"] / 1e9
      timer.update(t, float(cs.vEgo), str(cs.gearShifter))

    run = timer.take_pending_save()
    if run is not None:
      try:
        store.append_run(run, base)
        cloudlog.info(f"draghyd: saved run {run.get('id')} 0-60={run.get('t_0_60_mph')}")
      except Exception:
        cloudlog.exception("draghyd: could not save run")

    period = ACTIVE_STATUS_PERIOD_S if timer.state in (RUNNING, DONE) else IDLE_STATUS_PERIOD_S
    if now - last_status >= period:
      st = timer.status()
      key = (st["state"], st["offer"], st["enabled"], st["metric"], round(st["elapsed_s"], 1),
             round(st["speed_ms"], 1), st["result"].get("id") if st["result"] else None)
      # keep writing periodically so readers can tell draghyd is alive
      if key != last_status_key or now - last_status >= 1.0 or timer.state not in (IDLE,):
        st["mono"] = now
        st["wall"] = time.time()  # noqa: TID251  wall clock for display only
        try:
          store.write_status(st, base)
        except Exception:
          pass
        last_status_key = key
      last_status = now

    rk.keep_time()


if __name__ == "__main__":
  main()
