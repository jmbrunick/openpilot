#!/usr/bin/env python3
"""stopmapd: stop-sign map lookup and learning for the model-speed blend (Experimental Mode).

At 5 Hz: the nearest stop line ahead that applies to the car's approach (OSM seed
resolved to road + direction, plus learned stops), published as stopMapNAP. The
planner feeds it to the blend's mapped-stop input (node_kind = stop, node_dist).
It also learns stops (learn.py) and saves them to LEARNED_PATH.

Optional in the manager and cheap (a grid lookup, nice 19); a crash or a silent
daemon only means no mapped stop: the blend then behaves as without the map.
"""
from __future__ import annotations

import math
import os
import signal
import sys
import time
import uuid

from openpilot.selfdrive.nap_stopmap.learn import GPS_ACC_MAX_M, LEAD_NEAR_M, StopLearner, Tick
from openpilot.selfdrive.ev.stop_light_layer import StopLightMapProvider
from openpilot.selfdrive.nap_stopmap.store import SRC_NONE, StopMap, lead_reach

RATE_HZ = 5.0
LEAD_STABLE_S = 3.0         # the same trusted stop this long before the planner may lead with it
SAVE_EVERY_S = 30.0
GPS_MAX_AGE_S = 1.5
NICE = 19


_fr_params_cache = None


def _fr_params():
  global _fr_params_cache
  if _fr_params_cache is None:
    from openpilot.common.params import Params
    _fr_params_cache = Params()
  return _fr_params_cache


class LeadGate:
  """The trust bit only once the same stop has been trusted for LEAD_STABLE_S."""

  def __init__(self) -> None:
    self.key: tuple | None = None
    self.t0 = 0.0

  def update(self, m, now: float) -> int:
    if m is None or not m.trust:
      self.key = None
      return 0
    key = (round(m.lat, 5), round(m.lon, 5))
    if key != self.key:
      self.key, self.t0 = key, now
    return int(m.trust) if now - self.t0 >= LEAD_STABLE_S else 0


def build_msg(messaging, m, gps_ok: bool, smap: StopMap, age_s: float, v: float, trust: int = 0, sig=None):
  msg = messaging.new_message("stopMapNAP", valid=True)
  b = msg.stopMapNAP
  b.gpsOk = bool(gps_ok)
  b.seedCount = smap.n_seed
  b.learnedCount = min(len(smap.learned.items), 0xFFFF)
  b.learnedActive = min(sum(1 for s in smap.learned.items if s.active), 0xFFFF)
  if m is None:
    b.active, b.distM, b.source = False, -1.0, SRC_NONE
  else:
    b.active = True
    b.distM = float(max(m.dist_m - v * age_s, 0.0))   # the fix is age_s old
    b.source = int(m.source)
    b.flags = int(m.flags)
    b.trust = int(trust)
    b.lateralM = float(m.lateral_m)
    b.bearingDiffDeg = float(m.bearing_diff)
  if sig is None:
    b.signalActive, b.signalDistM, b.signalFlags, b.signalLateralM = False, -1.0, 0, 0.0
  else:
    b.signalActive = True
    b.signalDistM = float(max(sig.forward_m - v * age_s, 0.0))
    b.signalFlags = int(sig.flags)
    b.signalLateralM = float(sig.lateral_m)
  return msg


def _run() -> None:
  import openpilot.cereal.messaging as messaging
  from openpilot.common.gps import get_gps_location_service
  from openpilot.common.params import Params
  from openpilot.selfdrive.mapd.gps_fix import gps_sample_from_sm

  # One GPS socket and no carState: msgq allows few readers per service (test_msgq_reader_budget).
  gps_sock = get_gps_location_service(Params())
  sm = messaging.SubMaster([gps_sock, "longitudinalPlan", "stopVerifyNAP", "radarState"])
  pm = messaging.PubMaster(["stopMapNAP"])
  smap = StopMap()
  sl_provider = StopLightMapProvider()
  learner = StopLearner(smap, uuid.uuid4().hex[:12])
  last_save = time.monotonic()
  gate = LeadGate()
  try:
    _loop(messaging, gps_sample_from_sm, gps_sock, sm, pm, smap, learner, gate, last_save, sl_provider)
  finally:   # the manager stops us offroad: keep what this drive learned
    sl_provider.close()
    if not smap.learned.refresh() and smap.learned.dirty:
      smap.learned.save()


def _loop(messaging, gps_sample_from_sm, gps_sock: str, sm, pm, smap: StopMap, learner: StopLearner, gate: LeadGate,
          last_save: float, sl_provider: StopLightMapProvider | None = None) -> None:
  while True:
    start = time.monotonic()
    sm.update(0)
    lat, lon, brg, ok = gps_sample_from_sm(sm, now=start, max_age_s=GPS_MAX_AGE_S, max_acc_m=GPS_ACC_MAX_M)
    gps_ok = bool(ok and brg is not None and math.isfinite(brg))
    have_gps = sm.recv_frame.get(gps_sock, -1) > 0
    age = max(0.0, start - sm.recv_time[gps_sock]) if have_gps else 0.0
    v = max(0.0, float(sm[gps_sock].speed)) if have_gps else 0.0
    m = smap.ahead(lat, lon, float(brg), lead_m=lead_reach(v)) if gps_ok else None
    sig_hit = sl_provider.query(lat, lon, float(brg), v).signal if (gps_ok and sl_provider is not None) else None
    pm.send("stopMapNAP", build_msg(messaging, m, gps_ok, smap, age, v, gate.update(m, start), sig=sig_hit))

    try:
      req = int(sm["longitudinalPlan"].napStopVerifyReq)
      sv = sm["stopVerifyNAP"]
      fresh = int(sv.reqId) == req and req != 0
      flashing_yellow = False
      try:
        from openpilot.selfdrive.ev.flashing_red import departure as fr_dep
        flashing_yellow = bool(fr_dep.flashing_yellow_confirmed(_fr_params(), start))
      except Exception:
        pass
      lead = sm["radarState"].leadOne
      learner.step(Tick(
        t=start, lat=lat, lon=lon, bearing=float(brg) if gps_ok else 0.0, gps_ok=gps_ok, v=v, req=req,
        cam_sign=bool(fresh and sv.stopSign and int(sv.stopSignSource) == 1), cam_sign_dist=float(sv.stopSignDistM),
        light_seen=bool(flashing_yellow or (fresh and (int(sv.light) != 0 or bool(sv.greenSeen)))),
        lead_near=bool(lead.present and float(lead.dRel) < LEAD_NEAR_M)))
    except Exception:
      pass
    if start - last_save >= SAVE_EVERY_S:
      last_save = start
      if not smap.learned.refresh() and smap.learned.dirty:   # a cleared file wins over unsaved learning
        smap.learned.save()
    time.sleep(max(0.0, 1.0 / RATE_HZ - (time.monotonic() - start)))


def main() -> None:
  try:
    os.nice(NICE)
  except OSError:
    pass
  signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))
  _run()


if __name__ == "__main__":
  main()
