"""Learning stop signs from driving (stopmapd feeds it every tick).

Two ways a stop gets into the learned file, both only where the car itself then
came to a stop (the driver finishes every stop on this car):

- SRC_CAM: stopverifyd's camera confirmed a stop sign (source 1) during a stop
  request, day or night. The sign is placed at the confirmation point + its
  distance along the heading; the car must then get below CAM_STOP_V within
  CAM_STOP_M of that line. One such confirmation makes it active (the planner
  may use it). There is no daylight gate: any camera confirmation counts.
- SRC_INTENT: the model's stop request where the car came to a standstill with no
  light seen, no lead in front and a real approach speed beforehand. These stay
  log-only candidates (no planner effect) until a camera confirmation at the
  same spot promotes them to SRC_CAM. A phantom slowdown is not recorded
  because nothing is written without a standstill.

Nothing is learned without a good GPS fix and heading. An intent is also skipped
when a seed or already-active learned stop covers the spot.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from openpilot.selfdrive.nap_stopmap.store import SRC_CAM, SRC_INTENT, StopMap, local

STOP_V = 1.0                 # m/s: a standstill (driver brake) at the end of the request
CAM_STOP_V = 2.5             # m/s: after a camera sign the car must at least get this slow ...
CAM_STOP_M = 30.0            # ... within this of the sign's line
APPROACH_MIN_V = 6.0         # m/s: the request must start from real driving (not a lot crawl)
GPS_ACC_MAX_M = 12.0
LEAD_NEAR_M = 60.0
EPISODE_MAX_S = 40.0
LINE_AHEAD_OF_STOP_M = 2.0   # a stopped car's front is ~2 m short of the line
COVERED_M = 30.0


@dataclass
class Tick:
  t: float
  lat: float
  lon: float
  bearing: float
  gps_ok: bool
  v: float
  req: int                   # longitudinalPlan.napStopVerifyReq
  cam_sign: bool = False     # stopVerifyNAP: stopSign with stopSignSource 1 (camera), for this req
  cam_sign_dist: float = -1.0
  light_seen: bool = False   # any red / yellow / green head (or green seen) in the answer
  lead_near: bool = False


class StopLearner:
  def __init__(self, smap: StopMap, drive: str) -> None:
    self.map = smap
    self.drive = drive
    self.ep: dict | None = None
    self.learned_now: list[tuple[int, float, float]] = []

  def _covered(self, lat: float, lon: float, brg: float) -> bool:
    m = self.map.ahead(lat, lon, brg, reach=COVERED_M)
    return m is not None and m.dist_m <= COVERED_M

  def step(self, k: Tick) -> None:
    ep = self.ep
    if ep is None:
      if k.req and k.gps_ok and k.v >= APPROACH_MIN_V:
        self.ep = {"req": k.req, "t0": k.t, "light": False, "lead": False, "cam": None, "stop": None}
      return
    if k.t - ep["t0"] > EPISODE_MAX_S:
      self._finish()
      return
    ep["light"] |= k.light_seen
    ep["lead"] |= k.lead_near
    if k.req == ep["req"] and k.cam_sign and k.cam_sign_dist > 0 and k.gps_ok and ep["cam"] is None:
      my = 111320.0
      mx = my * math.cos(math.radians(k.lat))
      d = k.cam_sign_dist - 1.0
      r = math.radians(k.bearing)
      ep["cam"] = (k.lat + d * math.cos(r) / my, k.lon + d * math.sin(r) / mx, k.bearing)
    if ep["stop"] is None and k.gps_ok and k.v <= CAM_STOP_V and ep["cam"] is not None:
      f, _ = local(k.lat, k.lon, k.bearing, ep["cam"][0], ep["cam"][1])
      if -5.0 <= f <= CAM_STOP_M:
        ep["cam_ok"] = True
    if ep["stop"] is None and k.gps_ok and k.v <= STOP_V:
      ep["stop"] = (k.lat, k.lon, k.bearing)
    if ep["stop"] is not None or (k.req != ep["req"] and k.v > APPROACH_MIN_V):
      self._finish()

  def _finish(self) -> None:
    ep, self.ep = self.ep, None
    if ep is None:
      return
    if ep["cam"] is not None and ep.get("cam_ok"):
      la, lo, b = ep["cam"]
      self.map.learned.add(la, lo, b, SRC_CAM, self.drive)
      self.learned_now = (self.learned_now + [(SRC_CAM, la, lo)])[-20:]
      return
    if ep["stop"] is None or ep["light"] or ep["lead"]:
      return
    la, lo, b = ep["stop"]
    my = 111320.0
    mx = my * math.cos(math.radians(la))
    r = math.radians(b)
    la += LINE_AHEAD_OF_STOP_M * math.cos(r) / my
    lo += LINE_AHEAD_OF_STOP_M * math.sin(r) / mx
    if self._covered(la - 10.0 * math.cos(r) / my, lo - 10.0 * math.sin(r) / mx, b):
      return
    self.map.learned.add(la, lo, b, SRC_INTENT, self.drive)
    self.learned_now = (self.learned_now + [(SRC_INTENT, la, lo)])[-20:]
