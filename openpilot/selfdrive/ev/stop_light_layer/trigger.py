"""Map-assisted pre-trigger logic for stopverifyd and stoplightd.

The map only wakes the existing camera checks ahead of time; the camera always
decides traffic-light color and confirms stop signs. Where there is no map
coverage, camera-only triggers run unchanged.
"""
from __future__ import annotations

from dataclasses import dataclass

from openpilot.common.constants import CV

STOP_PRETRIGGER_M = 120.0
SIGNAL_PRETRIGGER_M = 150.0
MAP_STALE_S = 1.5

# stoplightd pre-arm when approaching a mapped traffic signal at low speed
SIGNAL_APPROACH_M = 60.0
SIGNAL_APPROACH_MAX_V = 15.0 * CV.MPH_TO_MS


def effective_verify_req(
  plan_req: int,
  *,
  stop_active: bool = False,
  stop_dist_m: float = -1.0,
  signal_active: bool = False,
  signal_dist_m: float = -1.0,
  map_fresh: bool = True,
) -> int:
  """Return the verify request for stopverifyd.

  Preserves any planner request (plan_req > 0). When plan_req == 0 and a fresh
  mapped stop or traffic signal is within pre-trigger range ahead, returns 1 so
  the camera check starts early.
  """
  if int(plan_req) > 0:
    return int(plan_req)
  if not map_fresh:
    return 0
  if stop_active and 0.0 <= stop_dist_m <= STOP_PRETRIGGER_M:
    return 1
  if signal_active and 0.0 <= signal_dist_m <= SIGNAL_PRETRIGGER_M:
    return 1
  return 0


@dataclass
class StoplightMapTrigger:
  """Optional map pre-arm for stoplightd; never suppresses camera-only operation."""

  signal_active: bool = False
  signal_dist_m: float = -1.0
  signal_t: float = -1e9

  def on_stop_map(self, now: float, signal_active: bool, signal_dist_m: float) -> None:
    self.signal_active = bool(signal_active)
    self.signal_dist_m = float(signal_dist_m)
    self.signal_t = float(now)

  def pre_armed(self, now: float, speed_ms: float | None, in_drive: bool) -> bool:
    if not in_drive or speed_ms is None or speed_ms > SIGNAL_APPROACH_MAX_V:
      return False
    if (now - self.signal_t) > MAP_STALE_S:
      return False
    return self.signal_active and 0.0 <= self.signal_dist_m <= SIGNAL_APPROACH_M
