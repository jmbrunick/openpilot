"""Smooth pre-turn and highway-exit longitudinal speed ceiling from navInstruction.

Pure-Python, ceiling-only helper (never raises cruise speed). Reads navd's
navInstruction message with strict validity, freshness, and maneuver-type
filtering so dropped signals or straight-through roads never phantom-brake.
"""
from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any

# Freshness & range gates
NAV_STALE_S = 5.0           # navd publishes at 1 Hz; stale after 5 s
MAX_APPROACH_DIST_M = 260.0 # start looking ahead within 260 m of maneuver
DECEL_BUFFER_M = 12.0       # reach target turn speed 12 m before intersection

# Comfortable deceleration & rate limits
A_COMFORT_MS2 = 1.35        # target kinematic decel (m/s^2)
A_CAP_DOWN_MAX_MS2 = 1.65   # max downward slew of speed ceiling (m/s^2)
A_CAP_UP_MAX_MS2 = 2.0      # smooth release rate after turn clears (m/s^2)

# Target corner / exit speeds (m/s)
V_SHARP_TURN_MS = 5.5       # ~12.3 mph (sharp turn, u-turn)
V_STANDARD_TURN_MS = 7.0    # ~15.7 mph (standard left/right turn, roundabout)
V_ARRIVE_MS = 6.5           # ~14.5 mph (final destination arrival)
V_SLIGHT_TURN_MS = 13.5     # ~30.2 mph (slight left/right turn)
V_OFF_RAMP_MS = 14.0        # ~31.3 mph (highway off-ramp)
V_OFF_RAMP_SHARP_MS = 12.0  # ~26.8 mph (sharp off-ramp)
V_FORK_MS = 15.5            # ~34.7 mph (highway fork)

_NO_CAP_TYPES = frozenset({
  "",
  "continue",
  "straight",
  "depart",
  "new name",
  "notification",
  "use lane",
  "merge",
  "on ramp",
})

_ROUNDABOUT_TYPES = frozenset({
  "roundabout",
  "rotary",
  "roundabout turn",
  "exit roundabout",
  "exit rotary",
})

_SHARP_MODIFIERS = frozenset({
  "uturn",
  "u-turn",
  "sharp left",
  "sharp right",
})

_STANDARD_MODIFIERS = frozenset({
  "left",
  "right",
})

_SLIGHT_MODIFIERS = frozenset({
  "slight left",
  "slight right",
})


@dataclass(frozen=True)
class NavTurnSpeedResult:
  v_cap_ms: float | None
  target_turn_v_ms: float | None
  active: bool
  maneuver_label: str = ""


def nav_turn_slow_enabled(params: Any) -> bool:
  if params is None:
    return False
  try:
    return bool(params.get_bool("EVNavTurnSlowEnabled"))
  except Exception:
    return False


def classify_maneuver_speed(maneuver_type: str | None, maneuver_modifier: str | None) -> float | None:
  """Return target corner speed (m/s) for a Mapbox/navd maneuver, or None for no cap."""
  m_type = str(maneuver_type or "").strip().lower()
  m_mod = str(maneuver_modifier or "").strip().lower()

  if m_type in _NO_CAP_TYPES:
    return None

  if m_type == "uturn":
    return V_SHARP_TURN_MS

  if m_type in _ROUNDABOUT_TYPES:
    return V_STANDARD_TURN_MS

  if m_type == "arrive":
    return V_ARRIVE_MS

  if m_type == "off ramp":
    if m_mod in _SHARP_MODIFIERS:
      return V_OFF_RAMP_SHARP_MS
    return V_OFF_RAMP_MS

  if m_type == "fork":
    if m_mod == "straight":
      return None
    if m_mod in _SHARP_MODIFIERS:
      return V_OFF_RAMP_SHARP_MS
    return V_FORK_MS

  if m_type in ("turn", "end of road"):
    if m_mod == "straight":
      return None
    if m_mod in _SHARP_MODIFIERS:
      return V_SHARP_TURN_MS
    if m_mod in _STANDARD_MODIFIERS:
      return V_STANDARD_TURN_MS
    if m_mod in _SLIGHT_MODIFIERS:
      return V_SLIGHT_TURN_MS
    return V_STANDARD_TURN_MS if m_type == "end of road" else None

  # Unknown maneuver type: never phantom-brake.
  return None


def kinematic_approach_speed(
  distance_m: float,
  v_turn_ms: float,
  *,
  a_comfort_ms2: float = A_COMFORT_MS2,
  buffer_m: float = DECEL_BUFFER_M,
) -> float:
  """Kinematic speed profile reaching v_turn_ms at buffer_m before the maneuver."""
  d_eff = max(0.0, float(distance_m) - float(buffer_m))
  return math.sqrt(max(0.0, float(v_turn_ms)) ** 2 + 2.0 * max(0.1, float(a_comfort_ms2)) * d_eff)


class NavTurnSpeedController:
  """Rate-limited speed ceiling controller for approaching navigation turns."""

  def __init__(
    self,
    *,
    max_approach_dist_m: float = MAX_APPROACH_DIST_M,
    a_comfort_ms2: float = A_COMFORT_MS2,
    buffer_m: float = DECEL_BUFFER_M,
  ) -> None:
    self.max_approach_dist_m = float(max_approach_dist_m)
    self.a_comfort_ms2 = float(a_comfort_ms2)
    self.buffer_m = float(buffer_m)
    self._v_cap: float | None = None

  def reset(self) -> None:
    self._v_cap = None

  def update(
    self,
    *,
    valid: bool,
    maneuver_type: str,
    maneuver_modifier: str,
    maneuver_distance_m: float,
    v_ego: float,
    v_cruise: float,
    dt: float,
    age_s: float = 0.0,
  ) -> NavTurnSpeedResult:
    """Compute a ceiling-only speed cap (<= v_cruise) or None when inactive."""
    v_cruise_f = max(0.0, float(v_cruise))
    v_ego_f = max(0.0, float(v_ego))
    dt_f = max(0.0, float(dt))

    target_v: float | None = None
    label = f"{maneuver_type}:{maneuver_modifier}".strip(":")

    dist_ok = (
      math.isfinite(maneuver_distance_m)
      and 0.0 < maneuver_distance_m <= self.max_approach_dist_m
    )
    fresh_ok = math.isfinite(age_s) and 0.0 <= age_s <= NAV_STALE_S

    if valid and fresh_ok and dist_ok:
      target_v = classify_maneuver_speed(maneuver_type, maneuver_modifier)

    if target_v is None:
      return self._release(v_cruise_f, dt_f)

    v_kin = kinematic_approach_speed(
      maneuver_distance_m,
      target_v,
      a_comfort_ms2=self.a_comfort_ms2,
      buffer_m=self.buffer_m,
    )

    if v_kin >= v_cruise_f:
      return self._release(v_cruise_f, dt_f)

    if self._v_cap is None:
      # Start from current ego speed (bounded by v_cruise) so engaging mid-approach
      # eases down smoothly rather than snapping abruptly below v_ego.
      start_v = min(v_cruise_f, max(v_ego_f, target_v))
      v_cap = max(v_kin, start_v - A_CAP_DOWN_MAX_MS2 * dt_f)
    elif v_kin < self._v_cap:
      v_cap = max(v_kin, self._v_cap - A_CAP_DOWN_MAX_MS2 * dt_f)
    else:
      v_cap = min(v_kin, self._v_cap + A_CAP_UP_MAX_MS2 * dt_f)

    v_cap = min(v_cruise_f, max(target_v, v_cap))
    self._v_cap = v_cap
    return NavTurnSpeedResult(
      v_cap_ms=v_cap,
      target_turn_v_ms=target_v,
      active=True,
      maneuver_label=label,
    )

  def _release(self, v_cruise_f: float, dt_f: float) -> NavTurnSpeedResult:
    if self._v_cap is None:
      return NavTurnSpeedResult(v_cap_ms=None, target_turn_v_ms=None, active=False)
    next_v = self._v_cap + A_CAP_UP_MAX_MS2 * dt_f
    if next_v >= v_cruise_f:
      self._v_cap = None
      return NavTurnSpeedResult(v_cap_ms=None, target_turn_v_ms=None, active=False)
    self._v_cap = next_v
    return NavTurnSpeedResult(v_cap_ms=next_v, target_turn_v_ms=None, active=True, maneuver_label="release")

  def update_from_sm(
    self,
    sm: Any,
    v_ego: float,
    v_cruise: float,
    dt: float,
    *,
    now_mono_s: float | None = None,
  ) -> float | None:
    """Safe SubMaster / dict adapter for longitudinal_planner.py."""
    try:
      services = getattr(sm, "services", None)
      if services is not None and "navInstruction" not in services:
        return self._release(max(0.0, float(v_cruise)), max(0.0, float(dt))).v_cap_ms
      nav = sm["navInstruction"]
    except (KeyError, TypeError):
      return self._release(max(0.0, float(v_cruise)), max(0.0, float(dt))).v_cap_ms

    valid = True
    age_s = 0.0
    sm_valid = getattr(sm, "valid", None)
    sm_alive = getattr(sm, "alive", None)
    sm_mono = getattr(sm, "logMonoTime", None)
    if isinstance(sm_valid, dict):
      valid = valid and bool(sm_valid.get("navInstruction", False))
    if isinstance(sm_alive, dict):
      valid = valid and bool(sm_alive.get("navInstruction", False))
    if isinstance(sm_mono, dict):
      msg_ns = sm_mono.get("navInstruction", 0)
      if not msg_ns:
        valid = False
      else:
        ref_ns = int(now_mono_s * 1e9) if now_mono_s is not None else max(
          int(sm_mono.get("modelV2", 0) or 0),
          int(msg_ns),
        )
        if ref_ns > 0:
          age_s = max(0.0, (ref_ns - int(msg_ns)) * 1e-9)

    res = self.update(
      valid=valid,
      maneuver_type=str(getattr(nav, "maneuverType", "") or ""),
      maneuver_modifier=str(getattr(nav, "maneuverModifier", "") or ""),
      maneuver_distance_m=float(getattr(nav, "maneuverDistance", 0.0) or 0.0),
      v_ego=v_ego,
      v_cruise=v_cruise,
      dt=dt,
      age_s=age_s,
    )
    return res.v_cap_ms
