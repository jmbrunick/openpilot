"""NAP curve speed scale: one number that sets how fast the car takes bends (longitudinal only).

Every curve speed in the Pre-AP planner is "the speed whose cornering force on this bend equals a
lateral-acceleration target". Speed goes with the square root of that target, so a speed scale S is
a lateral-acceleration scale of S squared (1.12 -> +25.4 %). One scale, applied where each table is
read, keeps every source consistent:

  * median_table.corner_speed          curve follow's speed envelope (the live bend controller)
  * curve_max_hold.curve_lat_target    reactive cap, old preview, CurveMaxHold HUD cap
  * curve_preview.turn_total_accel     +a allowed while cornering (friction circle)

Not scaled, on purpose: the steering ceiling (median_table.LAT_CAP_MS2 and emergency.STEER_LAT_MS2,
tied to the 3.0 m/s^2 steering limit), the braking limits and jerks, MAX, and the lead / Gap Lock law.
A bend can never be taken faster than that ceiling, whatever the scale.

The scale is read from NAPCurveSpeedScale (FLOAT, default 1.12) once per planner cycle by
refresh(); until a process calls refresh() the scale is 1.0 (the stock tables), so a process that
never reads the param behaves exactly as before. 1.0 = stock. Range 0.8 - 1.25.
"""
from __future__ import annotations

import math

PARAM_KEY = "NAPCurveSpeedScale"
DEFAULT_SCALE = 1.12
STOCK_SCALE = 1.0
MIN_SCALE = 0.8
MAX_SCALE = 1.25
# Highest steady-state lateral accel a scaled table may ask for. Equal to the steering cap in
# median_table (openpilot's 3.0 m/s^2 lateral limit less a margin); a stock row already above it is
# left as it was (never lowered by the scale).
LAT_CEILING_MS2 = 2.8
# Friction-circle total (+a while cornering) may rise to this at most.
TOTAL_CEILING_MS2 = 3.2

_scale = STOCK_SCALE


def clamp_scale(x) -> float:
  """Range-limit a scale. Anything that is not a finite number is 1.0 (the stock tables)."""
  try:
    s = float(x)
  except (TypeError, ValueError):
    return STOCK_SCALE
  if not math.isfinite(s):
    return STOCK_SCALE
  return min(MAX_SCALE, max(MIN_SCALE, s))


def read_scale(params) -> float:
  """NAPCurveSpeedScale, clamped. Unset = the default; unreadable = the stock tables."""
  try:
    return clamp_scale(params.get(PARAM_KEY, return_default=True))
  except Exception:
    return STOCK_SCALE


def refresh(params) -> float:
  """Planner hook: load the param into the module scale (once per cycle)."""
  global _scale
  _scale = read_scale(params)
  return _scale


def set_scale(s: float) -> None:
  """Direct set (tests, replay tools)."""
  global _scale
  _scale = clamp_scale(s)


def get_scale() -> float:
  return _scale


def lat_factor() -> float:
  """Lateral-accel multiplier that matches the speed scale."""
  return _scale * _scale


def scale_lat_target(base_ms2: float) -> float:
  """A lateral-accel target scaled with the speed scale, capped at LAT_CEILING_MS2 (never below base)."""
  b = float(base_ms2)
  return max(b, min(b * lat_factor(), LAT_CEILING_MS2)) if _scale >= 1.0 else b * lat_factor()


def scale_total_accel(base_ms2: float) -> float:
  b = float(base_ms2)
  return max(b, min(b * lat_factor(), TOTAL_CEILING_MS2)) if _scale >= 1.0 else b * lat_factor()
