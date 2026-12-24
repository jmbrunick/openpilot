"""Speed-limit display units for the EV / NAP speed-limit features.

One switch: openpilot's built-in "Use Metric System" (IsMetric).
  IsMetric = 0 (default): mph. 5 mph steps, 5..85 mph. Everything behaves as before.
  IsMetric = 1:           km/h. 5 km/h steps, 5..150 km/h.

Internally the speed-limit code passes around whole "units" (the number shown
on the LIMIT plate): mph in mph mode, km/h in km/h mode. Convert to m/s with
unit_to_ms() and back with ms_to_unit().

Saved overrides written in km/h keep the legacy "mph" field (nearest mph, so
older builds still read something sane) plus "kph" and "unit": "kph". Rows
without "kph" are plain mph rows.
"""
from __future__ import annotations

import math

MPH_TO_MS = 0.44704
KPH_TO_MS = 1.0 / 3.6
MS_TO_MPH = 1.0 / MPH_TO_MS
MS_TO_KPH = 3.6

PARAM_METRIC = "IsMetric"

STEP = 5
MPH_MIN, MPH_MAX = 5, 85
KPH_MIN, KPH_MAX = 5, 150


def read_metric(params=None) -> bool:
  """IsMetric from params (False on any error, so mph stays the default)."""
  try:
    if params is None:
      from openpilot.common.params import Params
      params = Params()
    return bool(params.get_bool(PARAM_METRIC))
  except Exception:
    return False


def unit_label(metric: bool) -> str:
  return "km/h" if metric else "mph"


def unit_range(metric: bool) -> tuple[int, int]:
  return (KPH_MIN, KPH_MAX) if metric else (MPH_MIN, MPH_MAX)


def unit_to_ms(value: float, metric: bool) -> float:
  return float(value) * (KPH_TO_MS if metric else MPH_TO_MS)


def ms_per_unit(metric: bool) -> float:
  return KPH_TO_MS if metric else MPH_TO_MS


def ms_to_unit(ms: float, metric: bool) -> float:
  return float(ms) * (MS_TO_KPH if metric else MS_TO_MPH)


def round_step(value: float) -> int:
  """Nearest 5 (halves round up, same as int(floor(x / 5 + 0.5)) * 5)."""
  return int(math.floor(float(value) / STEP + 0.5)) * STEP


def round_ms_to_unit(ms: float, metric: bool) -> int:
  """m/s -> nearest 5 display units (not range-checked)."""
  return round_step(ms_to_unit(ms, metric))


def valid_unit(value: int, metric: bool) -> bool:
  lo, hi = unit_range(metric)
  try:
    v = int(value)
  except (TypeError, ValueError):
    return False
  return lo <= v <= hi and v % STEP == 0


def clamp_unit(value: int, metric: bool) -> int:
  lo, hi = unit_range(metric)
  return max(lo, min(hi, int(value)))


def snap_unit(value: float, metric: bool) -> int:
  """Nearest 5, kept inside the valid range."""
  return clamp_unit(round_step(value), metric)


def step_unit(value: int, up: bool, metric: bool) -> int:
  """Popup arrows: 5-unit steps (an off-grid value snaps to the next 5), kept in range."""
  value = int(value)
  if value % STEP == 0:
    nxt = value + (STEP if up else -STEP)
  else:
    nxt = (value // STEP + 1) * STEP if up else (value // STEP) * STEP
  return clamp_unit(nxt, metric)


def kph_to_mph_int(kph: float) -> int:
  return int(round(float(kph) * KPH_TO_MS / MPH_TO_MS))


def mph_to_kph_step(mph: float) -> int:
  """An mph number -> nearest 5 km/h (for showing mph-rounded values in km/h mode)."""
  return round_step(float(mph) * MPH_TO_MS * MS_TO_KPH)


# ---- saved override rows / request payloads ----------------------------------

def record_is_kph(d) -> bool:
  try:
    return isinstance(d, dict) and d.get("kph") is not None and str(d.get("unit", "kph")) == "kph"
  except Exception:
    return False


def record_ms(d) -> float:
  """Exact limit (m/s) of a saved override row or request: kph rows exact, else mph."""
  if record_is_kph(d):
    return float(d["kph"]) * KPH_TO_MS
  return int(d["mph"]) * MPH_TO_MS


def record_unit_value(d, metric: bool) -> int:
  """Row / request value in the current display units (whole number)."""
  if record_is_kph(d):
    kph = int(d["kph"])
    return kph if metric else kph_to_mph_int(kph)
  mph = int(d["mph"])
  return mph_to_kph_step(mph) if metric else mph


def make_request_fields(value: int, metric: bool) -> dict:
  """Fields for a confirm / manual request. mph mode: {mph}. km/h mode: {mph, kph, unit}."""
  if metric:
    return {"mph": kph_to_mph_int(value), "kph": int(value), "unit": "kph"}
  return {"mph": int(value)}


def stamp_record(e: dict, conf: dict) -> dict:
  """Copy the km/h marker from a parsed request onto the stored row (mph rows untouched)."""
  if record_is_kph(conf):
    e["kph"] = int(conf["kph"])
    e["unit"] = "kph"
  return e


# ---- US speed-sign reader -----------------------------------------------------

def sign_reader_allowed(metric: bool) -> bool:
  """The US reader is trained on US mph signs: never run it in km/h mode."""
  return not metric


# ---- settings text -------------------------------------------------------------

def ui_metric() -> bool:
  """IsMetric as the UI sees it right now (ui_state refreshes it), for live labels."""
  try:
    from openpilot.selfdrive.ui.ui_state import ui_state
    return bool(ui_state.is_metric)
  except Exception:
    return read_metric()


def units_text(mph_text: str, kph_text: str):
  """Callable label / description: mph_text in mph mode, kph_text in km/h mode.
  List items resolve callables on every draw, so a Use Metric System toggle
  updates the text without a restart."""
  return lambda: kph_text if ui_metric() else mph_text
