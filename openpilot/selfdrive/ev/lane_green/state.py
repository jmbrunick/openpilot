"""Shared params and gentle-launch profile for EVLaneGreenResume."""
from __future__ import annotations

import json
import time

PARAM_ENABLED = "EVLaneGreenResume"
PARAM_BLINKER = "EVStoplightBlinker"
PARAM_LAUNCH = "EVLaneGreenLaunch"

BLINKER_STALE_S = 5.0
BLINKER_REFRESH_S = 2.0

GENTLE_LAUNCH_DURATION_S = 3.0
GENTLE_LAUNCH_START_A = 0.65  # m/s^2 at t=0, ramps smoothly to controller's normal max accel
GENTLE_LAUNCH_MAX_V_MS = 6.0  # ~13.4 mph: once underway, normal controller accel applies


def blinker_intent(left: bool, right: bool) -> str:
  l = bool(left)
  r = bool(right)
  if l and r:
    return "hazard"
  if l:
    return "left"
  if r:
    return "right"
  return "off"


def enabled(params) -> bool:
  try:
    return bool(params.get_bool(PARAM_ENABLED))
  except Exception:
    return True


def _read_json(params, key: str) -> dict:
  try:
    raw = params.get(key)
    if not raw:
      return {}
    if isinstance(raw, (bytes, bytearray)):
      raw = raw.decode("utf-8", errors="ignore")
    if isinstance(raw, str):
      return json.loads(raw)
  except Exception:
    pass
  return {}


def _write_json(params, key: str, payload: dict) -> None:
  try:
    data = json.dumps(payload, separators=(",", ":"))
    if hasattr(params, "put_nonblocking"):
      params.put_nonblocking(key, data)
    else:
      params.put(key, data)
  except Exception:
    pass


def write_blinker(params, intent: str, now: float | None = None) -> None:
  t = time.monotonic() if now is None else float(now)
  _write_json(params, PARAM_BLINKER, {"intent": str(intent), "t": round(t, 2)})


def read_blinker(params, now: float | None = None) -> str:
  t = time.monotonic() if now is None else float(now)
  d = _read_json(params, PARAM_BLINKER)
  if not d:
    return "off"
  try:
    age = t - float(d.get("t", -1e9))
  except (TypeError, ValueError):
    return "off"
  if age < -1.0 or age > BLINKER_STALE_S:
    return "off"
  intent = str(d.get("intent", "off"))
  return intent if intent in ("off", "left", "right", "hazard") else "off"


def write_launch(params, now: float | None = None) -> None:
  t = time.monotonic() if now is None else float(now)
  _write_json(params, PARAM_LAUNCH, {"t": round(t, 3)})


def gentle_launch_accel_cap(params, v_ego: float, base_max_accel: float,
                            now: float | None = None) -> float | None:
  """Return a gentle +accel ceiling (m/s^2) during the first 3 s after a lane-green launch, else None."""
  if float(v_ego) >= GENTLE_LAUNCH_MAX_V_MS:
    return None
  t = time.monotonic() if now is None else float(now)
  d = _read_json(params, PARAM_LAUNCH)
  if not d:
    return None
  try:
    elapsed = t - float(d.get("t", -1e9))
  except (TypeError, ValueError):
    return None
  if elapsed < -0.05 or elapsed >= GENTLE_LAUNCH_DURATION_S:
    return None
  frac = max(0.0, elapsed) / GENTLE_LAUNCH_DURATION_S
  cap = GENTLE_LAUNCH_START_A + frac * max(0.0, float(base_max_accel) - GENTLE_LAUNCH_START_A)
  return min(float(base_max_accel), cap)
