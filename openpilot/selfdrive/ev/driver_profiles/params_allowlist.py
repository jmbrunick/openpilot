"""Safe allowlist & strict denylist of user preference params synced per driver profile.

Only personal driving/comfort preferences are ever read or written by driver
profiles. Hardware calibration, VIN, OAuth/auth credentials, radar/pedal setup,
and system/safety flags are strictly excluded.
"""
from __future__ import annotations

from typing import Any

# Safe user driving & comfort preferences: key -> type ("bool", "int", "float").
TRACKED_PROFILE_PARAMS: dict[str, str] = {
  # Core openpilot driving preferences
  "LongitudinalPersonality": "int",
  "DisengageOnAccelerator": "bool",
  "IsMetric": "bool",
  # Speed & following
  "EVFollowDistanceCity": "int",
  "EVFollowDistanceHwy": "int",
  "EVMapSpeedAccel": "int",
  "EVAdaptiveAccel": "bool",
  "EVGapLock": "bool",
  "EVGapLockAuthority": "bool",
  "EVModelSpeed": "bool",
  "EVStopGap": "bool",
  "EVHypermile": "bool",
  "EVHypermileStepDown": "bool",
  "EVHypermileHillClimb": "bool",
  "EVCurveFollow": "int",
  "EVCurveSpeedScale": "float",
  "EVTurnModelEarlySlow": "bool",
  "EVSightCap": "int",
  "EVCoopBraking": "bool",
  "EVUphillRollbackHold": "bool",
  "EVNavTurnSlowEnabled": "bool",
  # Speed limits & signs
  "EVMapSpeedMode": "int",
  "EVMapSpeedOffsetMph": "int",
  "EVMapSpeedLookahead": "int",
  "EVSignAutoConfirm": "bool",
  "EVSpeedSignAutoConfirm": "bool",
  # Alerts & display comfort
  "EVObstacleChime": "bool",
  "EVStoplightChime": "bool",
  "EVQuietChimes": "bool",
  "EVQuietChimesLevel": "int",
  "EVScreenMuting": "bool",
  "EVMutedIconAutoBrightness": "bool",
  "EVMutedSignConfirm": "bool",
  # Cabin comfort (wipers & lights)
  "EVWiperSpeed": "int",
  "EVWiperSensitivity": "int",
  "EVHighLowBeam": "int",
  # Lane/lateral comfort preferences (never hardware/steering calibration)
  "EVDriverLatHandoff": "bool",
  "EVLatHandoffMode": "int",
  "EVLaneCenterTrim": "bool",
}

# Explicit denylist patterns for defense-in-depth (checked even if allowlist is mutated).
FORBIDDEN_EXACT_KEYS: frozenset[str] = frozenset({
  "EVDriverProfilesEnabled",
  "EVTeslaNavEnabled",
  "EVTeslaNavSetupPrompted",
  "EVHypermileSaved",
  "EVOnePedalLong",
  "NAPForcePreAP",
  "NAPiBoosterEnabled",
  "NAPBrakeFactor",
  "NAPForceOffroad",
  "CalibrationParams",
  "LiveTorqueParameters",
  "LiveParameters",
  "LiveParametersV2",
  "CarParams",
  "CarParamsCache",
  "CarParamsPersistent",
  "CarVin",
  "DongleId",
  "GithubSshKeys",
  "GithubUsername",
  "AccessToken",
  "AthenaPid",
  "ApiCache_Device",
})

FORBIDDEN_SUBSTRINGS: tuple[str, ...] = (
  "pedal",
  "radar",
  "calib",
  "token",
  "secret",
  "password",
  "ssh",
  "vin",
  "dongle",
  "athena",
  "oauth",
  "apikey",
  "carparams",
  "ibooster",
  "brakefactor",
)


def is_allowed_param(key: str) -> bool:
  """Return True iff key is an explicitly safe user-preference param."""
  if not isinstance(key, str) or key not in TRACKED_PROFILE_PARAMS:
    return False
  if key in FORBIDDEN_EXACT_KEYS:
    return False
  low = key.lower()
  for bad in FORBIDDEN_SUBSTRINGS:
    if bad in low:
      return False
  return True


def _coerce_value(key: str, raw: Any) -> Any:
  """Normalize a param value according to TRACKED_PROFILE_PARAMS[key]."""
  if raw is None:
    return None
  kind = TRACKED_PROFILE_PARAMS[key]
  if isinstance(raw, (bytes, bytearray)):
    raw = bytes(raw).decode("utf-8", errors="ignore").strip()
  if kind == "bool":
    if isinstance(raw, bool):
      return raw
    if isinstance(raw, (int, float)):
      return bool(int(raw))
    s = str(raw).strip().lower()
    if s in ("1", "true", "yes", "on"):
      return True
    if s in ("0", "false", "no", "off", ""):
      return False
    return None
  if kind == "int":
    try:
      return int(round(float(raw)))
    except (TypeError, ValueError):
      return None
  if kind == "float":
    try:
      return round(float(raw), 4)
    except (TypeError, ValueError):
      return None
  return None


def read_param_value(params: Any, key: str) -> Any:
  """Read a single allowed param from openpilot Params (or a test stub)."""
  if not is_allowed_param(key):
    return None
  kind = TRACKED_PROFILE_PARAMS[key]
  try:
    if kind == "bool" and hasattr(params, "get_bool"):
      raw = params.get(key)
      if raw is None:
        return None
      return bool(params.get_bool(key))
    raw = params.get(key)
  except Exception:
    return None
  return _coerce_value(key, raw)


def snapshot_tracked_settings(params: Any) -> dict[str, Any]:
  """Capture all currently set allowed user-preference params."""
  snap: dict[str, Any] = {}
  for key in sorted(TRACKED_PROFILE_PARAMS):
    if not is_allowed_param(key):
      continue
    val = read_param_value(params, key)
    if val is not None:
      snap[key] = val
  return snap


def filter_allowed_settings(settings: dict[str, Any]) -> dict[str, Any]:
  """Return a sanitized copy containing only allowed keys with normalized values."""
  clean: dict[str, Any] = {}
  for key, val in settings.items():
    if not is_allowed_param(key):
      continue
    norm = _coerce_value(key, val)
    if norm is not None:
      clean[key] = norm
  return clean


def settings_diff(before: dict[str, Any], after: dict[str, Any]) -> dict[str, Any]:
  """Return keys whose value changed between two snapshots."""
  changed: dict[str, Any] = {}
  all_keys = set(before.keys()) | set(after.keys())
  for key in sorted(all_keys):
    if not is_allowed_param(key):
      continue
    v_old = before.get(key)
    v_new = after.get(key)
    if isinstance(v_old, float) and isinstance(v_new, float):
      if abs(v_old - v_new) > 1e-3:
        changed[key] = v_new
    elif v_old != v_new:
      if v_new is not None:
        changed[key] = v_new
  return changed


def apply_tracked_settings(params: Any, settings: dict[str, Any]) -> list[str]:
  """Apply allowed profile settings to Params, returning the list of keys updated."""
  applied: list[str] = []
  clean = filter_allowed_settings(settings)
  for key, target in clean.items():
    current = read_param_value(params, key)
    if isinstance(current, float) and isinstance(target, float):
      if abs(current - target) <= 1e-3:
        continue
    elif current == target:
      continue
    kind = TRACKED_PROFILE_PARAMS[key]
    try:
      if kind == "bool":
        if hasattr(params, "put_bool"):
          params.put_bool(key, bool(target))
        else:
          params.put(key, "1" if target else "0")
      elif kind == "int":
        params.put(key, int(target))
      elif kind == "float":
        params.put(key, float(target))
      applied.append(key)
    except Exception:
      continue
  return applied
