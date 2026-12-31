"""Endless Voyage (EV) settings migration and fork-switch persistence.

Keeps EV-specific feature settings isolated on EV* keys while keeping shared
car-hardware keys (pedal calibration, pedal bus/enable, radar config, Force
Pre-AP) on standard NAP* keys so switching between EV and upstream NAP or
other NAP-based forks shares hardware setup seamlessly.

Both EV* settings and shared NAP* hardware keys (plus key non-default
openpilot driving preferences) are mirrored to /data/media/0/ev/settings_backup.json
so switching to a non-NAP fork or reinstalling restores everything on boot.

Learned map data (map_speed_overrides.json, tesla_learned_limits.json,
stop_signs_learned.json) is stored under /data/media/0/ev/ with a one-time
non-destructive copy from /data/media/0/nap/ when not yet present.
"""
from __future__ import annotations

import json
import os
import shutil
import tempfile
from typing import Any

BACKUP_VERSION = 1
BACKUP_FILENAME = "settings_backup.json"

EV_ONE_PEDAL_LONG = "EVOnePedalLong"
NAP_ONE_PEDAL_LONG = "NAPOnePedalLong"

# Complete mapping of persistent EV feature/preference keys renamed from NAP* -> EV*.
NAP_TO_EV_KEY_MAP: dict[str, str] = {
  # Speed & Following
  "NAPMapSpeedAccel": "EVMapSpeedAccel",
  "NAPAdaptiveAccel": "EVAdaptiveAccel",
  "NAPFollowDistanceCity": "EVFollowDistanceCity",
  "NAPFollowDistanceHwy": "EVFollowDistanceHwy",
  "NAPFollowDistanceSplitMigrated": "EVFollowDistanceSplitMigrated",
  "NAPOnePedalLong": "EVOnePedalLong",
  "NAPGapLock": "EVGapLock",
  "NAPGapLockAuthority": "EVGapLockAuthority",
  "NAPModelSpeed": "EVModelSpeed",
  "NAPStopGap": "EVStopGap",
  "NAPHypermile": "EVHypermile",
  "NAPHypermileSaved": "EVHypermileSaved",
  "NAPHypermileStepDown": "EVHypermileStepDown",
  "NAPHypermileHillClimb": "EVHypermileHillClimb",
  "NAPCurveFollow": "EVCurveFollow",
  "NAPCurveSpeedScale": "EVCurveSpeedScale",
  "NAPTurnModelEarlySlow": "EVTurnModelEarlySlow",
  "NAPSightCap": "EVSightCap",
  "NAPRadarVisionSplit": "EVRadarVisionSplit",
  # Steering
  "NAPDriverLatHandoff": "EVDriverLatHandoff",
  "NAPLowVisBackoff": "EVLowVisBackoff",
  "NAPConeLineHold": "EVConeLineHold",
  "NAPConeAvoid": "EVConeAvoid",
  "NAPConeAvoidMaxShiftM": "EVConeAvoidMaxShiftM",
  "NAPConeAvoidMinClearM": "EVConeAvoidMinClearM",
  "NAPConeLineLog": "EVConeLineLog",
  "NAPRoundaboutAssist": "EVRoundaboutAssist",
  "NAPRoundaboutTemplate": "EVRoundaboutTemplate",
  "NAPRoundaboutCap20": "EVRoundaboutCap20",
  "NAPLaneCenterTrim": "EVLaneCenterTrim",
  "NAPLaneChangeFadeHold": "EVLaneChangeFadeHold",
  "NAPSharpTurnOfftrack": "EVSharpTurnOfftrack",
  # Alerts & Display
  "NAPObstacleChime": "EVObstacleChime",
  "NAPObstacleLog": "EVObstacleLog",
  "NAPObstacleBrake": "EVObstacleBrake",
  "NAPStoplightChime": "EVStoplightChime",
  "NAPQuietChimes": "EVQuietChimes",
  "NAPQuietChimesLevel": "EVQuietChimesLevel",
  "NAPScreenMuting": "EVScreenMuting",
  "NAPMutedIconAutoBrightness": "EVMutedIconAutoBrightness",
  "NAPMutedSignConfirm": "EVMutedSignConfirm",
  "NAPVisionCheck": "EVVisionCheck",
  "NAPDashEnabled": "EVDashEnabled",
  # Speed Limits & Signs
  "NAPMapSpeedMode": "EVMapSpeedMode",
  "NAPMapSpeedOffsetMph": "EVMapSpeedOffsetMph",
  "NAPMapSpeedLookahead": "EVMapSpeedLookahead",
  "NAPMapSpeedDbPath": "EVMapSpeedDbPath",
  "NAPMapSpeedDbRevision": "EVMapSpeedDbRevision",
  "NAPMapSpeedDbSha256": "EVMapSpeedDbSha256",
  "NAPSpeedSignLog": "EVSpeedSignLog",
  "NAPSignOthers": "EVSignOthers",
  "NAPSignDigitReader": "EVSignDigitReader",
  "NAPTeslaLimitEnable": "EVTeslaLimitEnable",
  "NAPTeslaLimitPrimary": "EVTeslaLimitPrimary",
  "NAPSignAutoConfirm": "EVSignAutoConfirm",
  "NAPSpeedSignAutoConfirm": "EVSpeedSignAutoConfirm",
  "NAPSpeedSignAutoConfirmHigh": "EVSpeedSignAutoConfirmHigh",
  "NAPSpeedSignAutoConfirmLow": "EVSpeedSignAutoConfirmLow",
  "NAPSpeedSignAutoConfirmWindowMph": "EVSpeedSignAutoConfirmWindowMph",
  "NAPSpeedSignConstructionTemp": "EVSpeedSignConstructionTemp",
  "NAPSpeedSignAutoConfirmNight": "EVSpeedSignAutoConfirmNight",
  "NAPSignReadDistM": "EVSignReadDistM",
  "NAPSpeedLimitPreferOsm": "EVSpeedLimitPreferOsm",
  "NAPSpeedLimitOsmFallback": "EVSpeedLimitOsmFallback",
  # Car (Wipers & Lights)
  "NAPWiperSpeed": "EVWiperSpeed",
  "NAPWiperSensitivity": "EVWiperSensitivity",
  "NAPHighLowBeam": "EVHighLowBeam",
}

# Shared car-hardware keys that stay on standard NAP* names in /data/params so
# EV and upstream NAP / NAP-based forks share hardware calibration & config.
# Also backed up in /data/media/0/ev/settings_backup.json so non-NAP forks
# wiping /data/params cannot lose pedal calibration or radar setup.
SHARED_HARDWARE_NAP_KEYS: tuple[str, ...] = (
  "NAPPedalEnabled",
  "NAPPedalCanBus",
  "NAPPedalProfile",
  "NAPPedalCalibDone",
  "NAPPedalCalibFactor",
  "NAPPedalCalibMax",
  "NAPPedalCalibMin",
  "NAPPedalCalibZero",
  "NAPRadarEnabled",
  "NAPRadarBehindNosecone",
  "NAPRadarDonorVin",
  "NAPRadarEpasType",
  "NAPRadarHud",
  "NAPRadarIgnoreHwFail",
  "NAPRadarIgnoreSensorDirty",
  "NAPRadarOffset",
  "NAPRadarPosition",
  "NAPForcePreAP",
  "NAPiBoosterEnabled",
  "NAPBrakeFactor",
)

# Key non-default openpilot driving preferences also preserved across forks.
BACKED_UP_OPENPILOT_KEYS: tuple[str, ...] = (
  "LongitudinalPersonality",
  "DisengageOnAccelerator",
  "IsMetric",
  "NavigationEnabled",
)

# Settings introduced on EV* keys directly (no NAP* predecessor).
EV_ONLY_KEYS: tuple[str, ...] = (
  "EVCoopBraking",
  "EVLaneGreenResume",
  "EVLatHandoffMode",
  "EVMaxSpeedUpdatesMap",
  # Tesla MCU2 Nav Sync toggles + one-time setup prompt flag. Credentials/tokens
  # live in /data/media/0/ev/tesla_nav_config.json, which also survives fork switches.
  "EVTeslaNavEnabled",
  "EVNavTurnSlowEnabled",
  "EVTeslaNavSetupPrompted",
  "EVDriverProfilesEnabled",
)

ALL_BACKED_UP_KEYS: tuple[str, ...] = (
  tuple(NAP_TO_EV_KEY_MAP.values())
  + SHARED_HARDWARE_NAP_KEYS
  + BACKED_UP_OPENPILOT_KEYS
  # EV-only settings that never had a NAP* name.
  + EV_ONLY_KEYS
)

# Learned map files copied once from /data/media/0/nap/ -> /data/media/0/ev/.
LEARNED_MAP_FILES: tuple[str, ...] = (
  "map_speed_overrides.json",
  "tesla_learned_limits.json",
  "stop_signs_learned.json",
)

# Keys whose legacy NAP* name remains declared as an internal car-interface
# mirror (so opendbc reads it unchanged) and must not be unlinked on migration.
_KEEP_LEGACY_MIRROR_KEYS = frozenset({NAP_ONE_PEDAL_LONG})

# Explicit type table for raw-file decoding during pre-clear_all migration
# (avoids needing C++ ParamKeyType when params is a mock or stub in tests).
_BOOL_KEYS = frozenset({
  "EVAdaptiveAccel", "EVFollowDistanceSplitMigrated", "EVOnePedalLong",
  "EVGapLock", "EVGapLockAuthority", "EVModelSpeed", "EVStopGap",
  "EVHypermile", "EVHypermileStepDown", "EVHypermileHillClimb",
  "EVTurnModelEarlySlow", "EVRadarVisionSplit", "EVRadarAutoAlign",
  "EVDriverLatHandoff", "EVLowVisBackoff", "EVConeLineHold", "EVConeLineLog",
  "EVRoundaboutAssist", "EVRoundaboutTemplate", "EVRoundaboutCap20",
  "EVLaneCenterTrim", "EVLaneChangeFadeHold", "EVSharpTurnOfftrack",
  "EVObstacleChime", "EVObstacleLog", "EVObstacleBrake",
  "EVStoplightChime", "EVLaneGreenResume", "EVQuietChimes", "EVScreenMuting",
  "EVMutedIconAutoBrightness", "EVMutedSignConfirm",
  "EVVisionCheck", "EVDashEnabled",
  "EVSpeedSignLog", "EVSignOthers", "EVSignDigitReader",
  "EVTeslaLimitEnable", "EVTeslaLimitPrimary", "EVSignAutoConfirm",
  "EVSpeedSignAutoConfirm", "EVSpeedSignConstructionTemp",
  "EVSpeedSignAutoConfirmNight", "EVSpeedLimitPreferOsm",
  "EVSpeedLimitOsmFallback", "EVMaxSpeedUpdatesMap",
  # Shared hardware bools
  "NAPPedalEnabled", "NAPPedalCalibDone",
  "NAPRadarEnabled", "NAPRadarBehindNosecone", "NAPRadarHud",
  "NAPRadarIgnoreHwFail", "NAPRadarIgnoreSensorDirty",
  "NAPForcePreAP", "NAPiBoosterEnabled",
  # Stock openpilot bools
  "DisengageOnAccelerator", "IsMetric", "NavigationEnabled",
  # Tesla MCU2 Nav Sync
  "EVTeslaNavEnabled", "EVNavTurnSlowEnabled", "EVTeslaNavSetupPrompted",
  "EVDriverProfilesEnabled",
})

_INT_KEYS = frozenset({
  "EVMapSpeedAccel", "EVFollowDistanceCity", "EVFollowDistanceHwy",
  "EVCurveFollow", "EVSightCap", "EVConeAvoid",
  "EVMapSpeedMode", "EVMapSpeedOffsetMph", "EVMapSpeedLookahead",
  "EVSpeedSignAutoConfirmWindowMph",
  "EVWiperSpeed", "EVWiperSensitivity", "EVHighLowBeam", "EVQuietChimesLevel",
  "EVLatHandoffMode",
  # Shared hardware ints
  "NAPPedalCanBus", "NAPPedalProfile", "NAPRadarEpasType", "NAPRadarPosition",
  # Stock openpilot ints
  "LongitudinalPersonality",
})

_FLOAT_KEYS = frozenset({
  "EVCurveSpeedScale", "EVConeAvoidMaxShiftM", "EVConeAvoidMinClearM",
  "EVSpeedSignAutoConfirmHigh", "EVSpeedSignAutoConfirmLow", "EVSignReadDistM",
  # Shared hardware floats
  "NAPPedalCalibFactor", "NAPPedalCalibMax", "NAPPedalCalibMin",
  "NAPPedalCalibZero", "NAPRadarOffset", "NAPBrakeFactor",
})


def ev_data_dir() -> str:
  """Return EV persistent user-data directory (/data/media/0/ev on device)."""
  env = os.environ.get("EV_DATA_DIR")
  if env:
    return env
  if os.path.isdir("/data/media/0"):
    return "/data/media/0/ev"
  return os.path.join(os.path.expanduser("~"), ".comma", "media", "0", "ev")


def nap_data_dir() -> str:
  """Return legacy NAP persistent user-data directory (/data/media/0/nap on device)."""
  env = os.environ.get("NAP_DATA_DIR")
  if env:
    return env
  if os.path.isdir("/data/media/0"):
    return "/data/media/0/nap"
  return os.path.join(os.path.expanduser("~"), ".comma", "media", "0", "nap")


def backup_path() -> str:
  """Return path to EV settings backup JSON file."""
  env = os.environ.get("EV_SETTINGS_BACKUP_PATH")
  if env:
    return env
  return os.path.join(ev_data_dir(), BACKUP_FILENAME)


def _decode_raw_param(key: str, raw: bytes) -> Any:
  text = raw.decode("utf-8", errors="replace").strip()
  if key in _BOOL_KEYS:
    return text.lower() not in ("", "0", "false")
  if key in _INT_KEYS:
    return int(float(text))
  if key in _FLOAT_KEYS:
    return float(text)
  return raw.decode("utf-8", errors="replace")


def _write_param(params, key: str, value: Any, block: bool = False) -> None:
  if key in _BOOL_KEYS:
    val = bool(value) if not isinstance(value, str) else value.strip().lower() not in ("", "0", "false")
    try:
      params.put_bool(key, val, block=block)
    except TypeError:
      params.put_bool(key, val)
    return
  if key in _INT_KEYS:
    val = int(value)
  elif key in _FLOAT_KEYS:
    val = float(value)
  else:
    val = str(value)
  try:
    params.put(key, val, block=block)
  except TypeError:
    params.put(key, val)


def _read_param(params, key: str) -> Any:
  try:
    val = params.get(key)
  except Exception:
    return None
  if val is None:
    return None
  if isinstance(val, bytes):
    return _decode_raw_param(key, val)
  if key in _BOOL_KEYS:
    if isinstance(val, bool):
      return val
    return str(val).strip().lower() not in ("", "0", "false")
  if key in _INT_KEYS:
    return int(val)
  if key in _FLOAT_KEYS:
    return float(val)
  return str(val)


def sync_ev_one_pedal_mirror(params) -> None:
  """Mirror EVOnePedalLong -> NAPOnePedalLong so opendbc reads the EV setting."""
  if params is None:
    return
  try:
    val = _read_param(params, EV_ONE_PEDAL_LONG)
    if val is None:
      val = True
    _write_param(params, NAP_ONE_PEDAL_LONG, bool(val))
  except Exception:
    pass


def migrate_nap_to_ev_params(params) -> int:
  """One-time boot migration from renamed NAP* files to EV* keys.

  Must run in manager_init() BEFORE params.clear_all(CLEAR_ON_MANAGER_START),
  which unlinks undeclared keys. Never overwrites an EV* key that is already
  present in /data/params.

  Returns the number of keys migrated.
  """
  if params is None:
    return 0
  try:
    param_dir = params.get_param_path()
  except Exception:
    return 0
  if not param_dir or not os.path.isdir(param_dir):
    return 0

  migrated = 0
  for old_key, new_key in NAP_TO_EV_KEY_MAP.items():
    legacy_path = os.path.join(param_dir, old_key)
    if not os.path.isfile(legacy_path):
      continue
    try:
      already_set = params.get(new_key) is not None
    except Exception:
      already_set = False
    if not already_set:
      try:
        with open(legacy_path, "rb") as f:
          raw = f.read()
        val = _decode_raw_param(new_key, raw)
        _write_param(params, new_key, val, block=True)
        migrated += 1
      except Exception:
        pass
    if old_key not in _KEEP_LEGACY_MIRROR_KEYS:
      try:
        os.unlink(legacy_path)
      except OSError:
        pass

  return migrated


def _read_backup_file(path: str) -> dict[str, Any] | None:
  try:
    with open(path, encoding="utf-8") as f:
      data = json.load(f)
  except (OSError, ValueError):
    return None
  if not isinstance(data, dict) or not isinstance(data.get("params"), dict):
    return None
  return data


def _atomic_write_json(path: str, payload: dict[str, Any]) -> bool:
  parent = os.path.dirname(path)
  try:
    os.makedirs(parent, exist_ok=True)
  except OSError:
    return False
  tmp_path = None
  try:
    fd, tmp_path = tempfile.mkstemp(prefix=".ev_backup_", suffix=".tmp", dir=parent)
    with os.fdopen(fd, "w", encoding="utf-8") as f:
      json.dump(payload, f, indent=2, sort_keys=True)
      f.write("\n")
      f.flush()
      os.fsync(f.fileno())
    os.replace(tmp_path, path)
    return True
  except OSError:
    if tmp_path:
      try:
        os.unlink(tmp_path)
      except OSError:
        pass
    return False


def restore_ev_settings_backup(params, path: str | None = None) -> int:
  """Restore missing EV* and shared NAP* keys from /data/media/0/ev/settings_backup.json.

  Runs in manager_init() AFTER migrate_nap_to_ev_params() and clear_all(), and
  BEFORE default-filling. Never overwrites keys that are already present in
  /data/params.

  Returns the number of keys restored.
  """
  if params is None:
    return 0
  target = path or backup_path()
  data = _read_backup_file(target)
  if data is None:
    sync_ev_one_pedal_mirror(params)
    return 0

  saved = data["params"]
  allowed = set(ALL_BACKED_UP_KEYS)
  restored = 0
  for key, value in saved.items():
    if key not in allowed or value is None:
      continue
    try:
      if params.get(key) is not None:
        continue
    except Exception:
      continue
    try:
      _write_param(params, key, value, block=True)
      restored += 1
    except Exception:
      pass

  sync_ev_one_pedal_mirror(params)
  return restored


def save_ev_settings_backup(params, path: str | None = None, *, force: bool = False) -> bool:
  """Mirror current EV* + shared NAP* + key openpilot settings to JSON.

  Only writes to disk if the snapshot differs from what is already on disk
  (unless force=True), keeping flash wear minimal. Uses an atomic rename.

  Returns True if the file was written, False if unchanged or on error.
  """
  if params is None:
    return False
  target = path or backup_path()
  snapshot: dict[str, Any] = {}
  for key in ALL_BACKED_UP_KEYS:
    val = _read_param(params, key)
    if val is not None:
      snapshot[key] = val

  if not force:
    existing = _read_backup_file(target)
    if existing is not None and existing.get("params") == snapshot:
      return False

  payload = {
    "version": BACKUP_VERSION,
    "params": snapshot,
  }
  written = _atomic_write_json(target, payload)
  if (path is None and not os.environ.get("EV_SETTINGS_BACKUP_PATH")) or os.environ.get("EV_MAP_SNAPSHOT_DIR"):
    try:
      from openpilot.selfdrive.ev.map_backup.worker import start_map_backup
      start_map_backup(ev_dir=os.path.dirname(target) or None)
    except Exception:
      pass
  return written


class _BlockingWrites:
  """Params proxy that makes every write wait until it is on disk.

  Params.put / put_bool are asynchronous by default, so a read straight after a
  write can still return the previous value.
  """

  def __init__(self, params):
    self._params = params

  def __getattr__(self, name):
    return getattr(self._params, name)

  def put(self, key, value, block: bool = True):
    return self._params.put(key, value, block=True)

  def put_bool(self, key, value, block: bool = True):
    return self._params.put_bool(key, value, block=True)


def reset_ev_settings_backup(params, path: str | None = None) -> bool:
  """Sync backup after an intentional reset-to-defaults so old values cannot return.

  Params.put / put_bool are asynchronous by default, so the reset writes issued
  just before this call may not be on disk yet, and a snapshot taken now could
  still hold the pre-reset values. apply_nap_factory_defaults therefore passes
  its writes through _BlockingWrites; the mirror sync below is blocking too.
  """
  if params is None:
    return False
  sync_ev_one_pedal_mirror(_BlockingWrites(params))
  return save_ev_settings_backup(params, path=path, force=True)


def migrate_nap_map_data(ev_dir: str | None = None, nap_dir: str | None = None) -> list[str]:
  """One-time copy of learned map files from /data/media/0/nap/ to /data/media/0/ev/.

  Only copies a file when the EV destination does not exist yet, and leaves
  the original /data/media/0/nap/ files untouched.

  Returns list of filenames copied.
  """
  src_dir = nap_dir or nap_data_dir()
  dst_dir = ev_dir or ev_data_dir()
  if os.path.abspath(src_dir) == os.path.abspath(dst_dir):
    return []

  copied: list[str] = []
  for filename in LEARNED_MAP_FILES:
    src = os.path.join(src_dir, filename)
    dst = os.path.join(dst_dir, filename)
    if not os.path.isfile(src) or os.path.exists(dst):
      continue
    try:
      os.makedirs(dst_dir, exist_ok=True)
      tmp = dst + ".tmp"
      shutil.copy2(src, tmp)
      os.replace(tmp, dst)
      copied.append(filename)
    except OSError:
      try:
        if os.path.exists(dst + ".tmp"):
          os.unlink(dst + ".tmp")
      except OSError:
        pass
  return copied
