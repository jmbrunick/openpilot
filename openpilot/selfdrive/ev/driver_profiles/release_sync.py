"""Live ev-release manifest for per-driver Release Mode.

Release Mode lets one driver profile run the calmer ev-release feature set while
the comma itself keeps running ev-alpha. To avoid a stale snapshot, the comma
periodically (at most once per 24 h, only while parked, in a low-priority
background thread) fetches two small read-only files from the live ev-release
branch on GitHub:

  * openpilot/common/nap_params_keys.h          -> which EV params exist on release + defaults
  * openpilot/selfdrive/ui/layouts/settings/nap.py -> which Settings -> EV controls release shows

and caches a parsed manifest at <profiles dir>/release_manifest.json (0600).
Until the first successful sync, a built-in fallback manifest (captured from
origin/ev-release at development time) is used, so Release Mode works offline.
"""
from __future__ import annotations

import json
import os
import re
import subprocess
import threading
import time
import urllib.request
from pathlib import Path
from collections.abc import Callable
from typing import Any

from openpilot.selfdrive.ev.driver_profiles.params_allowlist import (
  TRACKED_PROFILE_PARAMS,
  apply_tracked_settings,
  filter_allowed_settings,
  read_param_value,
  settings_diff,
  snapshot_tracked_settings,
)
from openpilot.selfdrive.ev.driver_profiles.store import (
  DriverProfileStore,
  atomic_write_json,
  profiles_dir,
)

RELEASE_BRANCH = "ev-release"
DEFAULT_REPO = "jmbrunick/openpilot"
RELEASE_KEYS_H_PATH = "openpilot/common/nap_params_keys.h"
RELEASE_NAP_PY_PATH = "openpilot/selfdrive/ui/layouts/settings/nap.py"
SYNC_INTERVAL_S = 24 * 3600.0
SYNC_RETRY_S = 3600.0          # after a failed attempt, wait before trying again
SYNC_TIMEOUT_S = 8.0
SYNC_PARKED_SPEED_MS = 0.2
MANIFEST_VERSION = 1

PARAM_ACTIVE_RELEASE_MODE = "EVActiveDriverReleaseMode"
PARAM_HIDDEN_TOGGLES = "EVDriverProfileHiddenToggles"
PARAM_PROFILES_ENABLED = "EVDriverProfilesEnabled"

# Core openpilot preferences live in params_keys.h (not nap_params_keys.h) and
# exist on every branch.
CORE_KEYS: frozenset[str] = frozenset({"LongitudinalPersonality", "DisengageOnAccelerator", "IsMetric"})

# Settings -> EV controls that live directly in nap.py, detected by the UI label
# text. If ev-release removes one of these controls from nap.py (while the
# feature still exists in alpha), the key becomes alpha-only.
NAP_PY_CONTROL_LABELS: dict[str, tuple[str, ...]] = {
  "EVWiperSpeed": ("Wiper Control",),
  "EVWiperSensitivity": ("Wiper Sensitivity",),
  "EVHighLowBeam": ("High / Low Beam",),
  "EVNavTurnSlowEnabled": ("EVNavTurnSlowEnabled", "Slow for Route Turns"),
}

# Built-in fallback captured from origin/ev-release @ 0bb20c78e (Dec 22, 2026).
FALLBACK_MANIFEST: dict[str, Any] = {
  "version": MANIFEST_VERSION,
  "source": "built-in fallback",
  "release_commit": "0bb20c78e",
  "synced_at": None,
  "release_keys": [
    "DisengageOnAccelerator", "EVAdaptiveAccel", "EVCurveFollow", "EVCurveSpeedScale",
    "EVDriverLatHandoff", "EVFollowDistanceCity", "EVFollowDistanceHwy", "EVGapLock",
    "EVGapLockAuthority", "EVHighLowBeam", "EVHypermile", "EVHypermileHillClimb",
    "EVHypermileStepDown", "EVLaneCenterTrim", "EVMapSpeedAccel", "EVMapSpeedLookahead",
    "EVMapSpeedMode", "EVMapSpeedOffsetMph", "EVModelSpeed", "EVMutedIconAutoBrightness",
    "EVMutedSignConfirm", "EVObstacleChime", "EVQuietChimes", "EVQuietChimesLevel",
    "EVScreenMuting", "EVSightCap", "EVSignAutoConfirm", "EVSpeedSignAutoConfirm",
    "EVStopGap", "EVStoplightChime", "EVTurnModelEarlySlow", "EVWiperSensitivity",
    "EVWiperSpeed", "IsMetric", "LongitudinalPersonality",
  ],
  "alpha_only_keys": [
    "EVCoopBraking", "EVLatHandoffMode", "EVNavTurnSlowEnabled", "EVUphillRollbackHold",
  ],
  "release_defaults": {
    "DisengageOnAccelerator": False, "EVAdaptiveAccel": True, "EVCurveFollow": 2,
    "EVCurveSpeedScale": 1.12, "EVDriverLatHandoff": True, "EVFollowDistanceCity": 4,
    "EVFollowDistanceHwy": 4, "EVGapLock": True, "EVGapLockAuthority": True,
    "EVHighLowBeam": 0, "EVHypermile": False, "EVHypermileHillClimb": True,
    "EVHypermileStepDown": False, "EVLaneCenterTrim": True, "EVMapSpeedAccel": 5,
    "EVMapSpeedLookahead": 2, "EVMapSpeedMode": 3, "EVMapSpeedOffsetMph": 0,
    "EVModelSpeed": True, "EVMutedIconAutoBrightness": True, "EVMutedSignConfirm": True,
    "EVObstacleChime": True, "EVQuietChimes": True, "EVQuietChimesLevel": 1,
    "EVScreenMuting": True, "EVSightCap": 1, "EVSignAutoConfirm": False,
    "EVSpeedSignAutoConfirm": True, "EVStopGap": True, "EVStoplightChime": True,
    "EVTurnModelEarlySlow": True, "EVWiperSensitivity": 2, "EVWiperSpeed": 0,
    "IsMetric": False, "LongitudinalPersonality": 1,
  },
}


def manifest_path(base_dir: Path | None = None) -> Path:
  return (Path(base_dir) if base_dir is not None else profiles_dir()) / "release_manifest.json"


def off_value(key: str) -> Any:
  """Safe OFF / disabled value for an alpha-only key."""
  return False if TRACKED_PROFILE_PARAMS.get(key) == "bool" else 0


def _coerce_default(key: str, raw: str | None) -> Any:
  kind = TRACKED_PROFILE_PARAMS.get(key)
  if raw is None:
    return False if kind == "bool" else 0
  raw = raw.strip().strip('"')
  try:
    if kind == "bool":
      return raw.lower() in ("1", "true")
    if kind == "int":
      return int(round(float(raw)))
    if kind == "float":
      return round(float(raw), 4)
  except ValueError:
    pass
  if "STANDARD" in raw:
    return 1
  return False if kind == "bool" else 0


_KEY_RE = re.compile(r'\{\s*"([A-Za-z0-9_]+)"\s*,\s*\{([^{}]*)\}\s*\}')


def parse_release_param_defaults(keys_h: str) -> dict[str, Any]:
  """Parse {"Key", {FLAGS, TYPE, "default"}} entries from nap_params_keys.h."""
  out: dict[str, Any] = {}
  for m in _KEY_RE.finditer(keys_h or ""):
    key, body = m.group(1), m.group(2)
    if key not in TRACKED_PROFILE_PARAMS:
      continue
    parts = [p.strip() for p in body.split(",")]
    default = parts[2] if len(parts) >= 3 else None
    out[key] = _coerce_default(key, default)
  return out


def _control_shown(nap_py: str, key: str) -> bool:
  labels = NAP_PY_CONTROL_LABELS.get(key)
  if not labels:
    return True
  return any(lbl in (nap_py or "") for lbl in labels)


def build_manifest(
  keys_h: str,
  nap_py: str,
  synced_at: float | None = None,
  release_commit: str | None = None,
) -> dict[str, Any]:
  """Compute release_keys / alpha_only_keys / release_defaults from release sources."""
  declared = parse_release_param_defaults(keys_h)
  if not declared:
    raise ValueError("release nap_params_keys.h parsed no known keys")
  release_keys: list[str] = []
  alpha_only: list[str] = []
  for key in sorted(TRACKED_PROFILE_PARAMS):
    on_release = (key in declared or key in CORE_KEYS) and _control_shown(nap_py, key)
    (release_keys if on_release else alpha_only).append(key)
  defaults = dict(FALLBACK_MANIFEST["release_defaults"])
  defaults.update(declared)
  defaults = {k: v for k, v in defaults.items() if k in release_keys}
  return {
    "version": MANIFEST_VERSION,
    "source": "live ev-release",
    "release_commit": release_commit,
    "synced_at": round(float(synced_at), 3) if synced_at is not None else None,
    "release_keys": release_keys,
    "alpha_only_keys": sorted(alpha_only),
    "release_defaults": defaults,
  }


def _valid_manifest(data: Any) -> bool:
  return (
    isinstance(data, dict)
    and isinstance(data.get("release_keys"), list)
    and isinstance(data.get("alpha_only_keys"), list)
    and isinstance(data.get("release_defaults"), dict)
  )


def load_manifest(base_dir: Path | None = None) -> dict[str, Any]:
  """Cached live manifest if present and valid, else the built-in fallback."""
  p = manifest_path(base_dir)
  try:
    data = json.loads(p.read_text(encoding="utf-8"))
    if _valid_manifest(data):
      # Re-evaluate against the current allowlist so newly tracked keys are classified.
      known = set(TRACKED_PROFILE_PARAMS)
      rel = set(data["release_keys"]) & known
      data = dict(data)
      data["release_keys"] = sorted(rel)
      data["alpha_only_keys"] = sorted(k for k in data["alpha_only_keys"] if k in known and k not in rel)
      return data
  except Exception:
    pass
  return json.loads(json.dumps(FALLBACK_MANIFEST))


def alpha_only_keys(manifest: dict[str, Any]) -> list[str]:
  return sorted(str(k) for k in manifest.get("alpha_only_keys") or [])


def release_settings_for(settings: dict[str, Any], manifest: dict[str, Any]) -> dict[str, Any]:
  """Driver's saved settings with every alpha-only key forced to its safe OFF value."""
  eff = filter_allowed_settings(settings)
  for key in alpha_only_keys(manifest):
    if key in TRACKED_PROFILE_PARAMS:
      eff[key] = off_value(key)
  return eff


# ------------------------------------------------------------------ network
def resolve_repo(repo_root: Path | None = None) -> str:
  """owner/repo from git remote origin if it parses cleanly, else jmbrunick/openpilot."""
  try:
    root = repo_root or Path(__file__).resolve().parents[4]
    url = subprocess.run(
      ["git", "-C", str(root), "remote", "get-url", "origin"],
      capture_output=True, text=True, timeout=3.0, check=False,
    ).stdout.strip()
    m = re.search(r"github\.com[:/]+([A-Za-z0-9_.-]+)/([A-Za-z0-9_.-]+?)(?:\.git)?/?$", url)
    if m:
      return f"{m.group(1)}/{m.group(2)}"
  except Exception:
    pass
  return DEFAULT_REPO


def _http_get(url: str, timeout: float) -> str:
  req = urllib.request.Request(url, headers={"User-Agent": "ev-driver-profiles"})
  with urllib.request.urlopen(req, timeout=timeout) as resp:
    return resp.read(2_000_000).decode("utf-8", errors="replace")


def fetch_release_manifest(
  repo: str | None = None,
  timeout: float = SYNC_TIMEOUT_S,
  getter: Callable[[str, float], str] | None = None,
  now: float | None = None,
) -> dict[str, Any]:
  repo = repo or resolve_repo()
  get = getter or _http_get
  base = f"https://raw.githubusercontent.com/{repo}/{RELEASE_BRANCH}/"
  keys_h = get(base + RELEASE_KEYS_H_PATH, timeout)
  nap_py = get(base + RELEASE_NAP_PY_PATH, timeout)
  commit = None
  try:
    meta = json.loads(get(f"https://api.github.com/repos/{repo}/commits/{RELEASE_BRANCH}", timeout))
    sha = meta.get("sha") if isinstance(meta, dict) else None
    commit = str(sha)[:9] if sha else None
  except Exception:
    commit = None
  return build_manifest(keys_h, nap_py, synced_at=now if now is not None else time.time(), release_commit=commit)  # noqa: TID251


class ReleaseSync:
  """Throttled background sync of the live ev-release manifest (never blocks caller)."""

  def __init__(
    self,
    base_dir: Path | None = None,
    fetcher: Callable[[], dict[str, Any]] | None = None,
    wall_clock: Callable[[], float] | None = None,
    interval_s: float = SYNC_INTERVAL_S,
  ) -> None:
    self.base_dir = Path(base_dir) if base_dir is not None else profiles_dir()
    self.fetcher = fetcher or (lambda: fetch_release_manifest())
    self.wall_clock = wall_clock or time.time  # noqa: TID251
    self.interval_s = float(interval_s)
    self._lock = threading.Lock()
    self._thread: threading.Thread | None = None
    self._last_attempt_wall: float | None = None
    self._last_attempt_ok: bool | None = None
    self.manifest_generation = 0
    self._request_path = self.base_dir / "release_sync_request"

  def request_sync(self) -> None:
    try:
      self.base_dir.mkdir(parents=True, exist_ok=True)
      self._request_path.write_text(str(time.time()), encoding="utf-8")  # noqa: TID251
    except OSError:
      pass

  def _consume_request(self) -> bool:
    if self._request_path.exists():
      try:
        self._request_path.unlink()
      except OSError:
        pass
      return True
    return False

  def due(self, manual: bool = False) -> bool:
    if self._thread is not None and self._thread.is_alive():
      return False
    if manual:
      return True
    now = float(self.wall_clock())
    if self._last_attempt_wall is not None:
      wait = self.interval_s if self._last_attempt_ok else SYNC_RETRY_S
      if now - self._last_attempt_wall < wait:
        return False
    cached = load_manifest(self.base_dir)
    synced = cached.get("synced_at")
    if synced is not None and self._last_attempt_wall is None:
      try:
        if 0 <= now - float(synced) < self.interval_s:
          return False
      except (TypeError, ValueError):
        pass
    return True

  def maybe_start(self, v_ego: float, parked_speed_ms: float = SYNC_PARKED_SPEED_MS) -> bool:
    manual = self._consume_request()
    if abs(float(v_ego)) >= parked_speed_ms and not manual:
      return False
    if manual and abs(float(v_ego)) >= parked_speed_ms:
      self.request_sync()  # defer manual sync until parked
      return False
    if not self.due(manual=manual):
      return False
    self._last_attempt_wall = float(self.wall_clock())
    self._thread = threading.Thread(target=self._run_low_priority, name="ev_release_sync", daemon=True)
    self._thread.start()
    return True

  def _run_low_priority(self) -> None:
    try:
      os.nice(19)
    except Exception:
      pass
    self._run()

  def _run(self) -> None:
    ok = False
    try:
      manifest = self.fetcher()
      if _valid_manifest(manifest):
        atomic_write_json(manifest_path(self.base_dir), manifest, mode=0o600)
        ok = True
        with self._lock:
          self.manifest_generation += 1
    except Exception:
      ok = False
    self._last_attempt_ok = ok

  def join(self, timeout: float = 10.0) -> None:
    t = self._thread
    if t is not None:
      t.join(timeout)


def manifest_status(base_dir: Path | None = None) -> dict[str, Any]:
  m = load_manifest(base_dir)
  return {
    "source": m.get("source"),
    "synced_at": m.get("synced_at"),
    "release_commit": m.get("release_commit"),
    "alpha_only_keys": alpha_only_keys(m),
    "fallback": m.get("synced_at") is None,
  }


# ------------------------------------------------------------------ enforcement
def _put_if_changed_bool(params: Any, key: str, value: bool) -> None:
  try:
    if bool(params.get_bool(key)) != bool(value):
      params.put_bool(key, bool(value))
  except Exception:
    pass


def _get_str(params: Any, key: str) -> str:
  try:
    raw = params.get(key)
  except Exception:
    return ""
  if raw is None:
    return ""
  if isinstance(raw, (bytes, bytearray)):
    return bytes(raw).decode("utf-8", errors="ignore")
  return str(raw)


def _put_if_changed_str(params: Any, key: str, value: str) -> None:
  try:
    if _get_str(params, key) != value:
      params.put(key, value)
  except Exception:
    pass


class ReleaseModeManager:
  """Applies per-driver Release Mode and publishes the Settings -> EV visibility params."""

  def __init__(self, store: DriverProfileStore) -> None:
    self.store = store
    self.base_dir = store.base_dir
    self.manifest = load_manifest(self.base_dir)
    self._prev_alpha: set[str] = set(alpha_only_keys(self.manifest))
    self._manifest_mtime = self._mtime()
    self._profiles_mtime = self._pmtime()
    self._active_release = False
    self._flags: dict[str, bool] = {pid: bool(p.release_mode) for pid, p in store.profiles.items()}
    self._last_enforce_check = -1e9

  def _mtime(self) -> float | None:
    try:
      return manifest_path(self.base_dir).stat().st_mtime
    except OSError:
      return None

  def _pmtime(self) -> tuple[Any, ...] | None:
    """Content signature of profiles.json (filesystem mtime can be too coarse for quick writes)."""
    try:
      import hashlib
      return (hashlib.sha1(self.store.file_path.read_bytes()).hexdigest(),)
    except OSError:
      return None

  def note_store_saved(self) -> None:
    self._profiles_mtime = self._pmtime()

  def reload_external_changes(self) -> bool:
    """Reload profiles.json if nap_dash (or anything else) changed it."""
    mt = self._pmtime()
    if mt != self._profiles_mtime:
      self._profiles_mtime = mt
      self.store.load()
      return True
    return False

  def refresh_manifest(self) -> bool:
    mt = self._mtime()
    if mt != self._manifest_mtime:
      self._manifest_mtime = mt
      self.manifest = load_manifest(self.base_dir)
      return True
    return False

  def _restore_graduated(self, params: Any, prof: Any) -> None:
    """Keys that graduated to ev-release: give the driver back their saved value (or release default)."""
    now_alpha = set(alpha_only_keys(self.manifest))
    graduated = self._prev_alpha - now_alpha
    self._prev_alpha = now_alpha
    if not graduated or prof is None or not prof.release_mode:
      return
    defaults = self.manifest.get("release_defaults") or {}
    restore = {}
    for k in graduated:
      if k in prof.settings:
        restore[k] = prof.settings[k]
      elif k in defaults:
        restore[k] = defaults[k]
    if restore:
      apply_tracked_settings(params, restore)

  def _is_release_driver(self, profile_id: str | None) -> bool:
    if not profile_id:
      return False
    prof = self.store.profiles.get(profile_id)
    return bool(prof is not None and prof.release_mode)

  def publish_visibility(self, params: Any, enabled: bool, active_profile_id: str | None) -> bool:
    active = bool(enabled) and self._is_release_driver(active_profile_id)
    hidden = ",".join(alpha_only_keys(self.manifest)) if active else ""
    _put_if_changed_bool(params, PARAM_ACTIVE_RELEASE_MODE, active)
    _put_if_changed_str(params, PARAM_HIDDEN_TOGGLES, hidden)
    self._active_release = active
    return active

  def clear_visibility(self, params: Any) -> None:
    _put_if_changed_bool(params, PARAM_ACTIVE_RELEASE_MODE, False)
    _put_if_changed_str(params, PARAM_HIDDEN_TOGGLES, "")
    self._active_release = False

  def enforce_off(self, params: Any) -> list[str]:
    """Force alpha-only keys OFF; returns keys changed."""
    changed = []
    for key in alpha_only_keys(self.manifest):
      if key not in TRACKED_PROFILE_PARAMS:
        continue
      cur = read_param_value(params, key)
      target = off_value(key)
      if cur is None or cur != target:
        apply_tracked_settings(params, {key: target})
        changed.append(key)
    return changed

  def apply_profile(self, params: Any, profile_id: str) -> list[str]:
    prof = self.store.profiles.get(profile_id)
    if prof is None:
      return []
    settings = release_settings_for(prof.settings, self.manifest) if prof.release_mode else dict(prof.settings)
    return apply_tracked_settings(params, settings)

  def update(
    self,
    params: Any,
    enabled: bool,
    session_state: str,
    active_profile_id: str | None,
    identified_state: str = "IDENTIFIED",
  ) -> str | None:
    """Run once per daemon tick. Returns an event name when something changed."""
    event = None
    if not enabled:
      self.clear_visibility(params)
      return None
    self.reload_external_changes()
    manifest_changed = self.refresh_manifest()

    identified = session_state == identified_state and active_profile_id in self.store.profiles
    active_id = active_profile_id if identified else None

    # Detect per-driver flag flips (from nap_dash) and driver switches.
    flags_now = {pid: bool(p.release_mode) for pid, p in self.store.profiles.items()}
    flipped = active_id is not None and flags_now.get(active_id) != self._flags.get(active_id)
    self._flags = flags_now

    was_active = self._active_release
    active = self.publish_visibility(params, enabled, active_id)

    if manifest_changed:
      self._restore_graduated(params, self.store.profiles.get(active_id) if active_id else None)
    if active_id is not None and (flipped or (manifest_changed and active)):
      self.apply_profile(params, active_id)
      event = "release_mode_applied" if active else "release_mode_restored"
    elif was_active and not active and active_id is None:
      pass

    if active:
      if self.enforce_off(params):
        event = event or "release_mode_enforced"
    return event

  def filter_learned_changes(self, params: Any, changed: dict[str, Any]) -> dict[str, Any]:
    """While Release Mode is active, alpha-only edits are reverted and never learned."""
    if not self._active_release or not changed:
      return changed
    alpha = set(alpha_only_keys(self.manifest))
    if any(k in alpha for k in changed):
      self.enforce_off(params)
    return {k: v for k, v in changed.items() if k not in alpha}


def sanitize_learned_snapshot(settings: dict[str, Any], manifest: dict[str, Any], release_active: bool) -> dict[str, Any]:
  if not release_active:
    return settings
  alpha = set(alpha_only_keys(manifest))
  return {k: v for k, v in settings.items() if k not in alpha}


__all__ = [
  "FALLBACK_MANIFEST", "ReleaseModeManager", "ReleaseSync", "alpha_only_keys", "build_manifest",
  "fetch_release_manifest", "load_manifest", "manifest_status", "release_settings_for",
  "settings_diff", "snapshot_tracked_settings",
]
