"""Optional nap_dash API for viewing, renaming, deleting, or resetting auto driver profiles."""
from __future__ import annotations

import json
from pathlib import Path
from typing import Any

from openpilot.selfdrive.ev.driver_profiles.release_sync import ReleaseSync, manifest_status
from openpilot.selfdrive.ev.driver_profiles.store import (
  DriverProfileStore,
  status_path,
)


class DriverProfilesError(ValueError):
  pass


def _read_status(base_dir: Path | None = None) -> dict[str, Any]:
  sp = status_path(base_dir)
  if not sp.exists():
    return {}
  try:
    data = json.loads(sp.read_text(encoding="utf-8"))
    return data if isinstance(data, dict) else {}
  except Exception:
    return {}


def read_driver_profiles(params: Any = None, base_dir: Path | None = None) -> dict[str, Any]:
  store = DriverProfileStore(base_dir=base_dir)
  enabled = True
  if params is not None:
    try:
      enabled = bool(params.get_bool("EVDriverProfilesEnabled"))
    except Exception:
      enabled = True
  return {
    "enabled": enabled,
    "active_profile_id": store.active_profile_id,
    "profiles": store.list_summaries(),
    "status": _read_status(store.base_dir),
    "release_manifest": manifest_status(store.base_dir),
  }


def handle_driver_profiles(payload: dict[str, Any], params: Any = None, base_dir: Path | None = None) -> dict[str, Any]:
  if not isinstance(payload, dict):
    raise DriverProfilesError("invalid payload")
  action = str(payload.get("action") or "").strip().lower()
  store = DriverProfileStore(base_dir=base_dir)

  if action == "rename":
    pid = str(payload.get("id") or "").strip()
    name = str(payload.get("name") or "").strip()
    if not pid or not name:
      raise DriverProfilesError("profile id and name are required")
    if store.rename_profile(pid, name) is None:
      raise DriverProfilesError(f"profile not found or invalid name: {pid}")
  elif action == "delete":
    pid = str(payload.get("id") or "").strip()
    if not pid:
      raise DriverProfilesError("profile id is required")
    if not store.delete_profile(pid):
      raise DriverProfilesError(f"profile not found: {pid}")
  elif action == "release_mode":
    pid = str(payload.get("id") or "").strip()
    if not pid or "enabled" not in payload:
      raise DriverProfilesError("profile id and enabled are required")
    if store.set_release_mode(pid, bool(payload["enabled"])) is None:
      raise DriverProfilesError(f"profile not found: {pid}")
  elif action == "sync_release":
    ReleaseSync(base_dir=store.base_dir).request_sync()
  elif action == "reset":
    if not payload.get("confirm"):
      raise DriverProfilesError("confirm=true required to reset all driver profiles")
    store.reset_all()
  elif action == "toggle":
    if params is not None and "enabled" in payload:
      params.put_bool("EVDriverProfilesEnabled", bool(payload["enabled"]))
  else:
    raise DriverProfilesError(f"unknown action: {action!r}")

  return read_driver_profiles(params=params, base_dir=base_dir)
