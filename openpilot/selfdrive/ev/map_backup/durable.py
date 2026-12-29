"""Crash-safe JSON persistence for user map data.

Every write goes through temp file -> flush -> fsync -> atomic .bak rotation ->
os.replace -> parent dir fsync so a power cut cannot tear a user map file.
Every load falls back from a corrupt primary file to .bak and then to the
newest local snapshot, preserving the corrupt file as .corrupt and never
silently overwriting good data with an empty store.
"""
from __future__ import annotations

import json
import logging
import os
import tempfile
from collections.abc import Callable
from typing import Any

log = logging.getLogger(__name__)


def _fsync_dir(dir_path: str) -> None:
  try:
    fd = os.open(dir_path, os.O_RDONLY)
    try:
      os.fsync(fd)
    finally:
      os.close(fd)
  except OSError:
    pass


def _write_temp_and_replace(path: str, raw: bytes) -> None:
  parent = os.path.dirname(os.path.abspath(path)) or "."
  os.makedirs(parent, exist_ok=True)
  fd, tmp = tempfile.mkstemp(dir=parent, prefix=".ev_tmp_")
  try:
    with os.fdopen(fd, "wb") as f:
      f.write(raw)
      f.flush()
      os.fsync(f.fileno())
    os.replace(tmp, path)
    _fsync_dir(parent)
  except Exception:
    try:
      if os.path.exists(tmp):
        os.unlink(tmp)
    except OSError:
      pass
    raise


def _read_valid_json(path: str, validator: Callable[[Any], bool] | None = None) -> tuple[bool, Any]:
  try:
    with open(path, "rb") as f:
      raw = f.read()
    if not raw.strip():
      return False, None
    data = json.loads(raw.decode("utf-8"))
  except (OSError, UnicodeDecodeError, ValueError):
    return False, None
  if validator is not None and not validator(data):
    return False, None
  return True, data


def durable_write_json(
  path: str,
  payload: Any,
  *,
  backup_ext: str = ".bak",
  compact: bool = True,
  validator: Callable[[Any], bool] | None = None,
) -> bool:
  """Atomically write JSON with fsync and rotate the previous valid file to .bak."""
  if compact:
    raw = json.dumps(payload, separators=(",", ":")).encode("utf-8")
  else:
    raw = (json.dumps(payload, indent=2, sort_keys=True) + "\n").encode("utf-8")

  # Rotate existing primary to .bak only if primary is currently valid JSON.
  if os.path.isfile(path):
    ok, _ = _read_valid_json(path, validator=validator)
    if ok:
      try:
        with open(path, "rb") as f:
          prev_raw = f.read()
        _write_temp_and_replace(path + backup_ext, prev_raw)
      except OSError as e:
        log.warning("map_backup: failed to rotate %s -> %s: %s", path, path + backup_ext, e)

  try:
    _write_temp_and_replace(path, raw)
    return True
  except OSError as e:
    log.warning("map_backup: failed to write %s: %s", path, e)
    return False


def _preserve_corrupt(path: str) -> None:
  corrupt_path = path + ".corrupt"
  try:
    if os.path.isfile(path) and not os.path.exists(corrupt_path):
      with open(path, "rb") as f:
        raw = f.read()
      _write_temp_and_replace(corrupt_path, raw)
  except OSError:
    pass


def durable_load_json(
  path: str,
  *,
  validator: Callable[[Any], bool] | None = None,
  backup_ext: str = ".bak",
  snapshot_loader: Callable[[], Any | None] | None = None,
) -> tuple[Any | None, str]:
  """Load JSON from path, falling back to .bak and then snapshot_loader on corruption.

  Returns (data, source) where source is one of:
    - "primary": loaded from path
    - "backup": path was missing/corrupt; recovered from path + .bak
    - "snapshot": path and .bak were missing/corrupt; recovered from snapshot_loader
    - "missing": neither path nor .bak exists (fresh store)
    - "corrupt": path exists and is corrupt, and no valid backup/snapshot was found
  """
  primary_exists = os.path.exists(path)
  if primary_exists:
    ok, data = _read_valid_json(path, validator=validator)
    if ok:
      return data, "primary"
    log.warning("map_backup: primary file %s is corrupt; trying backup", path)
    _preserve_corrupt(path)

  bak_path = path + backup_ext
  if os.path.exists(bak_path):
    ok, data = _read_valid_json(bak_path, validator=validator)
    if ok:
      log.warning("map_backup: recovered %s from %s", path, bak_path)
      return data, "backup"
    log.warning("map_backup: backup file %s is also corrupt", bak_path)

  if primary_exists and snapshot_loader is not None:
    try:
      snap_data = snapshot_loader()
      if snap_data is not None and (validator is None or validator(snap_data)):
        log.warning("map_backup: recovered %s from dated snapshot", path)
        return snap_data, "snapshot"
    except Exception as e:
      log.warning("map_backup: snapshot recovery failed for %s: %s", path, e)

  if primary_exists:
    return None, "corrupt"
  return None, "missing"


def log_trim(store_name: str, dropped: int, kept: int, cap: int) -> None:
  """Log whenever a user map store trims entries instead of doing so silently."""
  if dropped <= 0:
    return
  log.warning(
    "map_backup: %s trimmed %d oldest entries (kept %d, cap %d)",
    store_name, dropped, kept, cap,
  )
