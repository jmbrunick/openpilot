"""Dated snapshots of user map files written to the comma log root (boot/).

Snapshots live at /data/media/0/realdata/boot/ev_map_backup_YYYY-MM-DD.json.
Because boot/ is in openpilot's immediate upload folders and accepted by comma's
upload_urls / bootlogs APIs, snapshots upload automatically on Wi-Fi and can
also be requested on demand via Athena.
"""
from __future__ import annotations

import datetime
import hashlib
import json
import logging
import os
import re
from typing import Any

from openpilot.selfdrive.ev.map_backup.durable import durable_load_json, durable_write_json

log = logging.getLogger(__name__)

SNAPSHOT_VERSION = 1
SNAPSHOT_PREFIX = "ev_map_backup_"
SNAPSHOT_RE = re.compile(r"^ev_map_backup_(\d{4}-\d{2}-\d{2})\.json$")
DEFAULT_KEEP_LOCAL = 7

USER_MAP_FILES: tuple[str, ...] = (
  "map_speed_overrides.json",
  "tesla_learned_limits.json",
  "stop_signs_learned.json",
)


def default_ev_dir() -> str:
  env = os.environ.get("EV_DATA_DIR")
  if env:
    return env
  if os.path.isdir("/data/media/0"):
    return "/data/media/0/ev"
  return os.path.join(os.path.expanduser("~"), ".comma", "media", "0", "ev")


def default_snapshot_dir() -> str:
  env = os.environ.get("EV_MAP_SNAPSHOT_DIR")
  if env:
    return env
  try:
    from openpilot.common.hardware.hw import Paths
    return os.path.join(Paths.log_root(), "boot")
  except Exception:
    if os.path.isdir("/data/media/0/realdata"):
      return "/data/media/0/realdata/boot"
    return os.path.join(os.path.expanduser("~"), ".comma", "media", "0", "realdata", "boot")


def _sha256_bytes(raw: bytes) -> str:
  return hashlib.sha256(raw).hexdigest()


def _content_hash(files_map: dict[str, dict[str, Any]]) -> str:
  h = hashlib.sha256()
  for name in sorted(files_map):
    h.update(name.encode("utf-8"))
    h.update(b":")
    h.update(files_map[name]["sha256"].encode("ascii"))
    h.update(b"\n")
  return h.hexdigest()


def _snapshot_validator(data: Any) -> bool:
  return isinstance(data, dict) and isinstance(data.get("files"), dict)


def _prune_old_snapshots(snap_dir: str, keep_local: int) -> None:
  if keep_local <= 0 or not os.path.isdir(snap_dir):
    return
  found: list[tuple[str, str]] = []
  try:
    for name in os.listdir(snap_dir):
      m = SNAPSHOT_RE.match(name)
      if m:
        found.append((m.group(1), os.path.join(snap_dir, name)))
  except OSError:
    return
  found.sort(key=lambda item: item[0], reverse=True)
  for _, old_path in found[keep_local:]:
    for p in (old_path, old_path + ".bak"):
      try:
        if os.path.exists(p):
          os.unlink(p)
      except OSError:
        pass


def write_map_snapshot(
  *,
  ev_dir: str | None = None,
  snap_dir: str | None = None,
  date_str: str | None = None,
  force: bool = False,
  keep_local: int = DEFAULT_KEEP_LOCAL,
  mirror_latest: bool = True,
) -> str | None:
  """Bundle all valid user map files into a dated JSON snapshot under boot/.

  Skips rewriting if today's snapshot already has the exact same content hash
  (unless force=True). Returns the snapshot path on write/match, or None if
  there are no user map files to back up.
  """
  src_dir = ev_dir or default_ev_dir()
  dst_dir = snap_dir or default_snapshot_dir()
  day = date_str or datetime.datetime.now(datetime.UTC).strftime("%Y-%m-%d")

  files_map: dict[str, dict[str, Any]] = {}
  for name in USER_MAP_FILES:
    path = os.path.join(src_dir, name)
    data, source = durable_load_json(path, validator=lambda d: isinstance(d, dict))
    if data is None:
      continue
    canonical = json.dumps(data, separators=(",", ":"), sort_keys=True).encode("utf-8")
    files_map[name] = {
      "sha256": _sha256_bytes(canonical),
      "bytes": len(canonical),
      "source": source,
      "data": data,
    }

  if not files_map:
    return None

  c_hash = _content_hash(files_map)
  snap_path = os.path.join(dst_dir, f"{SNAPSHOT_PREFIX}{day}.json")

  if not force and os.path.isfile(snap_path):
    existing, _ = durable_load_json(snap_path, validator=_snapshot_validator)
    if isinstance(existing, dict) and existing.get("content_sha256") == c_hash:
      return snap_path

  payload = {
    "version": SNAPSHOT_VERSION,
    "date": day,
    "created_at": datetime.datetime.now(datetime.UTC).strftime("%Y-%m-%dT%H:%M:%SZ"),
    "content_sha256": c_hash,
    "files": files_map,
  }

  ok = durable_write_json(snap_path, payload, compact=True, validator=_snapshot_validator)
  if not ok:
    return None

  _prune_old_snapshots(dst_dir, keep_local)

  if mirror_latest:
    mirror_path = os.path.join(src_dir, "map_backup_latest.json")
    durable_write_json(mirror_path, payload, compact=True, validator=_snapshot_validator)

  return snap_path


def load_latest_snapshot_file(
  filename: str,
  *,
  snap_dir: str | None = None,
  ev_dir: str | None = None,
) -> dict[str, Any] | None:
  """Recover a single user map file's JSON dict from the newest valid snapshot."""
  candidates: list[str] = []
  s_dir = snap_dir or default_snapshot_dir()
  if os.path.isdir(s_dir):
    try:
      dated = []
      for name in os.listdir(s_dir):
        m = SNAPSHOT_RE.match(name)
        if m:
          dated.append((m.group(1), os.path.join(s_dir, name)))
      dated.sort(key=lambda item: item[0], reverse=True)
      candidates.extend(p for _, p in dated)
    except OSError:
      pass

  e_dir = ev_dir or default_ev_dir()
  mirror = os.path.join(e_dir, "map_backup_latest.json")
  if os.path.isfile(mirror):
    candidates.append(mirror)

  for path in candidates:
    snap, _ = durable_load_json(path, validator=_snapshot_validator)
    if not isinstance(snap, dict):
      continue
    entry = snap.get("files", {}).get(filename)
    if not isinstance(entry, dict) or not isinstance(entry.get("data"), dict):
      continue
    expected_sha = entry.get("sha256")
    if expected_sha:
      actual_sha = _sha256_bytes(
        json.dumps(entry["data"], separators=(",", ":"), sort_keys=True).encode("utf-8")
      )
      if actual_sha != expected_sha:
        log.warning("map_backup: checksum mismatch for %s in %s", filename, path)
        continue
    return entry["data"]
  return None
