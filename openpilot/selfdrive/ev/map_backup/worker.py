"""Run map snapshots in the background, independently of settings backups."""

from __future__ import annotations

import logging
import os
import sys
import threading

log = logging.getLogger(__name__)

_lock = threading.Lock()
_pending: dict[tuple[str, str], None] = {}
_thread: threading.Thread | None = None


def _run() -> None:
  global _thread
  if sys.platform == "linux":
    try:
      # On Linux this lowers only the calling thread's priority.
      tid = threading.get_native_id()
      priority = os.getpriority(os.PRIO_PROCESS, tid)
      if priority < 10:
        os.setpriority(os.PRIO_PROCESS, tid, 10)
    except OSError:
      pass

  while True:
    with _lock:
      if not _pending:
        _thread = None
        return
      ev_dir, snap_dir = next(iter(_pending))
      del _pending[(ev_dir, snap_dir)]
    try:
      from openpilot.selfdrive.ev.map_backup.snapshot import write_map_snapshot

      write_map_snapshot(ev_dir=ev_dir, snap_dir=snap_dir)
    except Exception:
      log.exception("map_backup: background snapshot failed")


def start_map_backup(ev_dir: str | None = None) -> threading.Thread | None:
  """Queue a snapshot without waiting. Requests made during a write are coalesced."""
  global _thread
  try:
    settings_override = os.environ.get("EV_SETTINGS_BACKUP_PATH")
    if ev_dir is None and settings_override and not os.environ.get("EV_MAP_SNAPSHOT_DIR"):
      # Keep custom settings locations (and tests) from writing real map backups.
      return None

    from openpilot.selfdrive.ev.map_backup.snapshot import default_ev_dir, default_snapshot_dir

    if ev_dir is None and settings_override:
      ev_dir = os.path.dirname(settings_override) or None
    source = ev_dir or default_ev_dir()
    destination = default_snapshot_dir()

    with _lock:
      _pending[(source, destination)] = None
      if _thread is None:
        thread = threading.Thread(target=_run, name="ev-map-backup", daemon=True)
        thread.start()
        _thread = thread
      return _thread
  except Exception:
    log.exception("map_backup: could not start background snapshot")
    return None
