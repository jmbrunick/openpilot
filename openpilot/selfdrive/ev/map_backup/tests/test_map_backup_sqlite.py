"""map_user.sqlite is included in the dated map backup snapshot as a consistent copy."""
import base64
import importlib.util
import json
import os
import sqlite3

from openpilot.selfdrive.ev.map_backup import write_map_snapshot
from openpilot.selfdrive.ev.map_backup.durable import durable_write_json
from openpilot.selfdrive.ev.map_personal import PersonalMapStore


def _pull_module():
  script_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), "../../../../../scripts/nap"))
  spec = importlib.util.spec_from_file_location("pull_map_backup", os.path.join(script_dir, "pull_map_backup.py"))
  assert spec is not None and spec.loader is not None
  mod = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(mod)
  return mod


def test_snapshot_includes_consistent_sqlite_copy_and_round_trips(tmp_path):
  ev_dir = tmp_path / "ev"
  snap_dir = tmp_path / "boot"
  ev_dir.mkdir()
  durable_write_json(str(ev_dir / "map_speed_overrides.json"), {"version": 2, "overrides": [{"way_id": 1, "mph": 55}]})
  store = PersonalMapStore(str(ev_dir / "map_user.sqlite"))
  store.upsert_speed_override(way_id=5, lat=45.0, lon=-95.0, heading=90.0, mph=45,
                              raw={"v": 2, "way_id": 5, "heading": 90.0, "mph": 45, "both": True})
  # Leave the row in the WAL (no checkpoint) to prove the copy is consistent, not a raw file copy.
  assert store._con.execute("PRAGMA journal_mode").fetchone()[0].lower() == "wal"

  snap = write_map_snapshot(ev_dir=str(ev_dir), snap_dir=str(snap_dir), date_str="2026-12-29")
  assert snap is not None
  with open(snap) as f:
    bundle = json.load(f)
  entry = bundle["files"]["map_user.sqlite"]
  assert entry["encoding"] == "base64"
  raw = base64.b64decode(entry["data"])
  out = tmp_path / "copy.sqlite"
  out.write_bytes(raw)
  con = sqlite3.connect(str(out))
  try:
    assert con.execute("SELECT mph FROM speed_overrides").fetchall() == [(45,)]
  finally:
    con.close()
  store.close()

  pull = _pull_module()
  saved = pull.verify_and_write_backup(bundle, str(tmp_path / "backups"), keep=3)
  assert os.path.isfile(os.path.join(saved, "map_user.sqlite"))
  restore_dir = tmp_path / "restored"
  restore_dir.mkdir()
  (restore_dir / "map_user.sqlite-wal").write_bytes(b"stale")
  rc = pull.main(["--backup-dir", str(tmp_path / "backups"), "--restore", "latest", "--target-dir", str(restore_dir)])
  assert rc == 0
  assert not (restore_dir / "map_user.sqlite-wal").exists()
  con = sqlite3.connect(str(restore_dir / "map_user.sqlite"))
  try:
    assert con.execute("SELECT mph FROM speed_overrides").fetchall() == [(45,)]
  finally:
    con.close()


def test_snapshot_with_only_sqlite(tmp_path):
  ev_dir = tmp_path / "ev"
  ev_dir.mkdir()
  PersonalMapStore(str(ev_dir / "map_user.sqlite")).close()
  snap = write_map_snapshot(ev_dir=str(ev_dir), snap_dir=str(tmp_path / "boot"), date_str="2026-12-29")
  assert snap is not None
  with open(snap) as f:
    assert "map_user.sqlite" in json.load(f)["files"]


def test_corrupt_sqlite_in_bundle_is_rejected(tmp_path):
  pull = _pull_module()
  bundle = {"date": "2026-12-29", "files": {"map_user.sqlite": {"encoding": "base64",
            "data": base64.b64encode(b"not a database").decode()}}}
  try:
    pull.verify_and_write_backup(bundle, str(tmp_path / "b"), keep=3)
  except ValueError:
    return
  raise AssertionError("corrupt sqlite accepted")
