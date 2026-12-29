import importlib.util
import json
import logging
import os
import subprocess
import sys

from openpilot.selfdrive.ev.map_backup import (
  durable_load_json,
  durable_write_json,
  load_latest_snapshot_file,
  write_map_snapshot,
)
from openpilot.selfdrive.mapd.speed_overrides import SpeedOverrides
from openpilot.selfdrive.mapd.tesla_learned import TeslaLearned
from openpilot.selfdrive.nap_stopmap.store import LearnedStore, SRC_CAM


def test_durable_write_and_bak_recovery(tmp_path):
  p = str(tmp_path / "data.json")
  assert durable_write_json(p, {"v": 1, "items": [1, 2]})
  assert durable_write_json(p, {"v": 1, "items": [1, 2, 3]})
  assert os.path.isfile(p + ".bak")

  # Corrupt primary file -> should recover from .bak and preserve .corrupt
  with open(p, "w") as f:
    f.write("{corrupt json!!!")
  data, src = durable_load_json(p, validator=lambda d: isinstance(d, dict))
  assert src == "backup"
  assert data == {"v": 1, "items": [1, 2]}
  assert os.path.isfile(p + ".corrupt")


def test_snapshot_write_dedup_prune_and_recovery(tmp_path):
  ev_dir = tmp_path / "ev"
  snap_dir = tmp_path / "boot"
  ev_dir.mkdir()
  durable_write_json(str(ev_dir / "map_speed_overrides.json"), {"version": 2, "overrides": [{"way_id": 1, "mph": 55}]})
  durable_write_json(str(ev_dir / "tesla_learned_limits.json"), {"v": 1, "bin_m": 200, "rows": []})

  s1 = write_map_snapshot(ev_dir=str(ev_dir), snap_dir=str(snap_dir), date_str="2026-12-28", keep_local=2)
  assert s1 is not None and os.path.isfile(s1)
  mtime1 = os.path.getmtime(s1)
  # Same content hash -> skipped rewrite
  s1_again = write_map_snapshot(ev_dir=str(ev_dir), snap_dir=str(snap_dir), date_str="2026-12-28", keep_local=2)
  assert s1_again == s1 and os.path.getmtime(s1) == mtime1

  # Write 2 more days -> oldest pruned (keep_local=2)
  write_map_snapshot(ev_dir=str(ev_dir), snap_dir=str(snap_dir), date_str="2026-12-29", keep_local=2)
  write_map_snapshot(ev_dir=str(ev_dir), snap_dir=str(snap_dir), date_str="2026-12-30", keep_local=2)
  assert not os.path.exists(snap_dir / "ev_map_backup_2026-12-28.json")
  assert os.path.isfile(snap_dir / "ev_map_backup_2026-12-30.json")

  # Corrupt both primary and .bak -> recover from snapshot
  ov_path = str(ev_dir / "map_speed_overrides.json")
  with open(ov_path, "w") as f:
    f.write("BROKEN")
  with open(ov_path + ".bak", "w") as f:
    f.write("ALSO_BROKEN")
  data, src = durable_load_json(
    ov_path,
    validator=lambda d: isinstance(d, dict),
    snapshot_loader=lambda: load_latest_snapshot_file("map_speed_overrides.json", snap_dir=str(snap_dir), ev_dir=str(ev_dir)),
  )
  assert src == "snapshot"
  assert data is not None
  assert data["overrides"][0]["mph"] == 55


def test_corrupt_unrecoverable_does_not_overwrite(tmp_path):
  p = str(tmp_path / "map_speed_overrides.json")
  with open(p, "w") as f:
    f.write("CORRUPT_RAW_BYTES")
  ov = SpeedOverrides(path=p)
  assert ov._corrupt_unrecoverable
  ov.save()
  with open(p) as f:
    assert f.read() == "CORRUPT_RAW_BYTES"


def test_stores_recover_and_log_trim(tmp_path, caplog):
  # TeslaLearned
  tl_path = str(tmp_path / "tesla_learned_limits.json")
  tl = TeslaLearned(path=tl_path, drive=1)
  tl.commit_section((101, 0), 45, 55, 1000.0)
  assert tl.save(1000.0, force=True)
  tl.commit_section((102, 0), 35, 45, 1010.0)
  assert tl.save(1010.0, force=True)
  with open(tl_path, "w") as f:
    f.write("{bad")
  tl2 = TeslaLearned(path=tl_path, drive=2)
  tl2.load()
  assert (101, 0) in tl2.rows

  # LearnedStore
  st_path = str(tmp_path / "stop_signs_learned.json")
  st = LearnedStore(path=st_path)
  st.add(45.0, -95.0, 90.0, SRC_CAM, "d1", now=100.0)
  assert st.save()
  st.add(45.1, -95.1, 180.0, SRC_CAM, "d2", now=200.0)
  assert st.save()
  with open(st_path, "w") as f:
    f.write("{bad")
  st2 = LearnedStore(path=st_path)
  assert len(st2.items) == 1

  # Trim logging
  from openpilot.selfdrive.ev.map_backup import log_trim
  with caplog.at_level(logging.WARNING):
    log_trim("tesla_learned", 50, 8000, 10000)
  assert "trimmed 50 oldest entries" in caplog.text


def test_pull_script_verify_prune_and_restore(tmp_path):
  ev_dir = tmp_path / "ev"
  snap_dir = tmp_path / "boot"
  backup_root = tmp_path / "backups"
  restore_dir = tmp_path / "restored"
  ev_dir.mkdir()
  durable_write_json(str(ev_dir / "map_speed_overrides.json"), {"version": 2, "overrides": [{"way_id": 7, "mph": 40}]})
  snap_path = write_map_snapshot(ev_dir=str(ev_dir), snap_dir=str(snap_dir), date_str="2026-12-29")
  assert snap_path is not None

  with open(snap_path) as f:
    bundle = json.load(f)

  # Load pull_map_backup helpers via importlib
  script_dir = os.path.abspath(os.path.join(os.path.dirname(__file__), "../../../../../scripts/nap"))
  spec = importlib.util.spec_from_file_location("pull_map_backup", os.path.join(script_dir, "pull_map_backup.py"))
  assert spec is not None and spec.loader is not None
  pull_map_backup = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(pull_map_backup)
  for day in ("2026-12-27", "2026-12-28", "2026-12-29"):
    b = dict(bundle, date=day)
    pull_map_backup.verify_and_write_backup(b, str(backup_root), keep=2)
  assert not (backup_root / "2026-12-27").exists()
  assert (backup_root / "2026-12-29" / "map_speed_overrides.json").is_file()

  rc = pull_map_backup.main(["--backup-dir", str(backup_root), "--restore", "latest", "--target-dir", str(restore_dir)])
  assert rc == 0
  with open(restore_dir / "map_speed_overrides.json") as f:
    restored = json.load(f)
  assert restored["overrides"][0]["mph"] == 40

  # Verify --help documents rolling retention & exit codes
  proc = subprocess.run([sys.executable, os.path.join(script_dir, "pull_map_backup.py"), "--help"], capture_output=True, text=True, check=True)
  assert "Rolling retention" in proc.stdout
  assert "--keep" in proc.stdout
