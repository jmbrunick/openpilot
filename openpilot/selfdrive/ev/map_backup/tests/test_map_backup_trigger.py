"""Map snapshots at startup and at the end of a drive do not depend on settings changes."""

import ast
import json
import threading
from pathlib import Path

import pytest

from openpilot.selfdrive.ev.settings_backup import save_ev_settings_backup

ROOT = Path(__file__).resolve().parents[4]


class _Params:
  def __init__(self):
    self.values = {"EVMapSpeedAccel": 4}

  def get(self, key, *args, **kwargs):
    return self.values.get(key)


def _wait_for_backups():
  while True:
    threads = [t for t in threading.enumerate() if t.name == "ev-map-backup"]
    if not threads:
      return
    for t in threads:
      t.join(timeout=10)
      assert not t.is_alive(), "map backup did not finish"


def _run_lifecycle(phase, params):
  """Execute the backup calls the manager actually makes at the given lifecycle point."""
  tree = ast.parse((ROOT / "system/manager/manager.py").read_text(encoding="utf-8"))
  functions = {n.name: n for n in tree.body if isinstance(n, ast.FunctionDef)}
  if phase == "startup":
    bodies = [functions[name].body for name in ("manager_init", "main", "manager_thread")]
  else:
    bodies = [n.body for n in ast.walk(functions["manager_thread"]) if isinstance(n, ast.If) and ast.unparse(n.test) == "not started and started_prev"]
    assert len(bodies) == 1

  statements: list[ast.stmt] = []
  for body in bodies:
    for stmt in body:
      if isinstance(stmt, ast.ImportFrom) and stmt.module == "openpilot.selfdrive.ev.map_backup.worker":
        statements.append(stmt)
      elif (
        isinstance(stmt, ast.Expr)
        and isinstance(stmt.value, ast.Call)
        and isinstance(stmt.value.func, ast.Name)
        and stmt.value.func.id in ("save_ev_settings_backup", "start_map_backup")
      ):
        statements.append(stmt)

  module = ast.Module(body=statements, type_ignores=[])
  namespace = {"params": params, "save_ev_settings_backup": save_ev_settings_backup}
  for stmt in tree.body:
    if isinstance(stmt, ast.ImportFrom) and stmt.module == "openpilot.selfdrive.ev.map_backup.worker":
      exec(compile(ast.Module(body=[stmt], type_ignores=[]), "manager.py", "exec"), namespace)
  exec(compile(module, "manager.py", "exec"), namespace)
  _wait_for_backups()


@pytest.fixture
def device(tmp_path, monkeypatch):
  ev = tmp_path / "ev"
  boot = tmp_path / "boot"
  ev.mkdir()
  monkeypatch.setenv("EV_DATA_DIR", str(ev))
  monkeypatch.delenv("EV_SETTINGS_BACKUP_PATH", raising=False)
  monkeypatch.delenv("EV_MAP_SNAPSHOT_DIR", raising=False)
  # Seed settings as on a device that already had a settings backup before map backups existed.
  params = _Params()
  monkeypatch.setenv("EV_SETTINGS_BACKUP_PATH", str(ev / "settings_backup.json"))
  assert save_ev_settings_backup(params)
  _wait_for_backups()
  monkeypatch.delenv("EV_SETTINGS_BACKUP_PATH")
  monkeypatch.setenv("EV_MAP_SNAPSHOT_DIR", str(boot))
  (ev / "map_speed_overrides.json").write_text(json.dumps({"version": 2, "overrides": [{"way_id": 7, "mph": 40}]}))
  return params, ev, boot


@pytest.mark.parametrize("phase", ["startup", "end_of_drive"])
def test_unchanged_settings_still_write_map_backup(device, phase):
  params, ev, boot = device
  settings = ev / "settings_backup.json"
  before = settings.read_bytes()
  before_stat = settings.stat()
  assert not list(boot.glob("ev_map_backup_*.json"))

  _run_lifecycle(phase, params)

  snapshots = list(boot.glob("ev_map_backup_*.json"))
  assert len(snapshots) == 1
  bundle = json.loads(snapshots[0].read_text())
  assert bundle["files"]["map_speed_overrides.json"]["data"]["overrides"] == [{"way_id": 7, "mph": 40}]

  # Settings backup itself remains untouched when settings have not changed.
  assert settings.read_bytes() == before
  assert settings.stat().st_mtime_ns == before_stat.st_mtime_ns

  # Same map data on the same day: keep the existing file without rewriting it.
  snapshot = snapshots[0]
  original = snapshot.read_bytes()
  original_stat = snapshot.stat()
  _run_lifecycle("end_of_drive", params)
  assert list(boot.glob("ev_map_backup_*.json")) == [snapshot]
  assert snapshot.read_bytes() == original
  assert snapshot.stat().st_mtime_ns == original_stat.st_mtime_ns

  # Changed map data updates the same daily file.
  (ev / "map_speed_overrides.json").write_text(json.dumps({"version": 2, "overrides": [{"way_id": 7, "mph": 45}]}))
  _run_lifecycle("end_of_drive", params)
  assert list(boot.glob("ev_map_backup_*.json")) == [snapshot]
  bundle = json.loads(snapshot.read_text())
  assert bundle["files"]["map_speed_overrides.json"]["data"]["overrides"][0]["mph"] == 45
  assert settings.read_bytes() == before


def test_background_backup_does_not_block_and_coalesces_requests(device, monkeypatch):
  from openpilot.selfdrive.ev.map_backup import snapshot
  from openpilot.selfdrive.ev.map_backup.worker import start_map_backup

  _, ev, boot = device
  entered = threading.Event()
  release = threading.Event()
  calls = []
  real_write = snapshot.write_map_snapshot

  def slow_write(**kwargs):
    calls.append(kwargs)
    entered.set()
    assert release.wait(timeout=10)
    return real_write(**kwargs)

  monkeypatch.setattr(snapshot, "write_map_snapshot", slow_write)
  try:
    start_map_backup()
    assert entered.wait(timeout=10)
    start_map_backup()
    start_map_backup()
    assert not list(boot.glob("ev_map_backup_*.json"))
  finally:
    release.set()
    _wait_for_backups()

  assert calls == [{"ev_dir": str(ev), "snap_dir": str(boot)}] * 2
  assert len(list(boot.glob("ev_map_backup_*.json"))) == 1
