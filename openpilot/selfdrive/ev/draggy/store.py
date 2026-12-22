"""Files shared by draghyd, the comma UI overlay and nap_dash.

All live under the EV data dir (/data/media/0/ev on the device):
  draggy_runs.json    completed runs, newest last, capped at MAX_RUNS
  draggy_status.json  live status written by draghyd (~10 Hz while active)
  draggy_cmd/         one small file per pending command (UI / nap_dash -> draghyd)

Commands are separate files so two writers (comma screen + nap_dash) can never
overwrite each other's tap. Every write is atomic (temp file + os.replace).
"""
from __future__ import annotations

import json
import os
import tempfile
import time
import uuid

MAX_RUNS = 100
RUNS_NAME = "draggy_runs.json"
STATUS_NAME = "draggy_status.json"
CMD_DIR_NAME = "draggy_cmd"
COMMANDS = ("arm", "cancel", "again", "dismiss", "delete", "clear")
CMD_MAX_AGE_S = 5.0
STATUS_STALE_S = 3.0


def data_dir() -> str:
  try:
    from openpilot.selfdrive.ev.settings_backup import ev_data_dir
    return ev_data_dir()
  except Exception:
    env = os.environ.get("EV_DATA_DIR")
    if env:
      return env
    if os.path.isdir("/data/media/0"):
      return "/data/media/0/ev"
    return os.path.join(os.path.expanduser("~"), ".comma", "media", "0", "ev")


def runs_path(base: str | None = None) -> str:
  return os.path.join(base or data_dir(), RUNS_NAME)


def status_path(base: str | None = None) -> str:
  return os.path.join(base or data_dir(), STATUS_NAME)


def cmd_dir(base: str | None = None) -> str:
  return os.path.join(base or data_dir(), CMD_DIR_NAME)


def atomic_write_json(path: str, obj) -> None:
  d = os.path.dirname(path)
  os.makedirs(d, exist_ok=True)
  fd, tmp = tempfile.mkstemp(prefix="." + os.path.basename(path) + ".", suffix=".tmp", dir=d)
  try:
    with os.fdopen(fd, "w") as f:
      json.dump(obj, f, separators=(",", ":"))
      f.flush()
      os.fsync(fd)
    os.replace(tmp, path)
  except Exception:
    try:
      os.unlink(tmp)
    except OSError:
      pass
    raise


def _read_json(path: str):
  try:
    with open(path) as f:
      return json.load(f)
  except (OSError, ValueError):
    return None


def load_runs(base: str | None = None) -> list[dict]:
  data = _read_json(runs_path(base))
  if isinstance(data, dict):
    data = data.get("runs")
  if not isinstance(data, list):
    return []
  return [r for r in data if isinstance(r, dict)]


def save_runs(runs: list[dict], base: str | None = None) -> None:
  runs = list(runs)[-MAX_RUNS:]
  atomic_write_json(runs_path(base), {"version": 1, "runs": runs})


def append_run(run: dict, base: str | None = None) -> list[dict]:
  runs = load_runs(base)
  runs.append(run)
  runs = runs[-MAX_RUNS:]
  save_runs(runs, base)
  return runs


def delete_run(run_id: str, base: str | None = None) -> list[dict]:
  runs = [r for r in load_runs(base) if str(r.get("id")) != str(run_id)]
  save_runs(runs, base)
  return runs


def clear_runs(base: str | None = None) -> None:
  save_runs([], base)


def _best(runs: list[dict], key: str, lowest: bool = True):
  vals = [r.get(key) for r in runs if isinstance(r.get(key), (int, float)) and not r.get("aborted")]
  if not vals:
    return None
  return min(vals) if lowest else max(vals)


def personal_bests(runs: list[dict]) -> dict:
  return {
    "t_0_40_mph": _best(runs, "t_0_40_mph"),
    "t_0_60_mph": _best(runs, "t_0_60_mph"),
    "t_0_100_kph": _best(runs, "t_0_100_kph"),
    "t_eighth_mile": _best(runs, "t_eighth_mile"),
    "t_quarter_mile": _best(runs, "t_quarter_mile"),
    "peak_kw": _best(runs, "peak_kw", lowest=False),
    "peak_hp": _best(runs, "peak_hp", lowest=False),
  }


def write_status(status: dict, base: str | None = None) -> None:
  atomic_write_json(status_path(base), status)


def read_status(base: str | None = None, now_mono: float | None = None) -> dict | None:
  st = _read_json(status_path(base))
  if not isinstance(st, dict):
    return None
  now_mono = time.monotonic() if now_mono is None else now_mono
  try:
    age = now_mono - float(st.get("mono", -1e9))
  except (TypeError, ValueError):
    age = 1e9
  st["stale"] = not (-1.0 <= age <= STATUS_STALE_S)
  return st


def send_command(cmd: str, base: str | None = None, run_id: str | None = None, source: str = "") -> bool:
  if cmd not in COMMANDS:
    return False
  d = cmd_dir(base)
  os.makedirs(d, exist_ok=True)
  payload = {"cmd": cmd, "mono": time.monotonic(), "wall": time.time(), "source": source}  # noqa: TID251
  if run_id is not None:
    payload["id"] = str(run_id)
  name = f"{time.monotonic_ns():020d}_{uuid.uuid4().hex[:8]}.json"
  atomic_write_json(os.path.join(d, name), payload)
  return True


def pop_commands(base: str | None = None, now_mono: float | None = None) -> list[dict]:
  d = cmd_dir(base)
  try:
    names = sorted(n for n in os.listdir(d) if n.endswith(".json"))
  except OSError:
    return []
  now_mono = time.monotonic() if now_mono is None else now_mono
  out = []
  for n in names:
    p = os.path.join(d, n)
    data = _read_json(p)
    try:
      os.unlink(p)
    except OSError:
      continue
    if not isinstance(data, dict) or data.get("cmd") not in COMMANDS:
      continue
    try:
      age = now_mono - float(data.get("mono", now_mono))
    except (TypeError, ValueError):
      age = 0.0
    if age > CMD_MAX_AGE_S or age < -CMD_MAX_AGE_S:
      continue  # stale tap from before a restart
    out.append(data)
  return out
