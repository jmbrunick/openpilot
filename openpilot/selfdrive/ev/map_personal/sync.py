"""Keep map_user.sqlite in step with the live JSON map stores.

The JSON files stay the source of truth for driving. After each successful save of
map_speed_overrides.json, tesla_learned_limits.json or stop_signs_learned.json, the change is
mirrored into map_user.sqlite (next to the JSON file) on a background thread, so the control
loop never waits on SQLite.

The mirror is incremental: rows are compared with what the database holds, and only changed,
new or removed rows are written. Tombstones are respected: a JSON row that a tombstone covers is
not put back into the database. Rows the stop learner wrote straight into learned_controls are
left alone; only rows mirrored from stop_signs_learned.json are removed when they leave the JSON.
"""
from __future__ import annotations

import json
import logging
import os
import queue
import threading

log = logging.getLogger(__name__)

_q: queue.Queue = queue.Queue()
_thread: threading.Thread | None = None
_lock = threading.Lock()
_pending: set = set()


def _db_for(json_path: str) -> str:
  from openpilot.selfdrive.ev.map_personal.schema import USER_DB_FILENAME
  env = os.environ.get("EV_MAP_USER_DB")
  if env:
    return env
  return os.path.join(os.path.dirname(os.path.abspath(json_path)), USER_DB_FILENAME)


def _worker() -> None:
  while True:
    kind, path = _q.get()
    with _lock:
      _pending.discard((kind, path))   # a save from here on queues a fresh run
    try:
      sync_now(kind, path)
    except Exception:
      log.exception("map_user.sqlite mirror failed for %s", path)
    finally:
      _q.task_done()


def _enqueue(kind: str, path: str) -> None:
  global _thread
  if os.environ.get("EV_MAP_USER_SYNC", "1") == "0":
    return
  with _lock:
    if _thread is None or not _thread.is_alive():
      _thread = threading.Thread(target=_worker, name="map_user_sync", daemon=True)
      _thread.start()
    if (kind, path) in _pending:
      return
    _pending.add((kind, path))
  _q.put((kind, path))


def mirror_overrides(path: str) -> None:
  _enqueue("overrides", path)


def mirror_learned(path: str) -> None:
  _enqueue("learned", path)


def mirror_stops(path: str) -> None:
  _enqueue("stops", path)


def flush(timeout: float = 10.0) -> None:
  """Wait until queued mirrors are written (tests, shutdown)."""
  import time
  end = time.monotonic() + timeout
  while time.monotonic() < end:
    with _lock:
      if not _pending and _q.unfinished_tasks == 0:
        return
    time.sleep(0.02)


def _read(path: str):
  try:
    with open(path) as f:
      d = json.load(f)
    return d if isinstance(d, dict) else None
  except (OSError, ValueError):
    return None


def sync_now(kind: str, path: str) -> None:
  from openpilot.selfdrive.ev.map_personal.store import PersonalMapStore
  data = _read(path)
  if data is None:
    if os.path.exists(path):
      return   # unreadable: leave the database as it is
    data = {}
  store = PersonalMapStore(_db_for(path))
  try:
    if kind == "overrides":
      _sync_overrides(store, data.get("overrides", []) or [])
    elif kind == "learned":
      _sync_learned(store, data.get("rows", []) or [])
    elif kind == "stops":
      _sync_stops(store, data.get("stops", []) or [])
  finally:
    store.close()


def _override_fields(e: dict):
  lat = e.get("sign_lat", e.get("lat"))
  lon = e.get("sign_lon", e.get("lon"))
  mph = e.get("mph")
  if mph is None:
    return None
  lat = 0.0 if lat is None else float(lat)
  lon = 0.0 if lon is None else float(lon)
  heading = float(e.get("bearing", e.get("heading", 0.0)) or 0.0)
  return lat, lon, heading, int(mph)


def _sync_overrides(store, rows) -> None:
  from openpilot.selfdrive.ev.map_personal.store import override_key
  from openpilot.selfdrive.nap import speed_units
  con = store._con
  want: dict[str, tuple] = {}
  order = []
  for e in rows:
    if not isinstance(e, dict):
      continue
    f = _override_fields(e)
    if f is None:
      continue
    lat, lon, heading, mph = f
    way = int(e["way_id"]) if e.get("way_id") is not None else None
    key = override_key(way, lat, lon, heading, mph)
    n = 2
    base = key
    while key in want:   # identical rows: keep both, distinct keys
      key = f"{base}#{n}"
      n += 1
    want[key] = (way, lat, lon, heading, mph, e)
    order.append(key)
  have = {r[0]: r[1] for r in con.execute("SELECT entry_key, raw_json FROM speed_overrides")}
  changed = False
  for key in order:
    way, lat, lon, heading, mph, e = want[key]
    raw = json.dumps(e, separators=(",", ":"))
    if have.get(key) == raw:
      continue
    if key not in have and store.is_tombstoned("speed_override", key, lat=lat, lon=lon, heading=heading, radius_m=20.0):
      continue
    con.execute(
      """INSERT OR REPLACE INTO speed_overrides
         (entry_key, way_id, lat, lon, heading, mph, metric, source, raw_json, updated_at)
         VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?)""",
      (key, way, lat, lon, heading % 360.0, mph, int(bool(speed_units.record_is_kph(e))),
       str(e.get("source", "migrated")), raw, float(e.get("t", 0.0) or 0.0)),
    )
    changed = True
  for key in have:
    if key not in want:
      con.execute("DELETE FROM speed_overrides WHERE entry_key=?", (key,))
      changed = True
  if changed:
    con.commit()


def learned_geo(r):
  """(lat, lon, heading, section_json) mirrored from one learned JSON row."""
  if len(r) <= 11 or r[11] is None:
    return None, None, None, None
  p = r[11]
  if p == "unavailable":
    return None, None, None, json.dumps({"status": "unavailable"}, separators=(",", ":"))
  from openpilot.selfdrive.mapd.tesla_learned_anchor import valid_position
  if not valid_position(p):
    return None, None, None, None
  section = {
    "start": [p[3], p[4]] if p[3] is not None else None,
    "end": [p[5], p[6]] if p[3] is not None else None,
    "source": p[9],
  }
  return (float(p[0]), float(p[1]), None if p[2] is None else float(p[2]),
          json.dumps(section, separators=(",", ":")))


def _sync_learned(store, rows) -> None:
  con = store._con
  want = {}
  geo = {}
  for r in rows:
    try:
      if not isinstance(r, list) or len(r) < 10:
        continue
      key = (int(r[0]), int(r[1]))
      metric = int(len(r) > 10 and int(r[10]) == 1)
      values = (int(r[2]), int(r[3]), metric, int(r[4]), int(r[9]), int(r[8]), int(r[5]), int(r[6]), str(r[7]))
      g = learned_geo(r)
      want[key] = values
      geo[key] = g
    except (TypeError, ValueError):
      continue
  have = {}
  have_geo = {}
  for row in con.execute(
      """SELECT way_id, bin_idx, limit_val, osm_val, metric, passes, drives, active, first_ts, last_ts, drive_id,
                lat, lon, heading, section_json FROM tesla_learned"""):
    key = (int(row[0]), int(row[1]))
    have[key] = (*row[2:10], str(row[10]))
    have_geo[key] = tuple(row[11:15])
  changed = False
  for key, v in want.items():
    g = geo[key]
    old_g = have_geo.get(key)
    # Preserve coordinates previously written directly to the personal database for a legacy row.
    if g[0] is None and old_g is not None and old_g[0] is not None and old_g[1] is not None and have[key][:3] == v[:3]:
      g = old_g
    if have.get(key) == v and old_g == g:
      continue
    if key not in have and store.is_tombstoned("tesla_learned", f"{key[0]}:{key[1]}"):
      continue
    con.execute(
      """INSERT OR REPLACE INTO tesla_learned
         (way_id, bin_idx, limit_val, osm_val, metric, passes, drives, active, first_ts, last_ts, drive_id,
          lat, lon, heading, section_json)
         VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)""",
      (key[0], key[1], *v, *g),
    )
    changed = True
  for key in have:
    if key not in want:
      con.execute("DELETE FROM tesla_learned WHERE way_id=? AND bin_idx=?", key)
      changed = True
  if changed:
    con.commit()


_STOPS_META = "json_mirrored_stop_ids"


def _sync_stops(store, stops) -> None:
  """Mirror stop_signs_learned.json rows into learned_controls.

  Mirrored rows are plain inserts tagged drive "json" (no merging), so re-running the mirror never
  changes hits or positions, and rows the stop learner wrote itself are never touched."""
  from openpilot.selfdrive.ev.map_bundle import KIND_STOP
  from openpilot.selfdrive.ev.map_personal.store import control_key
  con = store._con
  mirrored = {}
  for rid, lat, lon, _h in con.execute(
      "SELECT id, lat, lon, heading FROM learned_controls WHERE kind=? AND drives_json=?", (KIND_STOP, '["json"]')):
    mirrored[(round(lat, 6), round(lon, 6))] = int(rid)
  want = {}
  for item in stops:
    if not isinstance(item, dict):
      continue
    try:
      lat, lon, brg = float(item["lat"]), float(item["lon"]), float(item.get("brg", 0.0))
      kind_src = int(item.get("kind", 2))
    except (KeyError, TypeError, ValueError):
      continue
    want[(round(lat, 6), round(lon, 6))] = (lat, lon, brg, kind_src, item)
  for k, rid in mirrored.items():
    if k not in want:
      con.execute("DELETE FROM learned_controls WHERE id=?", (rid,))
  for k, (lat, lon, brg, kind_src, item) in want.items():
    if k in mirrored:
      continue
    ck = control_key(KIND_STOP, lat, lon, brg)
    if store.is_tombstoned("learned_control", ck, lat=lat, lon=lon, heading=brg):
      continue
    status = "active" if kind_src == 2 else "pending"
    con.execute(
      """INSERT INTO learned_controls (kind, lat, lon, heading, status, source, hits, drives_json, last_t)
         VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?)""",
      (KIND_STOP, lat, lon, brg % 360.0, status, kind_src, int(item.get("hits", 1) or 1), '["json"]',
       float(item.get("t", 0.0) or 0.0)),
    )
  con.commit()
