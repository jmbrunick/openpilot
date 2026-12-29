"""SQLite schema for /data/media/0/ev/map_user.sqlite (personal map layer).

Stores user speed overrides, learned Tesla limits, learned stop signs & traffic
signals, and deletion tombstones. Every entry stores (lat, lon, heading) alongside
OSM way IDs so personal data survives OSM map updates.
"""
from __future__ import annotations

import os
import sqlite3

PERSONAL_SCHEMA_VERSION = 1
USER_DB_FILENAME = "map_user.sqlite"


def default_user_db_path(ev_dir: str | None = None) -> str:
  env = os.environ.get("EV_MAP_USER_DB")
  if env:
    return env
  if ev_dir:
    return os.path.join(ev_dir, USER_DB_FILENAME)
  base = os.environ.get("EV_DATA_DIR")
  if not base:
    if os.path.isdir("/data/media/0"):
      base = "/data/media/0/ev"
    else:
      base = os.path.join(os.path.expanduser("~"), ".comma", "media", "0", "ev")
  return os.path.join(base, USER_DB_FILENAME)


def open_user_db(path: str) -> sqlite3.Connection:
  os.makedirs(os.path.dirname(os.path.abspath(path)) or ".", exist_ok=True)
  con = sqlite3.connect(path, check_same_thread=False)
  con.execute("PRAGMA journal_mode=WAL")
  con.execute("PRAGMA synchronous=FULL")
  ensure_schema(con)
  return con


def ensure_schema(con: sqlite3.Connection) -> None:
  con.executescript("""
    CREATE TABLE IF NOT EXISTS meta (
      key TEXT PRIMARY KEY,
      value TEXT NOT NULL
    );

    CREATE TABLE IF NOT EXISTS speed_overrides (
      id INTEGER PRIMARY KEY AUTOINCREMENT,
      entry_key TEXT UNIQUE NOT NULL,
      way_id INTEGER,
      lat REAL NOT NULL,
      lon REAL NOT NULL,
      heading REAL NOT NULL DEFAULT 0.0,
      mph INTEGER NOT NULL,
      metric INTEGER NOT NULL DEFAULT 0,
      source TEXT NOT NULL DEFAULT 'manual',
      raw_json TEXT NOT NULL,
      updated_at REAL NOT NULL DEFAULT 0.0
    );
    CREATE INDEX IF NOT EXISTS idx_speed_overrides_way ON speed_overrides(way_id);
    CREATE INDEX IF NOT EXISTS idx_speed_overrides_geo ON speed_overrides(lat, lon);

    CREATE TABLE IF NOT EXISTS tesla_learned (
      way_id INTEGER NOT NULL,
      bin_idx INTEGER NOT NULL,
      lat REAL,
      lon REAL,
      heading REAL,
      limit_val INTEGER NOT NULL,
      osm_val INTEGER NOT NULL,
      metric INTEGER NOT NULL DEFAULT 0,
      passes INTEGER NOT NULL DEFAULT 1,
      drives INTEGER NOT NULL DEFAULT 1,
      active INTEGER NOT NULL DEFAULT 0,
      first_ts INTEGER NOT NULL DEFAULT 0,
      last_ts INTEGER NOT NULL DEFAULT 0,
      drive_id TEXT NOT NULL DEFAULT '',
      PRIMARY KEY (way_id, bin_idx)
    );
    CREATE INDEX IF NOT EXISTS idx_tesla_learned_geo ON tesla_learned(lat, lon);

    CREATE TABLE IF NOT EXISTS learned_controls (
      id INTEGER PRIMARY KEY AUTOINCREMENT,
      kind INTEGER NOT NULL,
      lat REAL NOT NULL,
      lon REAL NOT NULL,
      heading REAL NOT NULL,
      stop_line_lat REAL,
      stop_line_lon REAL,
      status TEXT NOT NULL DEFAULT 'pending',
      source INTEGER NOT NULL DEFAULT 2,
      hits INTEGER NOT NULL DEFAULT 1,
      drives_json TEXT NOT NULL DEFAULT '[]',
      road_name TEXT NOT NULL DEFAULT '',
      thumb_path TEXT NOT NULL DEFAULT '',
      score REAL NOT NULL DEFAULT 0.0,
      last_t REAL NOT NULL DEFAULT 0.0
    );
    CREATE INDEX IF NOT EXISTS idx_learned_controls_geo ON learned_controls(kind, status, lat, lon);

    CREATE TABLE IF NOT EXISTS tombstones (
      id INTEGER PRIMARY KEY AUTOINCREMENT,
      entity_type TEXT NOT NULL,
      entity_key TEXT NOT NULL,
      lat REAL,
      lon REAL,
      heading REAL,
      deleted_at REAL NOT NULL,
      reason TEXT NOT NULL DEFAULT 'user',
      UNIQUE(entity_type, entity_key)
    );
    CREATE INDEX IF NOT EXISTS idx_tombstones_geo ON tombstones(entity_type, lat, lon);
  """)
  cols = {r[1] for r in con.execute("PRAGMA table_info(tesla_learned)")}
  if "section_json" not in cols:
    try:
      con.execute("ALTER TABLE tesla_learned ADD COLUMN section_json TEXT")
    except sqlite3.OperationalError as e:
      # Another connection may have upgraded the same database at the same time.
      if "duplicate column name" not in str(e):
        raise
  con.execute(
    "INSERT OR REPLACE INTO meta(key, value) VALUES ('schema_version', ?)",
    (str(PERSONAL_SCHEMA_VERSION),),
  )
