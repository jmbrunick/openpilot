"""Verified non-destructive migration from /data/media/0/ev/*.json into map_user.sqlite.

Old JSON files are NEVER deleted or modified by this migration.
"""
from __future__ import annotations

import datetime
import json
import os
from dataclasses import dataclass

from openpilot.selfdrive.ev.map_personal.schema import default_user_db_path
from openpilot.selfdrive.ev.map_personal.store import PersonalMapStore


@dataclass
class MigrationReport:
  db_path: str
  overrides_imported: int = 0
  tesla_imported: int = 0
  stops_imported: int = 0
  verified: bool = True
  skipped_already_done: bool = False


def _load_json_safe(path: str) -> dict | None:
  if not os.path.isfile(path):
    return None
  try:
    with open(path) as f:
      data = json.load(f)
    return data if isinstance(data, dict) else None
  except (OSError, ValueError):
    return None


def migrate_json_to_sqlite(
  *,
  ev_dir: str | None = None,
  db_path: str | None = None,
  force: bool = False,
) -> MigrationReport:
  """Copy user JSON map files into map_user.sqlite and verify row counts.

  Leaves original JSON files intact. Respects tombstones so deleted entries are
  never resurrected.
  """
  src_dir = ev_dir or os.environ.get("EV_DATA_DIR") or (
    "/data/media/0/ev" if os.path.isdir("/data/media/0") else os.path.join(os.path.expanduser("~"), ".comma", "media", "0", "ev")
  )
  target = db_path or default_user_db_path(src_dir)
  store = PersonalMapStore(target)
  report = MigrationReport(db_path=target)

  try:
    if not force:
      row = store._con.execute("SELECT value FROM meta WHERE key='migrated_from_json'").fetchone()
      if row is not None and row[0] == "1":
        report.skipped_already_done = True
        return report

    # 1. map_speed_overrides.json
    ov_data = _load_json_safe(os.path.join(src_dir, "map_speed_overrides.json"))
    if ov_data:
      for e in ov_data.get("overrides", []):
        if not isinstance(e, dict):
          continue
        lat = e.get("sign_lat", e.get("lat"))
        lon = e.get("sign_lon", e.get("lon"))
        mph = e.get("mph")
        if lat is None or lon is None or mph is None:
          continue
        ok = store.upsert_speed_override(
          way_id=int(e["way_id"]) if e.get("way_id") is not None else None,
          lat=float(lat),
          lon=float(lon),
          heading=float(e.get("bearing", e.get("heading", 0.0))),
          mph=int(mph),
          raw=e,
          metric=bool(e.get("unit") == "kph" or e.get("metric")),
          source=str(e.get("source", "migrated")),
          updated_at=float(e.get("ts", e.get("updated_at", 0.0))),
          respect_tombstone=True,
        )
        if ok:
          report.overrides_imported += 1

    # 2. tesla_learned_limits.json
    from openpilot.selfdrive.ev.map_personal.sync import learned_geo
    tl_data = _load_json_safe(os.path.join(src_dir, "tesla_learned_limits.json"))
    if tl_data:
      for r in tl_data.get("rows", []):
        if not isinstance(r, list) or len(r) < 10:
          continue
        try:
          ok = store.upsert_tesla_learned(
            way_id=int(r[0]),
            bin_idx=int(r[1]),
            limit_val=int(r[2]),
            osm_val=int(r[3]),
            passes=int(r[4]),
            first_ts=int(r[5]),
            last_ts=int(r[6]),
            drive_id=str(r[7]),
            active=int(r[8]),
            drives=int(r[9]),
            metric=bool(len(r) > 10 and int(r[10]) == 1),
            lat=learned_geo(r)[0],
            lon=learned_geo(r)[1],
            heading=learned_geo(r)[2],
            respect_tombstone=True,
          )
          if ok:
            report.tesla_imported += 1
        except (TypeError, ValueError):
          continue

    # 3. stop_signs_learned.json
    st_data = _load_json_safe(os.path.join(src_dir, "stop_signs_learned.json"))
    if st_data:
      for item in st_data.get("stops", []):
        if not isinstance(item, dict):
          continue
        try:
          if store.import_stop_row(item):
            report.stops_imported += 1
        except (KeyError, TypeError, ValueError):
          continue

    counts = store.counts()
    report.verified = (
      counts["speed_overrides"] >= report.overrides_imported
      and counts["tesla_learned"] >= report.tesla_imported
      and counts["learned_controls"] >= report.stops_imported
    )
    if report.verified:
      now_iso = datetime.datetime.now(datetime.UTC).strftime("%Y-%m-%dT%H:%M:%SZ")
      store._con.executemany(
        "INSERT OR REPLACE INTO meta(key, value) VALUES (?, ?)",
        [
          ("migrated_from_json", "1"),
          ("migrated_at", now_iso),
        ],
      )
      store._con.commit()
  finally:
    store.close()

  return report
