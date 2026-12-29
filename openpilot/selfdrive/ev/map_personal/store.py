"""PersonalMapStore: SQLite-backed personal speed overrides, learned Tesla limits,
learned stops/signals, and deletion tombstones.
"""
from __future__ import annotations

import json
import math
import time
from dataclasses import dataclass
from typing import Any

from openpilot.selfdrive.ev.map_bundle import (
  KIND_STOP,
  ControlHit,
  angle_diff,
  local_xy,
)
from openpilot.selfdrive.ev.map_personal.schema import default_user_db_path, open_user_db

SPATIAL_MATCH_M = 40.0
SPATIAL_HEADING_DEG = 45.0
CONTROL_MERGE_M = 25.0
CONTROL_MERGE_DEG = 40.0
EARTH_R_M = 6371000.0


def _deg_pad(lat: float, dist_m: float) -> tuple[float, float]:
  dlat = math.degrees(dist_m / EARTH_R_M)
  dlon = dlat / max(math.cos(math.radians(lat)), 1e-6)
  return dlat, dlon


def override_key(way_id: int | None, lat: float, lon: float, heading: float, mph: int) -> str:
  return f"{way_id or 0}:{round(lat, 5)}:{round(lon, 5)}:{int(round(heading % 360.0))}:{int(mph)}"


def control_key(kind: int, lat: float, lon: float, heading: float) -> str:
  return f"{int(kind)}:{round(lat, 4)}:{round(lon, 4)}:{int(round((heading % 360.0) / 10.0) * 10)}"


@dataclass
class LearnedControlRow:
  id: int
  kind: int
  lat: float
  lon: float
  heading: float
  stop_line_lat: float | None
  stop_line_lon: float | None
  status: str
  source: int
  hits: int
  drives: list[str]
  road_name: str
  thumb_path: str
  score: float
  last_t: float


class PersonalMapStore:
  def __init__(self, db_path: str | None = None) -> None:
    self.db_path = db_path or default_user_db_path()
    self._con = open_user_db(self.db_path)
    self._closed = False

  def close(self) -> None:
    if not self._closed:
      self._con.close()
      self._closed = True

  # ---- tombstones ----
  def record_tombstone(
    self,
    entity_type: str,
    entity_key: str,
    *,
    lat: float | None = None,
    lon: float | None = None,
    heading: float | None = None,
    reason: str = "user",
    now: float | None = None,
  ) -> None:
    ts = time.time() if now is None else float(now)  # noqa: TID251
    self._con.execute(
      """INSERT OR REPLACE INTO tombstones
         (entity_type, entity_key, lat, lon, heading, deleted_at, reason)
         VALUES (?, ?, ?, ?, ?, ?, ?)""",
      (entity_type, entity_key, lat, lon, heading, ts, reason),
    )
    self._con.commit()

  def is_tombstoned(
    self,
    entity_type: str,
    entity_key: str | None = None,
    *,
    lat: float | None = None,
    lon: float | None = None,
    heading: float | None = None,
    radius_m: float = CONTROL_MERGE_M,
    heading_tol_deg: float = CONTROL_MERGE_DEG,
  ) -> bool:
    if entity_key is not None:
      row = self._con.execute(
        "SELECT 1 FROM tombstones WHERE entity_type=? AND entity_key=?",
        (entity_type, entity_key),
      ).fetchone()
      if row is not None:
        return True
    if lat is not None and lon is not None:
      dlat, dlon = _deg_pad(lat, radius_m)
      rows = self._con.execute(
        "SELECT lat, lon, heading FROM tombstones WHERE entity_type=? AND lat BETWEEN ? AND ? AND lon BETWEEN ? AND ?",
        (entity_type, lat - dlat, lat + dlat, lon - dlon, lon + dlon),
      ).fetchall()
      for rlat, rlon, rh in rows:
        if heading is not None and rh is not None and angle_diff(rh, heading) > heading_tol_deg:
          continue
        f, r = local_xy(lat, lon, heading or 0.0, rlat, rlon)
        if math.hypot(f, r) <= radius_m:
          return True
    return False

  # ---- speed overrides ----
  def upsert_speed_override(
    self,
    *,
    way_id: int | None,
    lat: float,
    lon: float,
    heading: float,
    mph: int,
    raw: dict[str, Any],
    metric: bool = False,
    source: str = "manual",
    updated_at: float | None = None,
    respect_tombstone: bool = True,
  ) -> bool:
    key = override_key(way_id, lat, lon, heading, mph)
    if respect_tombstone and self.is_tombstoned("speed_override", key, lat=lat, lon=lon, heading=heading, radius_m=20.0):
      return False
    ts = time.time() if updated_at is None else float(updated_at)  # noqa: TID251
    self._con.execute(
      """INSERT OR REPLACE INTO speed_overrides
         (entry_key, way_id, lat, lon, heading, mph, metric, source, raw_json, updated_at)
         VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?)""",
      (key, way_id, float(lat), float(lon), float(heading % 360.0), int(mph), int(bool(metric)), source, json.dumps(raw, separators=(",", ":")), ts),
    )
    self._con.commit()
    return True

  def delete_speed_override(self, entry_key: str, *, reason: str = "user") -> bool:
    row = self._con.execute(
      "SELECT lat, lon, heading FROM speed_overrides WHERE entry_key=?",
      (entry_key,),
    ).fetchone()
    if row is None:
      return False
    self._con.execute("DELETE FROM speed_overrides WHERE entry_key=?", (entry_key,))
    self.record_tombstone("speed_override", entry_key, lat=row[0], lon=row[1], heading=row[2], reason=reason)
    return True

  def speed_override_rows(self) -> list[dict[str, Any]]:
    """Every stored override row exactly as written to map_speed_overrides.json (raw_json),
    in stored order, so the live sign rules can be applied unchanged."""
    rows = self._con.execute(
      "SELECT raw_json, way_id, lat, lon, heading, mph, source FROM speed_overrides ORDER BY updated_at, id"
    ).fetchall()
    out: list[dict[str, Any]] = []
    for raw_json, way_id, lat, lon, heading, mph, source in rows:
      try:
        e = json.loads(raw_json)
      except (TypeError, ValueError):
        continue
      if not isinstance(e, dict):
        continue
      e = dict(e)
      # Fill keying fields from the columns when the raw row lacks them.
      for k, v in (("way_id", way_id), ("lat", lat), ("lon", lon), ("heading", heading), ("mph", mph)):
        if e.get(k) is None and v is not None:
          e[k] = v
      if "heading" not in e and e.get("bearing") is not None:
        e["heading"] = e["bearing"]
      e.setdefault("source", source)
      out.append(e)
    return out

  def speed_overrides_view(self, db=None):
    """A SpeedOverrides holding these rows, using the live matching code (no file I/O)."""
    from openpilot.selfdrive.mapd.speed_overrides import SpeedOverrides, is_current, is_legacy
    so = SpeedOverrides.__new__(SpeedOverrides)
    so.path = ""
    rows = self.speed_override_rows()
    so.rows = rows
    so.entries = [e for e in rows if is_current(e)]
    so.legacy = [e for e in rows if is_legacy(e)]
    so._mtime = None
    so.last_seq = None
    so.pending = None
    so.pending_t = 0.0
    so._corrupt_unrecoverable = False
    if db is not None:
      so.fix_starts(db)
    return so

  def find_speed_override(
    self,
    way_id: int | None,
    lat: float,
    lon: float,
    heading: float,
    *,
    coords=None,
    db=None,
    spatial_radius_m: float = SPATIAL_MATCH_M,
  ) -> dict[str, Any] | None:
    """Same result as mapd/speed_overrides.py SpeedOverrides.find on the same rows:
    both-direction sign sections from the sign onward, never behind the sign, chains,
    directional stalk rows, and resume rows ranked below signs and overrides."""
    del spatial_radius_m
    if way_id is None:
      return None
    if coords is None and db is not None and hasattr(db, "way_coords"):
      coords = db.way_coords(int(way_id))
    so = self.speed_overrides_view(db)
    e = so.find(int(way_id), heading, lat, lon, coords, db=db)
    if e is None:
      return None
    from openpilot.selfdrive.nap import speed_units
    return {"mph": int(e["mph"]), "metric": bool(speed_units.record_is_kph(e)),
            "match": "sign_rules", "source": e.get("source"), "raw": e}

  # ---- tesla learned ----
  def upsert_tesla_learned(
    self,
    *,
    way_id: int,
    bin_idx: int,
    limit_val: int,
    osm_val: int,
    metric: bool = False,
    passes: int = 1,
    drives: int = 1,
    active: int = 0,
    first_ts: int = 0,
    last_ts: int = 0,
    drive_id: str = "",
    lat: float | None = None,
    lon: float | None = None,
    heading: float | None = None,
    respect_tombstone: bool = True,
  ) -> bool:
    key = f"{int(way_id)}:{int(bin_idx)}"
    if respect_tombstone and self.is_tombstoned("tesla_learned", key, lat=lat, lon=lon, heading=heading):
      return False
    self._con.execute(
      """INSERT OR REPLACE INTO tesla_learned
         (way_id, bin_idx, lat, lon, heading, limit_val, osm_val, metric, passes, drives, active, first_ts, last_ts, drive_id)
         VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)""",
      (int(way_id), int(bin_idx), lat, lon, heading, int(limit_val), int(osm_val), int(bool(metric)),
       int(passes), int(drives), int(active), int(first_ts), int(last_ts), str(drive_id)),
    )
    self._con.commit()
    return True

  def find_tesla_learned(
    self,
    way_id: int | None,
    bin_idx: int | None,
    lat: float | None = None,
    lon: float | None = None,
    heading: float | None = None,
  ) -> dict[str, Any] | None:
    if way_id is not None and bin_idx is not None:
      row = self._con.execute(
        "SELECT limit_val, metric, active FROM tesla_learned WHERE way_id=? AND bin_idx=? AND active=1",
        (int(way_id), int(bin_idx)),
      ).fetchone()
      if row is not None:
        return {"limit_val": row[0], "metric": bool(row[1]), "match": "way_id"}
    if lat is not None and lon is not None:
      dlat, dlon = _deg_pad(lat, SPATIAL_MATCH_M)
      rows = self._con.execute(
        """SELECT lat, lon, heading, limit_val, metric FROM tesla_learned
           WHERE active=1 AND lat BETWEEN ? AND ? AND lon BETWEEN ? AND ? ORDER BY last_ts DESC""",
        (lat - dlat, lat + dlat, lon - dlon, lon + dlon),
      ).fetchall()
      for rlat, rlon, rh, limit_val, metric in rows:
        if heading is not None and rh is not None and angle_diff(rh, heading) > SPATIAL_HEADING_DEG:
          continue
        f, r = local_xy(lat, lon, heading or 0.0, rlat, rlon)
        if math.hypot(f, r) <= SPATIAL_MATCH_M:
          return {"limit_val": limit_val, "metric": bool(metric), "match": "spatial"}
    return None

  # ---- learned controls (stops & signals) ----
  def upsert_learned_control(
    self,
    *,
    kind: int,
    lat: float,
    lon: float,
    heading: float,
    drive: str,
    status: str = "pending",
    source: int = 2,
    stop_line_lat: float | None = None,
    stop_line_lon: float | None = None,
    road_name: str = "",
    thumb_path: str = "",
    score: float = 0.0,
    now: float | None = None,
    auto_promote_passes: int = 2,
    respect_tombstone: bool = True,
  ) -> LearnedControlRow | None:
    """Insert or merge a learned stop/signal within 25 m and 40 deg.

    A first pass is saved as 'pending' and automatically promoted to 'active'
    once a second agreeing drive/pass confirms it (or when explicitly approved).
    """
    h = float(heading % 360.0)
    ck = control_key(kind, lat, lon, h)
    if respect_tombstone and self.is_tombstoned("learned_control", ck, lat=lat, lon=lon, heading=h):
      return None

    ts = time.time() if now is None else float(now)  # noqa: TID251
    dlat, dlon = _deg_pad(lat, CONTROL_MERGE_M)
    cands = self._con.execute(
      """SELECT id, lat, lon, heading, stop_line_lat, stop_line_lon, status, source, hits, drives_json,
                road_name, thumb_path, score, last_t
         FROM learned_controls WHERE kind=? AND lat BETWEEN ? AND ? AND lon BETWEEN ? AND ?""",
      (int(kind), lat - dlat, lat + dlat, lon - dlon, lon + dlon),
    ).fetchall()

    best = None
    best_d = CONTROL_MERGE_M
    for row in cands:
      if angle_diff(row[3], h) > CONTROL_MERGE_DEG:
        continue
      f, r = local_xy(lat, lon, h, row[1], row[2])
      d = math.hypot(f, r)
      if d < best_d:
        best_d = d
        best = row

    if best is None:
      drives = [drive] if drive else []
      st = "active" if (status == "active" or (auto_promote_passes <= 1)) else "pending"
      cur = self._con.execute(
        """INSERT INTO learned_controls
           (kind, lat, lon, heading, stop_line_lat, stop_line_lon, status, source, hits, drives_json,
            road_name, thumb_path, score, last_t)
           VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)""",
        (int(kind), float(lat), float(lon), h, stop_line_lat, stop_line_lon, st, int(source), 1,
         json.dumps(drives), road_name, thumb_path, float(score), ts),
      )
      self._con.commit()
      return LearnedControlRow(
        int(cur.lastrowid or 0), int(kind), float(lat), float(lon), h,
        stop_line_lat, stop_line_lon, st, int(source), 1, drives, road_name, thumb_path, float(score), ts,
      )

    cid = int(best[0])
    old_hits = int(best[8])
    drives = json.loads(best[9]) if best[9] else []
    new_drive = bool(drive and drive not in drives)
    if new_drive:
      drives.append(drive)
      drives = drives[-16:]
    hits = old_hits + 1
    # Weighted update toward better-scoring or newer sighting
    w = 1.0 / hits
    new_lat = best[1] + (lat - best[1]) * w
    new_lon = best[2] + (lon - best[2]) * w
    new_status = best[6]
    if status == "active" or len(drives) >= auto_promote_passes:
      new_status = "active"
    new_sl_lat = stop_line_lat if stop_line_lat is not None else best[4]
    new_sl_lon = stop_line_lon if stop_line_lon is not None else best[5]
    new_road = road_name or best[10]
    new_thumb = thumb_path or best[11]
    new_score = max(float(best[12]), float(score))

    self._con.execute(
      """UPDATE learned_controls SET lat=?, lon=?, stop_line_lat=?, stop_line_lon=?, status=?, hits=?,
         drives_json=?, road_name=?, thumb_path=?, score=?, last_t=? WHERE id=?""",
      (new_lat, new_lon, new_sl_lat, new_sl_lon, new_status, hits, json.dumps(drives), new_road, new_thumb, new_score, ts, cid),
    )
    self._con.commit()
    return LearnedControlRow(
      cid, int(kind), new_lat, new_lon, float(best[3]),
      new_sl_lat, new_sl_lon, new_status, int(best[7]), hits, drives, new_road, new_thumb, new_score, ts,
    )

  def approve_learned_control(self, control_id: int) -> bool:
    cur = self._con.execute("UPDATE learned_controls SET status='active' WHERE id=?", (int(control_id),))
    self._con.commit()
    return cur.rowcount > 0

  def delete_learned_control(self, control_id: int, *, reason: str = "user") -> bool:
    row = self._con.execute(
      "SELECT kind, lat, lon, heading FROM learned_controls WHERE id=?",
      (int(control_id),),
    ).fetchone()
    if row is None:
      return False
    self._con.execute("DELETE FROM learned_controls WHERE id=?", (int(control_id),))
    ck = control_key(row[0], row[1], row[2], row[3])
    self.record_tombstone("learned_control", ck, lat=row[1], lon=row[2], heading=row[3], reason=reason)
    return True

  def list_learned_controls(self, *, status: str | None = None) -> list[LearnedControlRow]:
    if status:
      rows = self._con.execute(
        """SELECT id, kind, lat, lon, heading, stop_line_lat, stop_line_lon, status, source, hits, drives_json,
                  road_name, thumb_path, score, last_t
           FROM learned_controls WHERE status=? ORDER BY last_t DESC""",
        (status,),
      ).fetchall()
    else:
      rows = self._con.execute(
        """SELECT id, kind, lat, lon, heading, stop_line_lat, stop_line_lon, status, source, hits, drives_json,
                  road_name, thumb_path, score, last_t
           FROM learned_controls ORDER BY last_t DESC""",
      ).fetchall()
    return [
      LearnedControlRow(
        r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7], r[8], r[9],
        json.loads(r[10]) if r[10] else [], r[11], r[12], r[13], r[14],
      )
      for r in rows
    ]

  def controls_ahead(
    self,
    lat: float,
    lon: float,
    bearing_deg: float,
    *,
    kind: int | None = None,
    active_only: bool = True,
    max_dist_m: float = 600.0,
    max_bearing_deg: float = 40.0,
    max_lat_m: float = 30.0,
    min_forward_m: float = -5.0,
  ) -> list[ControlHit]:
    dlat, dlon = _deg_pad(lat, max_dist_m)
    sql = """SELECT kind, lat, lon, heading, stop_line_lat, stop_line_lon FROM learned_controls
             WHERE lat BETWEEN ? AND ? AND lon BETWEEN ? AND ?"""
    params: list[Any] = [lat - dlat, lat + dlat, lon - dlon, lon + dlon]
    if kind is not None:
      sql += " AND kind=?"
      params.append(int(kind))
    if active_only:
      sql += " AND status='active'"

    hits: list[ControlHit] = []
    for r_kind, r_lat, r_lon, r_h, sl_lat, sl_lon in self._con.execute(sql, params).fetchall():
      if angle_diff(r_h, bearing_deg) > max_bearing_deg:
        continue
      use_lat = sl_lat if sl_lat is not None else r_lat
      use_lon = sl_lon if sl_lon is not None else r_lon
      fwd, right = local_xy(lat, lon, bearing_deg, use_lat, use_lon)
      if min_forward_m <= fwd <= max_dist_m and abs(right) <= max_lat_m:
        hits.append(ControlHit(use_lat, use_lon, r_h, 0, int(r_kind), fwd, right, "personal"))
    hits.sort(key=lambda x: x.forward_m)
    return hits

  def counts(self) -> dict[str, int]:
    return {
      "speed_overrides": self._con.execute("SELECT COUNT(*) FROM speed_overrides").fetchone()[0],
      "tesla_learned": self._con.execute("SELECT COUNT(*) FROM tesla_learned").fetchone()[0],
      "learned_controls": self._con.execute("SELECT COUNT(*) FROM learned_controls").fetchone()[0],
      "tombstones": self._con.execute("SELECT COUNT(*) FROM tombstones").fetchone()[0],
    }

  def import_stop_row(self, item: dict[str, Any]) -> bool:
    """Import a legacy stop_signs_learned.json row into learned_controls (respecting tombstones)."""
    lat = float(item["lat"])
    lon = float(item["lon"])
    brg = float(item.get("brg", 0.0))
    kind_src = int(item.get("kind", 2))
    hits = int(item.get("hits", 1))
    drives = list(item.get("drives", []))
    last_t = float(item.get("last_t", 0.0))
    status = "active" if (kind_src == 2 and hits >= 1) else "pending"
    ck = control_key(KIND_STOP, lat, lon, brg)
    if self.is_tombstoned("learned_control", ck, lat=lat, lon=lon, heading=brg):
      return False
    res = self.upsert_learned_control(
      kind=KIND_STOP, lat=lat, lon=lon, heading=brg,
      drive=str(drives[-1]) if drives else "migrated",
      status=status, source=kind_src, now=last_t,
      auto_promote_passes=1 if status == "active" else 2,
      respect_tombstone=True,
    )
    return res is not None
