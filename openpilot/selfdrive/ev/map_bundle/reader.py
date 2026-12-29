"""Shared map reader with LRU tile cache and fallback to bundled stops_*.bin.

Provides a single read-only entry point for speed limits (via OsmSpeedLimitDB),
rail crossings, and schema v6 tiled stop signs & traffic signals. When pointed
at a schema <= 5 SQLite database (no control_tiles table), stop lookups fall
back seamlessly to openpilot/selfdrive/nap_stopmap/data/stops_*.bin.
"""
from __future__ import annotations

import collections
import math
import os
import sqlite3
from dataclasses import dataclass

from openpilot.selfdrive.ev.map_bundle.schema import (
  KIND_SIGNAL,
  KIND_STOP,
  TABLE,
  TILE_DEG,
  ControlRecord,
  decode_tile_records,
  has_control_tiles_table,
  tile_of,
)
from openpilot.selfdrive.mapd.db_paths import default_db_path
from openpilot.selfdrive.mapd.osm_db import OsmSpeedLimitDB
from openpilot.selfdrive.mapd.rail_crossings import RailCrossing, crossings_ahead
from openpilot.selfdrive.nap_stopmap.seed import decode as decode_seed, read_bbox, seed_files

EARTH_R_M = 6371000.0
DEFAULT_TILE_CACHE_SIZE = 16
BBOX_PAD_DEG = 0.05


def _m_per_deg(lat: float) -> tuple[float, float]:
  return 111320.0, 111320.0 * math.cos(math.radians(lat))


def angle_diff(a: float, b: float) -> float:
  return abs((a - b + 180.0) % 360.0 - 180.0)


def local_xy(lat0: float, lon0: float, brg_deg: float, lat: float, lon: float) -> tuple[float, float]:
  """Return (forward_m, right_m) of (lat, lon) from (lat0, lon0) along brg_deg."""
  my, mx = _m_per_deg(lat0)
  n, e = (lat - lat0) * my, (lon - lon0) * mx
  r = math.radians(brg_deg)
  return n * math.cos(r) + e * math.sin(r), -n * math.sin(r) + e * math.cos(r)


@dataclass(frozen=True)
class ControlHit:
  lat: float
  lon: float
  bearing: float
  flags: int
  kind: int           # KIND_STOP or KIND_SIGNAL
  forward_m: float
  lateral_m: float    # signed, + = right of heading
  source: str = "bundle"  # "bundle" | "seed_fallback" | "personal"


class SharedMapReader:
  """One shared reader for speed limits, rail crossings, stops, and traffic signals."""

  def __init__(
    self,
    db_path: str | None = None,
    *,
    max_tiles: int = DEFAULT_TILE_CACHE_SIZE,
    enable_seed_fallback: bool = True,
  ) -> None:
    self.db_path = db_path or default_db_path()
    self.max_tiles = max(4, int(max_tiles))
    self.enable_seed_fallback = enable_seed_fallback

    self._osm_db: OsmSpeedLimitDB | None = None
    self._con: sqlite3.Connection | None = None
    self._has_tiles: bool | None = None
    self._tile_cache: collections.OrderedDict[tuple[int, int], tuple[list[ControlRecord], list[ControlRecord]]] = (
      collections.OrderedDict()
    )

    # Fallback bundled stops_*.bin (lazy-decoded per state bbox only when schema < 6)
    self._seed_files: list[tuple[str, tuple[float, float, float, float]]] | None = None
    self._seed_loaded: set[str] = set()
    self._seed_tiles: dict[tuple[int, int], list[ControlRecord]] = {}

  def _open_con(self) -> sqlite3.Connection | None:
    if self._con is not None:
      return self._con
    if not self.db_path or not os.path.isfile(self.db_path):
      self._has_tiles = False
      return None
    try:
      con = sqlite3.connect(f"file:{self.db_path}?mode=ro", uri=True, check_same_thread=False)
      self._con = con
      self._has_tiles = has_control_tiles_table(con)
      return con
    except sqlite3.Error:
      self._has_tiles = False
      return None

  @property
  def osm_db(self) -> OsmSpeedLimitDB:
    if self._osm_db is None:
      self._osm_db = OsmSpeedLimitDB(self.db_path)
    return self._osm_db

  @property
  def has_tiled_controls(self) -> bool:
    if self._has_tiles is None:
      self._open_con()
    return bool(self._has_tiles)

  def close(self) -> None:
    if self._con is not None:
      self._con.close()
      self._con = None
    if self._osm_db is not None:
      self._osm_db.close()
      self._osm_db = None
    self._tile_cache.clear()
    self._has_tiles = None

  def _get_db_tile(self, tlat: int, tlon: int) -> tuple[list[ControlRecord], list[ControlRecord]]:
    key = (tlat, tlon)
    cached = self._tile_cache.get(key)
    if cached is not None:
      self._tile_cache.move_to_end(key)
      return cached

    con = self._open_con()
    if con is None or not self._has_tiles:
      return [], []

    row = con.execute(
      f"SELECT stops_blob, signals_blob FROM {TABLE} WHERE tile_lat=? AND tile_lon=?",
      (tlat, tlon),
    ).fetchone()
    if row is None:
      val: tuple[list[ControlRecord], list[ControlRecord]] = ([], [])
    else:
      stops = decode_tile_records(row[0], KIND_STOP) if row[0] else []
      signals = decode_tile_records(row[1], KIND_SIGNAL) if row[1] else []
      val = (stops, signals)

    self._tile_cache[key] = val
    while len(self._tile_cache) > self.max_tiles:
      self._tile_cache.popitem(last=False)
    return val

  def _ensure_seed_loaded(self, lat: float, lon: float) -> None:
    if not self.enable_seed_fallback:
      return
    if self._seed_files is None:
      self._seed_files = []
      for p in seed_files():
        bb = read_bbox(p)
        if bb is not None:
          self._seed_files.append((p, bb))
    for p, (la0, lo0, la1, lo1) in self._seed_files:
      if p in self._seed_loaded:
        continue
      if la0 - BBOX_PAD_DEG <= lat <= la1 + BBOX_PAD_DEG and lo0 - BBOX_PAD_DEG <= lon <= lo1 + BBOX_PAD_DEG:
        self._seed_loaded.add(p)
        with open(p, 'rb') as sf:
          raw_seed = sf.read()
        for a in decode_seed(raw_seed):
          tk = tile_of(a.lat, a.lon)
          self._seed_tiles.setdefault(tk, []).append(
            ControlRecord(a.lat, a.lon, a.bearing, a.flags, KIND_STOP)
          )

  def _tiles_in_range(self, lat: float, lon: float, max_dist_m: float) -> list[tuple[int, int]]:
    dlat = math.degrees(max_dist_m / EARTH_R_M)
    dlon = dlat / max(math.cos(math.radians(lat)), 1e-6)
    tlat0, tlon0 = tile_of(lat - dlat, lon - dlon)
    tlat1, tlon1 = tile_of(lat + dlat, lon + dlon)
    out = []
    for tla in range(tlat0, tlat1 + 1):
      for tlo in range(tlon0, tlon1 + 1):
        out.append((tla, tlo))
    return out

  def controls_ahead(
    self,
    lat: float,
    lon: float,
    bearing_deg: float,
    *,
    kind: int | None = None,
    max_dist_m: float = 600.0,
    max_bearing_deg: float = 40.0,
    max_lat_m: float = 30.0,
    min_forward_m: float = -5.0,
  ) -> list[ControlHit]:
    """Return mapped stop signs and/or traffic signals ahead of (lat, lon, bearing_deg), nearest first."""
    tiles = self._tiles_in_range(lat, lon, max_dist_m)
    hits: list[ControlHit] = []

    if self.has_tiled_controls:
      for tlat, tlon in tiles:
        stops, signals = self._get_db_tile(tlat, tlon)
        buckets: list[list[ControlRecord]] = []
        if kind is None or kind == KIND_STOP:
          buckets.append(stops)
        if kind is None or kind == KIND_SIGNAL:
          buckets.append(signals)
        for recs in buckets:
          for r in recs:
            if angle_diff(r.bearing, bearing_deg) > max_bearing_deg:
              continue
            fwd, right = local_xy(lat, lon, bearing_deg, r.lat, r.lon)
            if min_forward_m <= fwd <= max_dist_m and abs(right) <= max_lat_m:
              hits.append(ControlHit(r.lat, r.lon, r.bearing, r.flags, r.kind, fwd, right, "bundle"))
    elif self.enable_seed_fallback and (kind is None or kind == KIND_STOP):
      self._ensure_seed_loaded(lat, lon)
      for tk in tiles:
        for r in self._seed_tiles.get(tk, ()):
          if angle_diff(r.bearing, bearing_deg) > max_bearing_deg:
            continue
          fwd, right = local_xy(lat, lon, bearing_deg, r.lat, r.lon)
          if min_forward_m <= fwd <= max_dist_m and abs(right) <= max_lat_m:
            hits.append(ControlHit(r.lat, r.lon, r.bearing, r.flags, KIND_STOP, fwd, right, "seed_fallback"))

    hits.sort(key=lambda h: h.forward_m)
    return hits

  def stops_ahead(
    self,
    lat: float,
    lon: float,
    bearing_deg: float,
    *,
    max_dist_m: float = 600.0,
    max_bearing_deg: float = 40.0,
    max_lat_m: float = 30.0,
  ) -> list[ControlHit]:
    return self.controls_ahead(
      lat, lon, bearing_deg, kind=KIND_STOP, max_dist_m=max_dist_m,
      max_bearing_deg=max_bearing_deg, max_lat_m=max_lat_m,
    )

  def signals_ahead(
    self,
    lat: float,
    lon: float,
    bearing_deg: float,
    *,
    max_dist_m: float = 600.0,
    max_bearing_deg: float = 40.0,
    max_lat_m: float = 30.0,
  ) -> list[ControlHit]:
    return self.controls_ahead(
      lat, lon, bearing_deg, kind=KIND_SIGNAL, max_dist_m=max_dist_m,
      max_bearing_deg=max_bearing_deg, max_lat_m=max_lat_m,
    )

  def rail_crossings_ahead(
    self,
    lat: float,
    lon: float,
    bearing_deg: float,
    *,
    horizon_m: float = 500.0,
    lateral_m: float = 30.0,
  ) -> list[RailCrossing]:
    con = self._open_con()
    if con is None:
      return []
    return crossings_ahead(con, lat, lon, bearing_deg, horizon_m=horizon_m, lateral_m=lateral_m)

  def lookup_speed(self, lat: float, lon: float, bearing_deg: float, speed_ms: float = 0.0):
    return self.osm_db.lookup(lat, lon, bearing_deg, speed_ms=speed_ms)

  def cache_stats(self) -> dict[str, int]:
    return {
      "cached_tiles": len(self._tile_cache),
      "max_tiles": self.max_tiles,
      "seed_files_loaded": len(self._seed_loaded),
      "tile_deg_hundredths": int(round(TILE_DEG * 100)),
    }
