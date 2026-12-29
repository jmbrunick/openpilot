"""Schema v6 tiled control layer (stop signs and traffic signals) for speed_limits.sqlite.

Stores stop signs (KIND_STOP=1) and traffic signals (KIND_SIGNAL=2) inside
0.25-degree area tiles in the `control_tiles` table, using varint-zigzag + zlib
delta encoding (~4 bytes per record) so a full US pack adds only a few MB.

OpenStreetMap data is ODbL: (c) OpenStreetMap contributors.
"""
from __future__ import annotations

import math
import sqlite3
import struct
import zlib
from typing import NamedTuple

SCHEMA_VERSION = 6
TILE_DEG = 0.25
TILE_MAGIC = b"EVT1"
SCALE = 1e5
TABLE = "control_tiles"

KIND_STOP = 1
KIND_SIGNAL = 2

FLAG_ALL_WAY = 1       # stop=all / all-way stop
FLAG_JUNCTION = 2      # OSM node was the junction itself: stop line placed back along approach
FLAG_DIRECTED = 4      # direction=forward/backward (or oneway) fixed the approach
FLAG_HAS_STOP_LINE = 8 # explicit stop line offset derived


class ControlRecord(NamedTuple):
  lat: float
  lon: float
  bearing: float   # deg, direction a car on this approach drives (0=N, 90=E)
  flags: int = 0
  kind: int = KIND_STOP


def tile_of(lat: float, lon: float) -> tuple[int, int]:
  return math.floor(lat / TILE_DEG), math.floor(lon / TILE_DEG)


def _uvarint(n: int, out: bytearray) -> None:
  while True:
    b = n & 0x7F
    n >>= 7
    if n:
      out.append(b | 0x80)
    else:
      out.append(b)
      return


def _zz(n: int) -> int:
  return (n << 1) ^ (n >> 63)


def _unzz(n: int) -> int:
  return (n >> 1) ^ -(n & 1)


def encode_tile_records(records: list[ControlRecord]) -> bytes:
  """Encode records for one tile into a compact zlib-compressed varint blob."""
  if not records:
    return b""
  recs = sorted({
    (
      round(r.lat * SCALE),
      round(r.lon * SCALE),
      int(round((r.bearing % 360.0) / 360.0 * 256.0)) % 256,
      int(r.flags) & 0xFF,
    )
    for r in records
  })
  body = bytearray()
  plat = plon = 0
  for la, lo, b, f in recs:
    _uvarint(_zz(la - plat), body)
    _uvarint(_zz(lo - plon), body)
    body.append(b)
    body.append(f)
    plat, plon = la, lo
  return TILE_MAGIC + struct.pack("<I", len(recs)) + zlib.compress(bytes(body), 9)


def decode_tile_records(blob: bytes, kind: int) -> list[ControlRecord]:
  """Decode a tile blob back into ControlRecord entries."""
  if not blob:
    return []
  if len(blob) < 8 or blob[:4] != TILE_MAGIC:
    raise ValueError("Invalid control tile header")
  (count,) = struct.unpack("<I", blob[4:8])
  if count == 0:
    return []
  raw = zlib.decompress(blob[8:])
  out: list[ControlRecord] = []
  idx, n = 0, len(raw)
  lat = lon = 0
  for _ in range(count):
    vals = []
    for _k in range(2):
      v = shift = 0
      while idx < n:
        b = raw[idx]
        idx += 1
        v |= (b & 0x7F) << shift
        if not (b & 0x80):
          break
        shift += 7
      vals.append(_unzz(v))
    lat += vals[0]
    lon += vals[1]
    brg = raw[idx] * (360.0 / 256.0)
    flags = raw[idx + 1]
    idx += 2
    out.append(ControlRecord(lat / SCALE, lon / SCALE, brg, flags, kind))
  return out


def ensure_control_tiles_table(con: sqlite3.Connection) -> None:
  con.executescript(f"""
    CREATE TABLE IF NOT EXISTS {TABLE} (
      tile_lat INTEGER NOT NULL,
      tile_lon INTEGER NOT NULL,
      stops_blob BLOB NOT NULL,
      signals_blob BLOB NOT NULL,
      stop_count INTEGER NOT NULL DEFAULT 0,
      signal_count INTEGER NOT NULL DEFAULT 0,
      PRIMARY KEY (tile_lat, tile_lon)
    );
  """)


def has_control_tiles_table(con: sqlite3.Connection) -> bool:
  row = con.execute("SELECT 1 FROM sqlite_master WHERE type='table' AND name=?", (TABLE,)).fetchone()
  return row is not None


def write_control_tiles(
  con: sqlite3.Connection,
  stops: list[ControlRecord],
  signals: list[ControlRecord],
  *,
  replace: bool = True,
) -> tuple[int, int, int]:
  """Group stops & signals into 0.25-deg tiles and write them to SQLite.

  Returns (tile_count, stop_count, signal_count).
  """
  ensure_control_tiles_table(con)
  if replace:
    con.execute(f"DELETE FROM {TABLE}")

  by_tile: dict[tuple[int, int], tuple[list[ControlRecord], list[ControlRecord]]] = {}
  for s in stops:
    tk = tile_of(s.lat, s.lon)
    by_tile.setdefault(tk, ([], []))[0].append(s)
  for g in signals:
    tk = tile_of(g.lat, g.lon)
    by_tile.setdefault(tk, ([], []))[1].append(g)

  total_stops = 0
  total_signals = 0
  rows = []
  for (tlat, tlon), (st_list, sg_list) in sorted(by_tile.items()):
    st_blob = encode_tile_records(st_list)
    sg_blob = encode_tile_records(sg_list)
    st_n = struct.unpack("<I", st_blob[4:8])[0] if st_blob else 0
    sg_n = struct.unpack("<I", sg_blob[4:8])[0] if sg_blob else 0
    total_stops += st_n
    total_signals += sg_n
    rows.append((tlat, tlon, st_blob, sg_blob, st_n, sg_n))

  con.executemany(
    f"INSERT OR REPLACE INTO {TABLE}(tile_lat, tile_lon, stops_blob, signals_blob, stop_count, signal_count) VALUES (?, ?, ?, ?, ?, ?)",
    rows,
  )

  # Update meta table if present
  has_meta = con.execute("SELECT 1 FROM sqlite_master WHERE type='table' AND name='meta'").fetchone() is not None
  if has_meta:
    con.executemany(
      "INSERT OR REPLACE INTO meta(key, value) VALUES (?, ?)",
      [
        ("schema_version", str(SCHEMA_VERSION)),
        ("control_tile_deg", str(TILE_DEG)),
        ("control_tile_count", str(len(rows))),
        ("stop_count", str(total_stops)),
        ("signal_count", str(total_signals)),
      ],
    )

  return len(rows), total_stops, total_signals
