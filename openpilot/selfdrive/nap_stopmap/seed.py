"""Stop-sign seed: OSM highway=stop approaches, packed per state (data/stops_<st>.bin).

One record per approach a stop applies to: the stop line position, the bearing a car
on that approach drives, and flags. Built off the car by scripts/nap/build_stop_seed.py
(pyosmium); read here with the standard library only.

Format: b"NSS1", uint32 count, int32 x4 bounding box (min lat, min lon, max lat, max lon, 1e-5 deg)
so the car only decodes the files around it, then zlib of varint-zigzag deltas over records sorted by
(lat, lon): dlat, dlon (1e-5 deg, ~1.1 m), bearing (uint8, 360/256 deg), flags (uint8).

OpenStreetMap data is ODbL: (c) OpenStreetMap contributors.
"""
from __future__ import annotations

import os
import struct
import zlib
from typing import NamedTuple

MAGIC = b"NSS1"
SCALE = 1e5
DATA_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data")

FLAG_ALL_WAY = 1      # stop=all / all-way stop
FLAG_JUNCTION = 2     # the OSM node was the junction itself: line placed back along the approach
FLAG_DIRECTED = 4     # direction=forward/backward (or a oneway) fixed the approach


class Approach(NamedTuple):
  lat: float
  lon: float
  bearing: float      # deg, the direction a car on this approach drives (0 = north, 90 = east)
  flags: int = 0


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


def encode(approaches: list[Approach]) -> bytes:
  recs = sorted({(round(a.lat * SCALE), round(a.lon * SCALE), int(round(a.bearing / 360.0 * 256)) % 256, int(a.flags) & 0xFF)
                 for a in approaches})
  body = bytearray()
  plat = plon = 0
  for la, lo, b, f in recs:
    _uvarint(_zz(la - plat), body)
    _uvarint(_zz(lo - plon), body)
    body.append(b)
    body.append(f)
    plat, plon = la, lo
  bbox = (min(r[0] for r in recs), min(r[1] for r in recs), max(r[0] for r in recs), max(r[1] for r in recs)) if recs else (0, 0, 0, 0)
  return MAGIC + struct.pack("<I4i", len(recs), *bbox) + zlib.compress(bytes(body), 9)


def read_bbox(path: str) -> tuple[float, float, float, float] | None:
  """(min lat, min lon, max lat, max lon) of a seed file without decoding it."""
  try:
    with open(path, "rb") as f:
      head = f.read(24)
  except OSError:
    return None
  if len(head) < 24 or head[:4] != MAGIC:
    return None
  vals = struct.unpack("<4i", head[8:24])
  return (vals[0] / SCALE, vals[1] / SCALE, vals[2] / SCALE, vals[3] / SCALE)


def decode(blob: bytes) -> list[Approach]:
  if blob[:4] != MAGIC:
    raise ValueError("not a stop seed")
  (n,) = struct.unpack("<I", blob[4:8])
  body = zlib.decompress(blob[24:])
  out: list[Approach] = []
  i = 0
  la = lo = 0
  for _ in range(n):
    vals = []
    for _k in range(2):
      shift = val = 0
      while True:
        b = body[i]
        i += 1
        val |= (b & 0x7F) << shift
        shift += 7
        if not b & 0x80:
          break
      vals.append(_unzz(val))
    la += vals[0]
    lo += vals[1]
    out.append(Approach(la / SCALE, lo / SCALE, body[i] * 360.0 / 256.0, body[i + 1]))
    i += 2
  return out


def seed_files(data_dir: str = DATA_DIR) -> list[str]:
  try:
    names = sorted(n for n in os.listdir(data_dir) if n.startswith("stops_") and n.endswith(".bin"))
  except OSError:
    return []
  return [os.path.join(data_dir, n) for n in names]


def load_file(path: str) -> list[Approach]:
  try:
    with open(path, "rb") as f:
      return decode(f.read())
  except (OSError, ValueError, zlib.error, struct.error, IndexError):
    return []


def load_seed(data_dir: str = DATA_DIR) -> list[Approach]:
  out: list[Approach] = []
  for p in seed_files(data_dir):
    out.extend(load_file(p))
  return out
