"""Traffic-signal data for the red-light-in-path map gate. No cereal imports.

Why this file exists: the gate (gate.py) reads OSM highway=traffic_signals nodes
from the NAP overhead layer or the map pack. Neither nap-dev's map pack (tables
``meta`` and ``ways``, no signals) nor an ``overhead_us.sqlite`` (built by an
unmerged branch) was ever on the car, so every tick read mapState = unknown and
the camera ran everywhere under the speed gate. This module supplies the data:

  * seed    signals_seed.bin, shipped in git (MN, SD, ND, IA, WI, IL, IN, KY),
            written to <osm dir>/signals_seed.sqlite once per process when the
            file is missing or the seed changed. Works offline, no setup.
  * fetched <osm dir>/signals_fetched.sqlite, optional. Signals for any other
            area, from Overpass, built by the command line below.

Both are plain ``traffic_signals(lat, lon)`` tables, so gate.py reads them with
no other change. Writes are small (the seed is about 3 MB on disk), atomic
(temp file then os.replace), and never touch the map pack.

Command line (on the car, offroad, with internet):

  python -m openpilot.selfdrive.redlightpathd.signal_layer fetch            # 100 mi around the last GPS fix
  python -m openpilot.selfdrive.redlightpathd.signal_layer fetch --lat 44.9 --lon -93.2 --radius-mi 60
  python -m openpilot.selfdrive.redlightpathd.signal_layer status

OpenStreetMap data is ODbL: (c) OpenStreetMap contributors.
https://www.openstreetmap.org/copyright
"""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
import sqlite3
import sys
import urllib.parse
import urllib.request
import zlib

SEED_FILE = "signals_seed.sqlite"
FETCHED_FILE = "signals_fetched.sqlite"
SEED_DATA = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data", "signals_seed.bin")
USER_AGENT = "NotAutopilot-redlightpathd/1.0 (OSM ODbL; https://github.com/jmbrunick/openpilot)"
OVERPASS_URLS = (
  "https://overpass-api.de/api/interpreter",
  "https://maps.mail.ru/osm/tools/overpass/api/interpreter",
  "https://overpass.private.coffee/api/interpreter",
)
MILE_KM = 1.609344
DEFAULT_RADIUS_MI = 100.0
MAX_RADIUS_MI = 150.0
MIN_ROWS_OK = 1  # a layer with no rows would read as "no signal data" anyway


def seed_sha(path: str = SEED_DATA) -> str:
  try:
    with open(path, "rb") as f:
      return hashlib.sha256(f.read()).hexdigest()
  except OSError:
    return ""


# Seed file: 8-byte magic, then zlib of zigzag-varint deltas of (lat, lon) in 1e-4 degree steps (about 8 to 11 m),
# sorted by 0.02 degree latitude band, then lon, then lat. 61,000 signals in about 105 KB
# (the repo's large-file check is 120 KB). 1e-4 degrees is far finer than the gate's 45 m
# lateral and 15 m behind tolerances.
SEED_MAGIC = b"NAPSIG1\x00"   # the NUL keeps spell checkers and diff tools from treating the blob as text
SEED_SCALE = 1e4
SEED_BAND = int(0.02 * SEED_SCALE)


def _varint(out: bytearray, n: int) -> None:
  n = (n << 1) ^ (n >> 63)
  while True:
    b = n & 0x7F
    n >>= 7
    if n:
      out.append(b | 0x80)
    else:
      out.append(b)
      return


def encode_seed(points) -> bytes:
  q = sorted({(round(la * SEED_SCALE), round(lo * SEED_SCALE)) for la, lo in points},
             key=lambda p: (p[0] // SEED_BAND, p[1], p[0]))
  out = bytearray()
  pa = pb = 0
  for a, b in q:
    _varint(out, a - pa)
    _varint(out, b - pb)
    pa, pb = a, b
  return SEED_MAGIC + zlib.compress(bytes(out), 9)


def decode_seed(blob: bytes) -> list[tuple[float, float]]:
  """Inverse of encode_seed. Raises ValueError on a corrupt blob."""
  if not blob.startswith(SEED_MAGIC):
    raise ValueError("not a signal seed")
  try:
    raw = zlib.decompress(blob[len(SEED_MAGIC):])
  except zlib.error as e:
    raise ValueError(str(e)) from e
  vals: list[int] = []
  n = shift = 0
  for byte in raw:
    n |= (byte & 0x7F) << shift
    if byte & 0x80:
      shift += 7
      continue
    vals.append((n >> 1) ^ -(n & 1))
    n = shift = 0
  if shift or len(vals) % 2:
    raise ValueError("truncated seed")
  out = []
  a = b = 0
  for i in range(0, len(vals), 2):
    a += vals[i]
    b += vals[i + 1]
    la, lo = a / SEED_SCALE, b / SEED_SCALE
    if -90 <= la <= 90 and -180 <= lo <= 180:
      out.append((la, lo))
  return out


def read_seed(path: str = SEED_DATA) -> list[tuple[float, float]]:
  """(lat, lon) pairs from the shipped seed. A missing or corrupt file gives []."""
  try:
    with open(path, "rb") as f:
      return decode_seed(f.read())
  except (OSError, ValueError):
    return []


def write_seed_file(points, path: str = SEED_DATA) -> int:
  """Dev tool: write the seed deterministically. Returns the unique point count."""
  blob = encode_seed(points)
  os.makedirs(os.path.dirname(path), exist_ok=True)
  with open(path, "wb") as f:
    f.write(blob)
  return len(decode_seed(blob))


def write_layer(path: str, points, *, source: str, sha: str = "", extra: dict | None = None) -> int:
  """Write traffic_signals(lat, lon) + meta to ``path`` atomically. Returns the row count."""
  rows = sorted({(float(la), float(lo)) for la, lo in points})
  os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
  tmp = f"{path}.partial"
  if os.path.exists(tmp):
    os.unlink(tmp)
  con = sqlite3.connect(tmp)
  try:
    con.execute("CREATE TABLE traffic_signals(lat REAL NOT NULL, lon REAL NOT NULL)")
    con.executemany("INSERT INTO traffic_signals VALUES(?,?)", rows)
    con.execute("CREATE INDEX traffic_signals_ll ON traffic_signals(lat, lon)")
    con.execute("CREATE TABLE meta(key TEXT PRIMARY KEY, value TEXT)")
    meta = {"source": source, "sha": sha, "rows": str(len(rows)), "license": "ODbL (c) OpenStreetMap contributors"}
    meta.update({k: str(v) for k, v in (extra or {}).items()})
    con.executemany("INSERT INTO meta VALUES(?,?)", list(meta.items()))
    con.commit()
  finally:
    con.close()
  os.replace(tmp, path)
  return len(rows)


def layer_meta(path: str) -> dict:
  try:
    con = sqlite3.connect(f"file:{path}?mode=ro", uri=True, timeout=0.2)
    try:
      return dict(con.execute("SELECT key, value FROM meta").fetchall())
    finally:
      con.close()
  except sqlite3.Error:
    return {}


_seed_checked: set[str] = set()


def ensure_seed(osm_dir: str, seed_path: str = SEED_DATA) -> str | None:
  """Make <osm_dir>/signals_seed.sqlite match the shipped seed. Once per process per dir.

  Returns the file path, or None when it cannot exist (no seed in this build, or the
  directory is not writable). Never raises: the gate just keeps its old behaviour.
  """
  dest = os.path.join(osm_dir, SEED_FILE)
  key = f"{dest}|{seed_path}"
  if key in _seed_checked:
    return dest if os.path.isfile(dest) else None
  _seed_checked.add(key)
  try:
    sha = seed_sha(seed_path)
    if not sha:
      return dest if os.path.isfile(dest) else None
    if os.path.isfile(dest) and layer_meta(dest).get("sha") == sha:
      return dest
    points = read_seed(seed_path)
    if len(points) < MIN_ROWS_OK:
      return dest if os.path.isfile(dest) else None
    write_layer(dest, points, source="seed", sha=sha)
    return dest
  except (OSError, sqlite3.Error):
    return dest if os.path.isfile(dest) else None


def layer_paths(osm_dir: str) -> list[str]:
  """Files the gate should read for signals, fetched first (newer data), then the seed."""
  ensure_seed(osm_dir)
  return [os.path.join(osm_dir, FETCHED_FILE), os.path.join(osm_dir, SEED_FILE)]


# ---------------------------------------------------------------- fetch (Overpass)

def bbox_from_center(lat: float, lon: float, radius_km: float) -> tuple[float, float, float, float]:
  dlat = radius_km / 111.0
  dlon = radius_km / (111.0 * max(0.2, abs(math.cos(math.radians(lat)))))
  return lat - dlat, lon - dlon, lat + dlat, lon + dlon


def overpass_query(south: float, west: float, north: float, east: float, timeout_s: int = 180) -> str:
  return f'[out:json][timeout:{int(timeout_s)}];node["highway"="traffic_signals"]({south},{west},{north},{east});out skel;'


def points_from_overpass(payload: dict) -> list[tuple[float, float]]:
  out = []
  for el in payload.get("elements") or []:
    if el.get("type") == "node" and "lat" in el and "lon" in el:
      out.append((float(el["lat"]), float(el["lon"])))
  return out


def fetch_points(bbox, urls=OVERPASS_URLS, *, timeout_s: float = 240.0, opener=urllib.request.urlopen):
  """POST the bbox query, trying each mirror in turn. Returns (points, url). Raises RuntimeError."""
  q = overpass_query(*bbox)
  body = urllib.parse.urlencode({"data": q}).encode()
  errors = []
  for url in urls:
    req = urllib.request.Request(url, data=body, headers={"User-Agent": USER_AGENT})
    try:
      with opener(req, timeout=timeout_s) as resp:
        payload = json.loads(resp.read().decode("utf-8"))
    except Exception as e:  # network, HTTP, bad JSON: try the next mirror
      errors.append(f"{url}: {e}")
      continue
    if not isinstance(payload, dict) or "timed out" in str(payload.get("remark") or "").lower():
      errors.append(f"{url}: timed out or bad payload")
      continue
    pts = points_from_overpass(payload)
    if pts:
      return pts, url
    errors.append(f"{url}: 0 signals")
  raise RuntimeError("no Overpass mirror gave signals: " + "; ".join(errors))


def fetch_main(args) -> int:
  from openpilot.selfdrive.mapd.db_paths import osm_dir
  lat, lon = args.lat, args.lon
  if lat is None or lon is None:
    from openpilot.selfdrive.mapd.gps_fix import last_gps_from_params
    last = last_gps_from_params()
    if last is None:
      print("No GPS fix stored yet. Pass --lat and --lon.", file=sys.stderr)
      return 2
    lat, lon = last
  radius_mi = max(1.0, min(MAX_RADIUS_MI, args.radius_mi))
  bbox = bbox_from_center(lat, lon, radius_mi * MILE_KM)
  print(f"Fetching traffic signals within {radius_mi:.0f} mi of {lat:.4f},{lon:.4f} ...")
  try:
    pts, url = fetch_points(bbox)
  except RuntimeError as e:
    print(f"Failed, previous data left unchanged. {e}", file=sys.stderr)
    return 1
  dest = os.path.join(osm_dir(), FETCHED_FILE)
  n = write_layer(dest, pts, source="overpass", extra={"center": f"{lat:.5f},{lon:.5f}", "radius_mi": radius_mi, "url": url})
  print(f"Wrote {n} signals to {dest}. redlightpathd picks it up within about 15 s, no restart needed.")
  return 0


def status_main(_args) -> int:
  from openpilot.selfdrive.mapd.db_paths import osm_dir
  ensure_seed(osm_dir())
  for name in (SEED_FILE, FETCHED_FILE):
    p = os.path.join(osm_dir(), name)
    if os.path.isfile(p):
      m = layer_meta(p)
      print(f"{p}: {m.get('rows', '?')} signals, source {m.get('source', '?')}, {os.path.getsize(p) / 1e6:.2f} MB")
    else:
      print(f"{p}: missing")
  return 0


def main(argv=None) -> int:
  ap = argparse.ArgumentParser(description=__doc__.split("\n", 1)[0])
  sub = ap.add_subparsers(dest="cmd", required=True)
  f = sub.add_parser("fetch", help="download signals around a point from Overpass")
  f.add_argument("--lat", type=float)
  f.add_argument("--lon", type=float)
  f.add_argument("--radius-mi", type=float, default=DEFAULT_RADIUS_MI)
  f.set_defaults(fn=fetch_main)
  s = sub.add_parser("status", help="show the signal files on this device")
  s.set_defaults(fn=status_main)
  a = ap.parse_args(argv)
  return a.fn(a)


if __name__ == "__main__":
  raise SystemExit(main())
