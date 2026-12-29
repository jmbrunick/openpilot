#!/usr/bin/env python3
"""Build or upgrade a speed_limits.sqlite bundle to schema v6 (tiled stops + traffic signals).

Supports:
  - Extracting highway=stop and highway=traffic_signals from OSM PBF file(s) via pyosmium.
  - Importing existing nap_stopmap stops_*.bin files + optional signals JSON for fast regional fixtures.
  - Merging control_tiles into an existing schema v5 speed_limits.sqlite (--merge-into).
  - Benchmarking SQLite size, zstd size, and cold/warm SharedMapReader lookup latency (--benchmark).

OpenStreetMap data is ODbL: (c) OpenStreetMap contributors.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import shutil
import sqlite3
import subprocess
import time

from openpilot.selfdrive.ev.map_bundle.reader import SharedMapReader
from openpilot.selfdrive.ev.map_bundle.schema import (
  FLAG_ALL_WAY,
  FLAG_DIRECTED,
  FLAG_JUNCTION,
  KIND_SIGNAL,
  KIND_STOP,
  ControlRecord,
  write_control_tiles,
)
from openpilot.selfdrive.mapd.osm_db import OsmSpeedLimitDB
from openpilot.selfdrive.nap_stopmap.seed import decode as decode_seed

DRIVABLE = frozenset({
  "motorway", "trunk", "primary", "secondary", "tertiary", "unclassified", "residential",
  "motorway_link", "trunk_link", "primary_link", "secondary_link", "tertiary_link",
  "living_street", "service", "road",
})
RANK = {
  "motorway": 0, "trunk": 1, "primary": 2, "secondary": 3, "tertiary": 4,
  "unclassified": 5, "residential": 5, "living_street": 6, "service": 7, "road": 5,
}
JUNCTION_WALK_M = 40.0
STOP_LINE_BACK_M = 8.0
SIGNAL_LINE_BACK_M = 12.0


def _rank(hw: str) -> int:
  return RANK.get(hw.replace("_link", ""), 5)


def _dist_m(a: tuple[float, float], b: tuple[float, float]) -> float:
  la = math.radians((a[0] + b[0]) / 2.0)
  return math.hypot((b[0] - a[0]) * 111320.0, (b[1] - a[1]) * 111320.0 * math.cos(la))


def _bearing(a: tuple[float, float], b: tuple[float, float]) -> float:
  la = math.radians((a[0] + b[0]) / 2.0)
  return math.degrees(math.atan2((b[1] - a[1]) * math.cos(la), b[0] - a[0])) % 360.0


def _back_along(pts: list[tuple[float, float]], i: int, step: int, m: float) -> tuple[float, float]:
  left, k, cur = m, i, pts[i]
  while 0 <= k + step < len(pts):
    nxt = pts[k + step]
    d = _dist_m(cur, nxt)
    if d >= left and d > 0:
      f = left / d
      return (cur[0] + (nxt[0] - cur[0]) * f, cur[1] + (nxt[1] - cur[1]) * f)
    left -= d
    cur, k = nxt, k + step
  return cur


def _approach_bearing(pts: list[tuple[float, float]], i: int, step: int) -> float | None:
  far = _back_along(pts, i, step, 15.0)
  if _dist_m(far, pts[i]) < 1.0:
    return None
  return _bearing(far, pts[i])


def extract_from_pbf(pbf_path: str) -> tuple[list[ControlRecord], list[ControlRecord]]:
  """Extract highway=stop and highway=traffic_signals approaches from an OSM PBF via pyosmium."""
  import osmium

  # Pass 1: find stop & signal nodes
  ctrl_nodes: dict[int, tuple[int, str, str]] = {}  # nid -> (kind, direction, stop_tag)

  class NodeScan(osmium.SimpleHandler):
    def node(self, n):
      hw = n.tags.get("highway")
      if hw == "stop":
        ctrl_nodes[n.id] = (KIND_STOP, n.tags.get("direction", ""), n.tags.get("stop", ""))
      elif hw == "traffic_signals":
        ctrl_nodes[n.id] = (
          KIND_SIGNAL,
          n.tags.get("traffic_signals:direction", n.tags.get("direction", "")),
          "",
        )

  NodeScan().apply_file(pbf_path)

  # Pass 2: collect drivable ways referencing any control node & junction node degrees
  node_ways: dict[int, list[tuple[int, str, int, list[int]]]] = {}
  node_deg: dict[int, int] = {}
  needed_nodes: set[int] = set(ctrl_nodes.keys())

  class WayScan(osmium.SimpleHandler):
    def way(self, w):
      hw = w.tags.get("highway")
      if hw not in DRIVABLE:
        return
      nids = [nd.ref for nd in w.nodes]
      if len(nids) < 2:
        return
      for idx, nid in enumerate(nids):
        inc = 1 if (idx == 0 or idx == len(nids) - 1) else 2
        node_deg[nid] = node_deg.get(nid, 0) + inc
      hits = [nid for nid in nids if nid in ctrl_nodes]
      if not hits:
        return
      ow_tag = w.tags.get("oneway", "")
      ow = 1 if ow_tag in ("yes", "1", "true") else (-1 if ow_tag == "-1" else 0)
      entry = (w.id, hw, ow, nids)
      for nid in set(hits):
        node_ways.setdefault(nid, []).append(entry)
      needed_nodes.update(nids)

  WayScan().apply_file(pbf_path)

  # Pass 3: resolve coordinates of needed nodes
  coords: dict[int, tuple[float, float]] = {}

  class CoordScan(osmium.SimpleHandler):
    def node(self, n):
      if n.id in needed_nodes and n.location.valid():
        coords[n.id] = (n.location.lat, n.location.lon)

  CoordScan().apply_file(pbf_path)

  stops_out: list[ControlRecord] = []
  signals_out: list[ControlRecord] = []

  for nid, (kind, direction, stop_tag) in ctrl_nodes.items():
    ways = node_ways.get(nid)
    if not ways:
      continue
    is_junction = node_deg.get(nid, 0) >= 3
    all_way = (kind == KIND_STOP and stop_tag == "all") or direction == "both"
    line_back = STOP_LINE_BACK_M if kind == KIND_STOP else SIGNAL_LINE_BACK_M
    target = stops_out if kind == KIND_STOP else signals_out

    if is_junction and kind == KIND_STOP and not all_way:
      max_r = max(_rank(hw) for _, hw, _, _ in ways)
      cand_ways = [w for w in ways if _rank(w[1]) == max_r]
    else:
      cand_ways = ways

    for _wid, _hw, ow, nids in cand_ways:
      pts = [coords[k] for k in nids if k in coords]
      if len(pts) < 2 or nid not in coords:
        continue
      try:
        i = nids.index(nid)
      except ValueError:
        continue
      if i >= len(pts):
        continue

      steps: list[int] = []
      flags = 0
      if all_way:
        flags |= FLAG_ALL_WAY
      if is_junction:
        flags |= FLAG_JUNCTION

      if direction == "forward":
        steps = [-1]
        flags |= FLAG_DIRECTED
      elif direction == "backward":
        steps = [1]
        flags |= FLAG_DIRECTED
      elif ow == 1:
        steps = [-1]
        flags |= FLAG_DIRECTED
      elif ow == -1:
        steps = [1]
        flags |= FLAG_DIRECTED
      else:
        steps = [-1, 1]

      for step in steps:
        if not (0 <= i + step < len(pts)):
          continue
        brg = _approach_bearing(pts, i, step)
        if brg is None:
          continue
        pos = _back_along(pts, i, step, line_back) if is_junction else pts[i]
        target.append(ControlRecord(pos[0], pos[1], brg, flags, kind))

  return stops_out, signals_out


def main(argv: list[str] | None = None) -> int:
  p = argparse.ArgumentParser(description="Build schema v6 speed_limits.sqlite with tiled stops & traffic signals.")
  p.add_argument("--pbf", nargs="*", default=[], help="OSM PBF file(s) to extract stops & signals from")
  p.add_argument("--seed-bin", nargs="*", default=[], help="Existing stops_*.bin seed file(s) to import")
  p.add_argument("--signals-json", help="Optional JSON list of {lat, lon, bearing, flags} traffic signals")
  p.add_argument("--merge-into", help="Existing speed_limits.sqlite to copy and upgrade to schema v6")
  p.add_argument("--out", required=True, help="Output SQLite path")
  p.add_argument("--zst", action="store_true", help="Also compress output with zstd -12 and report size")
  p.add_argument("--benchmark", action="store_true", help="Measure cold/warm lookup speed")
  args = p.parse_args(argv)

  stops: list[ControlRecord] = []
  signals: list[ControlRecord] = []

  for pbf in args.pbf:
    t0 = time.perf_counter()
    st, sg = extract_from_pbf(pbf)
    dt = time.perf_counter() - t0
    print(f"Extracted {len(st):,} stops and {len(sg):,} signals from {pbf} in {dt:.1f}s")
    stops.extend(st)
    signals.extend(sg)

  for sbin in args.seed_bin:
    with open(sbin, 'rb') as sf:
      raw_seed = sf.read()
    for a in decode_seed(raw_seed):
      stops.append(ControlRecord(a.lat, a.lon, a.bearing, a.flags, KIND_STOP))

  if args.signals_json:
    with open(args.signals_json) as f:
      for item in json.load(f):
        signals.append(
          ControlRecord(float(item["lat"]), float(item["lon"]), float(item["bearing"]), int(item.get("flags", 0)), KIND_SIGNAL)
        )

  base_size = 0
  if args.merge_into:
    base_size = os.path.getsize(args.merge_into)
    if os.path.abspath(args.merge_into) != os.path.abspath(args.out):
      os.makedirs(os.path.dirname(os.path.abspath(args.out)) or ".", exist_ok=True)
      shutil.copy2(args.merge_into, args.out)
    con = sqlite3.connect(args.out)
  else:
    con = OsmSpeedLimitDB.create(args.out)

  try:
    n_tiles, n_stops, n_signals = write_control_tiles(con, stops, signals, replace=True)
    con.commit()
  finally:
    con.close()

  new_size = os.path.getsize(args.out)
  delta = new_size - base_size
  print(f"Wrote schema v6 {args.out}: {n_tiles} tiles, {n_stops:,} stops, {n_signals:,} signals")
  print(f"SQLite size: {new_size / 1e6:.2f} MB (delta: +{delta / 1e3:.1f} KB)")

  if args.zst:
    zst_out = args.out + ".zst"
    if shutil.which("zstd"):
      subprocess.run(["zstd", "-12", "-f", "-q", args.out, "-o", zst_out], check=True)
    else:
      import zstandard
      cctx = zstandard.ZstdCompressor(level=12)
      with open(args.out, "rb") as fin, open(zst_out, "wb") as fout:
        cctx.copy_stream(fin, fout)
    print(f"zstd size: {os.path.getsize(zst_out) / 1e6:.2f} MB")

  if args.benchmark and (stops or signals):
    sample = stops[len(stops) // 2] if stops else signals[len(signals) // 2]
    reader = SharedMapReader(args.out, enable_seed_fallback=False)
    try:
      t0 = time.perf_counter()
      hits_cold = reader.controls_ahead(sample.lat, sample.lon, sample.bearing)
      cold_ms = (time.perf_counter() - t0) * 1000.0
      n_iter = 500
      t1 = time.perf_counter()
      for _ in range(n_iter):
        reader.controls_ahead(sample.lat, sample.lon, sample.bearing)
      warm_us = (time.perf_counter() - t1) * 1e6 / n_iter
      print(f"Lookup benchmark: cold={cold_ms:.2f} ms, warm={warm_us:.1f} us/query (hits={len(hits_cold)})")
    finally:
      reader.close()

  return 0


if __name__ == "__main__":
  raise SystemExit(main())
