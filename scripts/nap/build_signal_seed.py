#!/usr/bin/env python3
"""Rebuild selfdrive/redlightpathd/data/signals_seed.csv.gz from OSM state extracts.

Dev tool, not run on the car (needs pyosmium). highway=traffic_signals nodes only;
crossing=traffic_signals (pedestrian crossings) are not intersections and are left out.

  python -m scripts.nap.build_signal_seed minnesota.osm.pbf south-dakota.osm.pbf ...

OpenStreetMap data is ODbL: (c) OpenStreetMap contributors.
"""
import sys

from openpilot.selfdrive.redlightpathd.signal_layer import write_seed_csv


def signals_from_pbf(path: str) -> list[tuple[float, float]]:
  import osmium

  class H(osmium.SimpleHandler):
    def __init__(self):
      super().__init__()
      self.pts = []

    def node(self, n):
      if n.tags.get("highway") == "traffic_signals" and n.location.valid():
        self.pts.append((n.location.lat, n.location.lon))

  h = H()
  h.apply_file(path)
  return h.pts


def main(paths: list[str]) -> int:
  if not paths:
    print(__doc__)
    return 2
  pts = []
  for p in paths:
    got = signals_from_pbf(p)
    print(f"{p}: {len(got)} signals")
    pts.extend(got)
  print(f"wrote {write_seed_csv(pts)} unique signals")
  return 0


if __name__ == "__main__":
  raise SystemExit(main(sys.argv[1:]))
