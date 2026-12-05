#!/usr/bin/env python3
"""Build the roundabout-template replay fixture from the rb_template analysis (box-only inputs).

Inputs (not in the repo): /workspace/rb_template/{passes2d,rings,chains}.pkl, ext/*.npz (qlog extracts) and the
cmap OSM sqlite. Output: selfdrive/controls/lib/tests/data/rb_template_passes.json.gz, consumed by
tools/nap/rb_template_replay.py and test_nap_roundabout_template_replay.py.

Per pass: the ring as mapd fits it (RingGeometry JSON), Justin's DR+GNSS-aligned path in that ring's frame (10 Hz),
speed, his curvature, the model's desiredCurvature, blinkers, latActive, and the qcom GNSS stream as errors against his
path (fix minus his position 0.6 s earlier), horizontal accuracy and bearing error.
"""
import gzip
import json
import math
import pickle
import sqlite3
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from openpilot.selfdrive.mapd import osm_db
from openpilot.selfdrive.mapd.roundabout_map import local_xy

SRC = Path("/workspace/rb_template")
DB = "/workspace/cmap/us.sqlite"
OUT = ROOT / "selfdrive/controls/lib/tests/data/rb_template_passes.json.gz"
SHIFT = 0.6
# Dec 2 2026 routes 34 (18:29-18:32) and 35 (19:18-19:21), then held out of the template fit (Nov 9 / Nov 26).
DEC2 = (117, 99, 75, 76, 100, 118)
HELD_OUT = (22, 23, 24, 25, 55, 56, 57, 58, 59, 77, 81)


def main():
  P = pickle.load(open(SRC / "passes2d.pkl", "rb"))
  RINGS = pickle.load(open(SRC / "rings.pkl", "rb"))
  CH = pickle.load(open(SRC / "chains.pkl", "rb"))
  db = osm_db.OsmSpeedLimitDB(DB)
  con = sqlite3.connect(f"file:{DB}?mode=ro", uri=True, check_same_thread=False)
  con.row_factory = sqlite3.Row
  db._con, db._rb_ok = con, True
  out = []
  for idx in DEC2 + HELD_OUT:
    p = P[idx]
    r0 = RINGS[p["ring"]]
    ring = db.ring_geometry(r0["ways"][0], r0["lat"], r0["lon"])
    ox, oy = local_xy(ring.lat, ring.lon, r0["lat"], r0["lon"])     # DB ring center in the analysis frame
    xy = p["P"] - np.array([ox, oy])
    t = p["t"] - p["t"][0]
    t_abs0 = p["t"][0]
    chain = next(c for c in CH if p["chain"] in c)
    G = np.vstack([np.load(SRC / f, allow_pickle=True)["G"] for f in chain])
    G = G[np.argsort(G[:, 0])]
    sel = (G[:, 0] - SHIFT >= p["t"][0]) & (G[:, 0] - SHIFT <= p["t"][-1])
    gn = []
    hd = np.unwrap(np.arctan2(np.gradient(xy[:, 0]), np.gradient(xy[:, 1])))
    for g in G[sel]:
      tg = g[0] - t_abs0
      px, py = np.interp(tg - SHIFT, t, xy[:, 0]), np.interp(tg - SHIFT, t, xy[:, 1])
      fx, fy = local_xy(g[2], g[3], ring.lat, ring.lon)
      h = math.degrees(float(np.interp(tg - SHIFT, t, hd)))
      berr = ((g[5] - h) + 180.0) % 360.0 - 180.0
      gn.append([round(tg, 3), round(fx - px, 2), round(fy - py, 2), round(float(g[6]), 2), round(berr, 1)])
    mdk = np.asarray(p["mdk"], float)
    ok = np.isfinite(mdk)
    mdk = np.interp(t, t[ok], mdk[ok]) if ok.any() else np.zeros_like(t)
    out.append({
      "idx": idx, "set": "dec2" if idx in DEC2 else "held_out", "when": p["when"], "ring_id": p["ring"],
      "ring": ring.to_json(), "sweep": round(float(p["sweep"]), 1),
      "t": np.round(t, 3).tolist(), "x": np.round(xy[:, 0], 2).tolist(), "y": np.round(xy[:, 1], 2).tolist(),
      "v": np.round(p["v"], 3).tolist(), "k": np.round(p["k"], 5).tolist(), "mdk": np.round(mdk, 5).tolist(),
      "rb": np.asarray(p["rb"], int).tolist(), "la": np.asarray(p["la"], int).tolist(), "gnss": gn,
    })
    print(idx, p["when"], p["ring"], round(ring.radius_m, 1), len(gn), "fixes")
  OUT.parent.mkdir(parents=True, exist_ok=True)
  with gzip.open(OUT, "wt") as f:
    json.dump(out, f, separators=(",", ":"))
  print(OUT, OUT.stat().st_size, "bytes")


if __name__ == "__main__":
  main()
