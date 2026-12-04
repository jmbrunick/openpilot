#!/usr/bin/env python3
"""Score stop_sign_replay.py output against the model stop requests in events.json.

For each model stop intent (event "t", wall time), over the 10 s verify window,
the guard-accepted detections run through StopSignTracker (3 of the last 4
scans). A confirmation counts "in time" when the sign distance minus 1 m
leaves a decel need <= 2.5 m/s^2 (3 m short, 0.8 s ramp lag), the planner's
rule. Also lists frame-level accepted hits per segment for review.

Usage: stop_sign_eval.py events.json dets.json [more...] --out eval.json
"""
import argparse
import json
import os
import sys

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))
from openpilot.selfdrive.nap_stopsign.detect import CONFIRM_HITS, CONFIRM_OF


def a_need(d_line, v):
  den = d_line - 3.0 - 0.8 * v
  return 99.0 if den <= 0 else v * v / (2 * den)


def episode(rows, t0, window=10.0):
  hist = []
  first = None
  for r in rows:
    if r["wall"] < t0 - 0.05 or r["wall"] > t0 + window:
      continue
    ok = [d for d in r["det"] if not d.get("why")]
    hit = ok[0] if ok else None
    if hit and first is None:
      first = {"dt": round(r["wall"] - t0, 1), "d": hit["d"]}
    hist = (hist + [hit])[-CONFIRM_OF:]
    if sum(h is not None for h in hist) >= CONFIRM_HITS:
      v = max(r.get("v") or 0.0, 0.5)
      d = [h for h in hist if h][-1]["d"]
      return {"confirmed": True, "dt": round(r["wall"] - t0, 1), "d": d, "v": round(v, 1),
              "in_time": a_need(d - 1.0, v) <= 2.5, "first": first}
  return {"confirmed": False, "first": first}


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument("events")
  ap.add_argument("dets", nargs="+")
  ap.add_argument("--out", required=True)
  a = ap.parse_args()
  rows = []
  for f in a.dets:
    rows += [r for r in json.load(open(f)) if "wall" in r]
  rows.sort(key=lambda r: r["wall"])
  out = []
  for k, e in enumerate(json.load(open(a.events))):
    if e.get("kind") != "intent" or not e.get("segs"):
      continue
    segs = {f"{r}_{n}" for r, n in e["segs"]}
    mine = [r for r in rows if r["tag"] in segs]
    if not mine:
      continue
    res = episode(mine, e["t"])
    out.append({"id": e.get("id", k), "lab": e["lab"], "stopped": e.get("stopped"), "phantom26": bool(e.get("set26")),
                "when": e.get("when"), **res})
    print(out[-1])
  json.dump(out, open(a.out, "w"), indent=1)


if __name__ == "__main__":
  main()
