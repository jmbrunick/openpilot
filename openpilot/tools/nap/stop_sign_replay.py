#!/usr/bin/env python3
"""Run the camera stop-sign finder (selfdrive/nap_stopsign) over road-camera video.

Every 4th frame (5 Hz, the rate stopverifyd scans at) of each fcamera.hevc
is scanned with the model path and calibration from its rlog (straight path
and --calib for a bare clip). Writes one JSON row per frame with detections
and a crop PNG per detection for checking by eye.

Usage:
  stop_sign_replay.py --segs fc_dir rl_dir --out dets.json --crops crops/
  stop_sign_replay.py --clips a.hevc b.hevc --calib 0,-0.079,-0.0205 --out dets.json --crops crops/
"""
import argparse
import json
import os
import subprocess
import sys
import time

import numpy as np

sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..")))
from openpilot.selfdrive.nap_stopsign import detect as SS
from openpilot.selfdrive.nap_stopverify import pathregion as PR

def _load_replay():
  import importlib.util
  spec = importlib.util.spec_from_file_location("stop_verify_replay", os.path.join(os.path.dirname(__file__), "stop_verify_replay.py"))
  mod = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(mod)
  return mod


R = _load_replay()


DEBUG = False


def _crop_png(planes, s, path_png):
  y, u, v = planes
  half = int(max(12, s.side * 0.75 / 2.0))
  cx, cy = int(s.x / 2), int(s.y / 2)
  r0, r1 = max(0, cy - half), min(y.shape[0], cy + half)
  c0, c1 = max(0, cx - half), min(y.shape[1], cx + half)
  Y = y[r0:r1, c0:c1].astype(np.float32)
  U = u[r0:r1, c0:c1].astype(np.float32) - 128
  V = v[r0:r1, c0:c1].astype(np.float32) - 128
  rgb = np.stack([Y + 1.402 * V, Y - 0.344 * U - 0.714 * V, Y + 1.772 * U], -1).clip(0, 255).astype(np.uint8)
  h, w = rgb.shape[:2]
  ff = "/usr/bin/ffmpeg" if os.path.exists("/usr/bin/ffmpeg") else "ffmpeg"
  subprocess.run([ff, "-loglevel", "error", "-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{w}x{h}", "-i", "-",
                  "-vf", "scale=96:96", path_png], input=rgb.tobytes(), check=False)


def scan(fc, model, calib, idx_mono, crops, tag):
  cam = PR.camera_for_width(R.W)
  view = PR.view_from_calib(*calib[:3])
  rows = []
  for idx, planes in R.frames(fc):
    mono = idx_mono(idx)
    if mono is None:
      continue
    path = R._path_at(model, mono) if model is not None else R.straight_path()
    if path is None:
      path = PR.straight_path()
    t0 = time.monotonic()
    signs = SS.find_stop_signs(planes[0], planes[1], planes[2], cam, view, path, debug=DEBUG)
    gain = SS.chroma_gain(planes[1], planes[2], planes[0]) if (DEBUG and signs) else None
    ms = (time.monotonic() - t0) * 1e3
    det = []
    for k, s in enumerate(signs):
      name = f"{tag}_{idx}_{k}.png"
      if crops and not s.why:
        _crop_png(planes, s, os.path.join(crops, name))
      det.append({"x": round(s.x), "y": round(s.y), "side": s.side, "d": round(s.dist_m, 1), "lat": round(s.lateral_m, 2),
                  "h": round(s.height_m, 2), "fill": round(s.fill, 3), "score": round(s.score, 2), "crop": name,
                  "why": s.why, "feat": {k: round(x, 3) for k, x in (s.feat or {}).items()}})
    rows.append({"tag": tag, "idx": idx, "mono": round(mono, 2), "ms": round(ms, 2), "det": det, "gain": gain})
  return rows


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument("--segs", nargs=2)
  ap.add_argument("--only", nargs="*")
  ap.add_argument("--clips", nargs="*")
  ap.add_argument("--calib", default="0,-0.079,-0.0205")
  ap.add_argument("--out", required=True)
  ap.add_argument("--crops")
  ap.add_argument("--debug", action="store_true", help="keep guard-rejected candidates, with features")
  a = ap.parse_args()
  global DEBUG
  DEBUG = a.debug
  if a.crops:
    os.makedirs(a.crops, exist_ok=True)
  rows = []
  if a.segs:
    fc_dir, rl_dir = a.segs
    names = a.only or sorted(f[:-5] for f in os.listdir(fc_dir) if f.endswith(".hevc"))
    for n in names:
      rl = os.path.join(rl_dir, n + ".zst")
      if not os.path.exists(rl):
        continue
      L = R.read_rlog(rl)
      off = float(np.median([u - m for m, u in L["gps"]])) if L["gps"] else 0.0
      calib = L["calib"] or tuple(float(x) for x in a.calib.split(","))
      got = scan(os.path.join(fc_dir, n + ".hevc"), L["model"], calib, L["idx"].get, a.crops, n)
      for r in got:
        r["wall"] = round(r["mono"] + off, 2)
        vs = R._v_at(L["v"], r["mono"])
        r["v"] = vs
      rows += got
      print(n, len(got), sum(len(r["det"]) for r in got), flush=True)
  for c in a.clips or []:
    tag = os.path.basename(c).replace(".hevc", "")
    rows += scan(c, None, tuple(float(x) for x in a.calib.split(",")), lambda i: i / 20.0, a.crops, tag)
    print(tag, flush=True)
  json.dump(rows, open(a.out, "w"))


if __name__ == "__main__":
  main()
