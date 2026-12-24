#!/usr/bin/env python3
"""Replay the stop verification camera check (selfdrive/nap_stopverify) on full-resolution road video.

For each event window it decodes the fcamera clip at 5 Hz (every 4th frame, the
daemon's rate), takes the planned path (modelV2.position) and calibration from
the same segment's rlog, and runs the REAL CameraVerifier with one request held
over the window. Output per event: one record per checked frame (wall time,
confirmed light, head colour this frame, head distance, scan ms) plus, from the
rlog, the on-device redlightpathd scan times when that experiment was running.

Usage:
  stop_verify_replay.py events.json fc_dir rl_dir --out timelines.json
    events.json: [{"id", "w": [t0, t1] (unix s), "segs": [[route, seg], ...]}, ...]
  stop_verify_replay.py --clip file.hevc --t0 S --t1 S [--calib r,p,y] --out x.json
    (no rlog: straight path, given or default calibration; time is seconds into the clip)
"""
import argparse
import bz2
import json
import os
import subprocess
import sys
import time

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
from openpilot.selfdrive.nap_stopverify import pathregion as PR
from openpilot.selfdrive.nap_stopverify.verify import CameraVerifier

W, H = 1928, 1208
STEP = 4  # 20 fps camera, 5 Hz check
VARIANTS = (0.0, 4.0, 7.0)  # lateral reach (m): 0 = strictly over our lane (nap-dev redlightpathd), 7 = shipped


def _raw(path):
  data = open(path, "rb").read()
  if data[:4] == b"\x28\xb5\x2f\xfd":
    import zstandard
    return zstandard.ZstdDecompressor().stream_reader(data).read()
  if data[:3] == b"BZh":
    return bz2.decompress(data)
  return data


def read_rlog(path):
  from openpilot.cereal import log
  out = {"model": [], "calib": None, "idx": {}, "gps": [], "rlp": [], "v": []}
  for e in log.Event.read_multiple_bytes(_raw(path)):
    w = e.which()
    t = e.logMonoTime * 1e-9
    try:
      if w == "modelV2":
        p = e.modelV2.position
        out["model"].append((t, list(p.x), list(p.y), list(p.z)))
      elif w == "extrinsicsCalibration" and out["calib"] is None and e.extrinsicsCalibration.calStatus == 1:
        out["calib"] = tuple(float(x) for x in e.extrinsicsCalibration.rpyCalib)
      elif w == "narrowRoadEncodeIdx":
        ix = e.narrowRoadEncodeIdx
        out["idx"][int(ix.segmentId)] = ix.timestampEof * 1e-9
      elif w in ("gpsLocationExternal", "gpsLocation"):
        g = getattr(e, w)
        if g.hasFix and g.unixTimestampMillis > 0:
          out["gps"].append((t, g.unixTimestampMillis * 1e-3))
      elif w == "carState":
        out["v"].append((t, float(e.carState.vEgo)))
      elif w == "customReserved7" or w == "redLightPathNAP":
        r = getattr(e, w)
        if hasattr(r, "scanMs"):
          out["rlp"].append((t, float(r.scanMs), int(getattr(r, "gate", 0)), bool(getattr(r, "redInPath", False))))
    except Exception:
      pass
  return out


def frames(path, t_from=None, t_to=None):
  """(frame index, (y_half, u, v)) for every STEP-th frame. I420 planes match the NV12 planes the daemon reads."""
  ff = "/usr/bin/ffmpeg" if os.path.exists("/usr/bin/ffmpeg") else "ffmpeg"  # needs the select filter
  cmd = [ff, "-loglevel", "error", "-i", path, "-vf", f"select=not(mod(n\\,{STEP}))", "-vsync", "0",
         "-f", "rawvideo", "-pix_fmt", "yuv420p", "-"]
  p = subprocess.Popen(cmd, stdout=subprocess.PIPE)
  n = 0
  size = W * H * 3 // 2
  try:
    while True:
      buf = p.stdout.read(size)
      if len(buf) < size:
        break
      idx = n * STEP
      n += 1
      if t_from is not None and idx / 20.0 < t_from - 0.3:
        continue
      if t_to is not None and idx / 20.0 > t_to + 0.3:
        break
      a = np.frombuffer(buf, np.uint8)
      y = a[:W * H].reshape(H, W)
      u = a[W * H:W * H + W * H // 4].reshape(H // 2, W // 2)
      v = a[W * H + W * H // 4:].reshape(H // 2, W // 2)
      yield idx, (np.ascontiguousarray(y[::2, ::2]), u, v)
  finally:
    p.kill()
    p.wait()


def _path_at(model, t):
  if not model:
    return None
  ts = [m[0] for m in model]
  k = int(np.clip(np.searchsorted(ts, t), 0, len(ts) - 1))
  if abs(ts[k] - t) > 0.5:
    return None
  _, x, y, z = model[k]
  return PR.path_from_lists(x, y, z, 1.22)


def straight_path():
  xs = np.linspace(0.0, 150.0, 33)
  return PR.path_from_lists(xs, np.zeros_like(xs), np.full_like(xs, 1.22))


def _check(verifiers, wall, path, calib, planes):
  rec = {}
  for lat, cv in verifiers.items():
    t0 = time.monotonic()
    out = cv.step(wall, 1, path, (calib[0], calib[1], calib[2], 1.22), lambda now, p=planes: ((p, W), ""))
    ms = (time.monotonic() - t0) * 1e3
    k = f"{lat:g}"
    rec[k] = {"light": out["light"], "dist": round(out["lightDistM"], 1), "lat": round(out["lightLateralM"], 2),
              "ms": round(out["scanMs"], 2), "wall_ms": round(ms, 2), "why": out["frameReason"]}
  return rec


def new_verifiers():
  return {lat: CameraVerifier(lat) for lat in VARIANTS}


def scan_segment(fc, rl, w0, w1, verifiers, calib_default):
  """Records for frames whose wall time is inside [w0, w1]."""
  R = read_rlog(rl)
  calib = R["calib"] or calib_default
  if not R["gps"] or not R["idx"]:
    return [], R
  off = float(np.median([u - m for m, u in R["gps"]]))
  recs = []
  for idx, planes in frames(fc):
    mono = R["idx"].get(idx)
    if mono is None:
      continue
    wall = mono + off
    if wall < w0 or wall > w1:
      continue
    path = _path_at(R["model"], mono)
    recs.append({"t": round(wall, 2), "mono": round(mono, 2), "v": _v_at(R["v"], mono),
                 **_check(verifiers, wall, path, calib, planes)})
  return recs, R


def _v_at(vs, t):
  if not vs:
    return None
  ts = [x[0] for x in vs]
  k = int(np.clip(np.searchsorted(ts, t), 0, len(ts) - 1))
  return round(vs[k][1], 2)


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument("events", nargs="?")
  ap.add_argument("fc_dir", nargs="?")
  ap.add_argument("rl_dir", nargs="?")
  ap.add_argument("--clip")
  ap.add_argument("--t0", type=float)
  ap.add_argument("--t1", type=float)
  ap.add_argument("--calib", default="0,0,0")
  ap.add_argument("--out", required=True)
  args = ap.parse_args()
  calib_default = tuple(float(x) for x in args.calib.split(","))
  if args.clip:
    vf = new_verifiers()
    recs = []
    path = straight_path()
    for idx, planes in frames(args.clip, args.t0, args.t1):
      t = idx / 20.0
      recs.append({"t": round(t, 2), **_check(vf, t, path, calib_default, planes)})
    json.dump(recs, open(args.out, "w"))
    return
  ev = json.load(open(args.events))
  res = {}
  for e in ev:
    if not e.get("segs"):
      continue
    vf = new_verifiers()
    recs, rlp = [], []
    for r, n in e["segs"]:
      fc = os.path.join(args.fc_dir, f"{r}_{n}.hevc")
      rl = os.path.join(args.rl_dir, f"{r}_{n}.zst")
      if not (os.path.exists(fc) and os.path.exists(rl)):
        continue
      got, R = scan_segment(fc, rl, e["w"][0], e["w"][1], vf, calib_default)
      recs += got
      rlp += R["rlp"]
    res[e["id"]] = {"recs": sorted(recs, key=lambda x: x["t"]), "rlp_scan_ms": [x[1] for x in rlp if x[2] == 3 or x[1] > 0]}
    print(e["id"], len(recs), flush=True)
  json.dump(res, open(args.out, "w"))


if __name__ == "__main__":
  main()
