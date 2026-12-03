#!/usr/bin/env python3
"""Closed-loop replay of the NAP roundabout template against Justin's own passes.

For each pass in selfdrive/controls/lib/tests/data/rb_template_passes.json.gz (Dec 2 routes 34/35 and passes held out
of the template fit) the template drives a kinematic car (selfdrive/controls/lib/tests/rb_template_sim.py: openpilot
clip_curvature -> opendbc angle limiter -> panda VM check port -> EPAS lag) from his position ~110 m out:
  * model curvature = the model's logged desiredCurvature at the nearest point of his path
  * GNSS = 1 Hz, 0.6 s late, with his logged GNSS error at that point (qcom: horizontalAccuracy 0)
  * blinker = the exit he took: right blinker from 40 m out when it is exit 1, else in the ring 25-45 m before it
  * speed = his speed at that point, capped 0.3 m/s under the template's speed gate ("capped"), or as he drove ("as driven")
Reports path error vs his line (template active until 3 m past the exit edge, then the blend back to the model), exit chosen, states, and the
output accel / jerk / steering rate, opendbc clipping and panda violations.

  python tools/nap/rb_template_replay.py [--offset 2.0] [--ring-cap] [--json out.json]
"""
from __future__ import annotations

import argparse
import gzip
import json
import math
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
from openpilot.selfdrive.controls.lib import nap_roundabout_template as rbt
from openpilot.selfdrive.controls.lib import roundabout_ring_hold as RH
from openpilot.selfdrive.controls.lib.tests import rb_template_sim as S
from openpilot.selfdrive.mapd.roundabout_map import RingGeometry, latlon_from_xy

FIXTURE = ROOT / "selfdrive/controls/lib/tests/data/rb_template_passes.json.gz"


def load_passes(path: Path = FIXTURE) -> list[dict]:
  with gzip.open(path, "rt") as f:
    return json.load(f)


def _wrap(a: float) -> float:
  return (a + 180.0) % 360.0 - 180.0


class _Track:
  """Nearest point of his path, moving forward only (rings pass near themselves)."""

  def __init__(self, X, Y):
    self.X, self.Y = X, Y
    self.i = 0

  def update(self, x, y):
    lo, hi = max(self.i - 5, 0), min(self.i + 40, len(self.X))
    d = np.hypot(self.X[lo:hi] - x, self.Y[lo:hi] - y)
    self.i = lo + int(np.argmin(d))
    return self.i, float(d.min())


def _dist_to_path(X, Y, x, y, i, win=40):
  lo, hi = max(i - win, 0), min(i + win, len(X) - 1)
  best = 1e9
  for j in range(lo, hi):
    ax, ay, bx, by = X[j], Y[j], X[j + 1], Y[j + 1]
    dx, dy = bx - ax, by - ay
    L2 = dx * dx + dy * dy
    f = 0.0 if L2 < 1e-9 else max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / L2))
    best = min(best, math.hypot(x - ax - f * dx, y - ay - f * dy))
  return best


def his_exit(p: dict, ring: RingGeometry):
  """(entry polar angle deg, exit leg deg or None, is_exit1)."""
  X, Y = np.array(p["x"]), np.array(p["y"])
  r = np.hypot(X, Y)
  ro = ring.radius_m + rbt.ring_half_width(ring)
  inside = np.where(r <= ro)[0]
  if len(inside) == 0:
    inside = np.array([int(np.argmin(r))])
  i_in, i_last = inside[0], inside[-1]
  th_in = math.degrees(math.atan2(Y[i_in], X[i_in]))
  out = np.where((np.arange(len(r)) > i_last) & (r > ro + 3.0))[0]
  exits = RH.exit_angles(ring)
  sense = 1.0 if ring.ccw else -1.0
  if len(out) == 0 or not exits:
    return th_in, None, False
  th_out = math.degrees(math.atan2(Y[out[0]], X[out[0]]))
  # the exit leg is just behind where he crosses the edge + 3 m
  leg = min(exits, key=lambda e: abs(_wrap(th_out - e)))
  if abs(_wrap(th_out - leg)) > 35.0:
    return th_in, None, False
  # the module decides exit 1 at 4 m before the ring edge from the projected entry point: do the same on his path
  i4 = int(np.argmax(r <= ro - rbt.EXIT1_DECIDE_S)) if (r <= ro - rbt.EXIT1_DECIDE_S).any() else i_in
  j = max(i4 - 3, 0)
  psi4 = math.atan2(X[i4] - X[j], Y[i4] - Y[j])
  th4 = rbt.projected_entry_theta(float(X[i4]), float(Y[i4]), psi4, ro)
  legs = rbt.exit_legs(ring)
  fe = rbt.first_exit(th4, psi4, sense, legs, ring.radius_m)
  a_leg = RH.ahead_deg(th4, sense, leg)
  if a_leg < rbt.EXIT1_SKIP_DEG:
    a_leg += 360.0
  arc_leg = math.radians(max(a_leg, 0.0)) * ring.radius_m
  # synthetic driver: right blinker at entry for a right turn (road needs >= 55 deg toward the outside) or when the
  # exit is too close to signal in the ring (< 25 m from the entry point); otherwise in the ring before it
  hd_leg = next(h for d_, h in legs if abs(_wrap(d_ - leg)) < 1.0)
  turn = sense * math.degrees((hd_leg - psi4 + math.pi) % (2 * math.pi) - math.pi)
  at_entry = (turn >= rbt.EXIT1_TURN_DEG and fe is not None and abs(fe[0] - arc_leg) < 1.0) or arc_leg < rbt.EXIT_MIN_AHEAD_M
  return th_in, leg, at_entry


def replay_pass(p: dict, cap_speed: bool = True, ring_offset_m: float = 0.0, duration: float = 45.0,
                ring_cap: bool = False) -> dict:
  ring = RingGeometry.from_json(p["ring"])
  map_ring = RingGeometry.from_json(p["ring"])
  if ring_offset_m:
    # the map is wrong: the mapped center sits ring_offset_m east of the real one
    map_ring.lat, map_ring.lon = latlon_from_xy(ring_offset_m, 0.0, ring.lat, ring.lon)
  X, Y = np.array(p["x"]), np.array(p["y"])
  if ring_offset_m:
    X, Y = X - ring_offset_m, Y      # express the real world in the (wrong) map frame
  T, V, MDK = np.array(p["t"]), np.array(p["v"]), np.array(p["mdk"])
  G = np.array(p["gnss"])
  r = np.hypot(X, Y)
  i0 = int(np.argmax(r <= 110.0)) if (r <= 110.0).any() else 0
  th_in, leg, exit1 = his_exit(p, ring)
  sense = 1.0 if ring.ccw else -1.0
  R = map_ring.radius_m
  vgate = rbt.v_gate_cap(R) if ring_cap else rbt.v_gate(R)
  track = _Track(X, Y)
  track.i = i0

  v_prev = [None]

  def speed(t, x, y):
    i, _ = track.update(x, y)
    v = float(V[i])
    v = min(v, vgate - 0.3) if cap_speed else v
    if v_prev[0] is not None:      # the nearest-point lookup can jump along his path; keep the speed physical
      v = min(max(v, v_prev[0] - 4.0 * S.DT), v_prev[0] + 3.0 * S.DT)
    v_prev[0] = v
    return v

  def model(t, x, y, psi, v):
    return float(MDK[track.i])

  def gnss_err(t):
    th = T[track.i]
    j = int(np.argmin(np.abs(G[:, 0] - th)))
    return float(G[j, 1]), float(G[j, 2]), float(G[j, 3])

  def blink(t, x, y, core):
    if leg is None:
      return False
    if exit1:
      return math.hypot(x, y) < R + 2.75 + 40.0 and not (core.entered and math.hypot(x, y) > R + 2.75 + 15.0)
    if not core.entered:
      return False
    ahead = (sense * (leg - math.degrees(math.atan2(y, x)))) % 360.0
    arc = math.radians(ahead) * R
    return 25.0 <= arc <= 45.0 or core.s_zero is not None

  dx, dy = X[i0 + 1] - X[i0], Y[i0 + 1] - Y[i0]
  psi0 = math.atan2(dx, dy)
  core = rbt.RoundaboutTemplate(cap=ring_cap)
  res = S.run(core, map_ring, float(X[i0]), float(Y[i0]), psi0, duration, speed, model, blinker_fn=blink,
              gnss_err_fn=gnss_err)
  # path error vs his line while the template steers (incl. hand-back blend), through 10 m past the exit edge
  errs = []
  tr = _Track(X, Y)
  tr.i = i0
  for x, y, a in zip(res.x, res.y, res.active, strict=True):
    i, _ = tr.update(x, y)
    if a:
      errs.append(_dist_to_path(X, Y, x, y, i))
  # exit actually taken by the sim car
  ro = R + rbt.ring_half_width(map_ring)
  xs, ys = np.array(res.x), np.array(res.y)
  rs = np.hypot(xs, ys)
  ins = np.where(rs <= ro)[0]
  exit_deg = None
  if len(ins):
    after = np.where((np.arange(len(rs)) > ins[-1]) & (rs > ro + 3.0))[0]
    if len(after):
      exit_deg = math.degrees(math.atan2(ys[after[0]], xs[after[0]]))
  # took his exit: when the template hands back after the exit, the nearest exit road is his
  exit_ok = None
  i_hb = next((k for k, (st, rs_) in enumerate(zip(res.state, res.reasons, strict=True))
               if st == rbt.HANDBACK and rs_ == "exited"), None)
  if leg is not None and i_hb is not None:
    hx, hy = res.x[i_hb], res.y[i_hb]
    best = None
    for a_ in map_ring.approaches:
      if len(a_) < 2 or abs(math.hypot(*a_[0]) - map_ring.radius_m) > RH.EXIT_ON_RING_M:
        continue
      pts = [q for q in a_ if math.hypot(*q) <= map_ring.radius_m + 30.0] or a_[:2]
      if len(pts) < 2:
        pts = a_[:2]
      d = _dist_to_path(np.array([q[0] for q in pts]), np.array([q[1] for q in pts]), hx, hy, 0, win=len(pts))
      deg = math.degrees(math.atan2(a_[0][1], a_[0][0]))
      if best is None or d < best[0]:
        best = (d, deg)
    exit_ok = best is not None and abs(_wrap(best[1] - leg)) < 1.0
  elif leg is not None and any(res.active):
    exit_ok = False
  # speed at the commit point
  i_commit = next((k for k, s_ in enumerate(res.state) if s_ in (rbt.ACTIVE, rbt.REFUSED)), None)
  return {
    "idx": p["idx"], "set": p["set"], "when": p["when"], "ring_id": p["ring_id"], "R": round(R, 1),
    "exit1": exit1, "leg": leg, "exit_deg": exit_deg, "exit_ok": exit_ok,
    "states": res.states(), "reasons": sorted({x for x in res.reasons if x}),
    "active_s": round(sum(res.active) * S.DT, 1),
    "v_commit_mph": round(res.v[i_commit] / 0.44704, 1) if i_commit is not None else None,
    "v_gate_mph": round(vgate / 0.44704, 1),
    "err_rms": round(float(np.sqrt(np.mean(np.square(errs)))), 2) if errs else None,
    "err_p95": round(float(np.percentile(errs, 95)), 2) if errs else None,
    "err_max": round(float(np.max(errs)), 2) if errs else None,
    "max_accel": round(res.max_out_accel, 2), "max_jerk": round(res.max_out_jerk, 2),
    "max_rate_dps": round(res.max_rate_dps, 1), "odbc_clip_frames": res.odbc_clip_frames,
    "panda_violations": res.panda_violations, "cap_frames": res.cap_frames,
    "max_wheel_accel": round(res.max_wheel_accel, 2),
    "lap_alert": rbt.ALERT_LAP in res.alerts, "handback_alert": rbt.ALERT_HANDBACK in res.alerts,
  }


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument("--offset", type=float, default=0.0, help="misplace the mapped ring by this many m (east)")
  ap.add_argument("--json", type=str, default="")
  ap.add_argument("--ring-cap", action="store_true", help="NAPRoundaboutCap20: 4.0 m/s^2 and its ~20 mph gate")
  a = ap.parse_args()
  rows = []
  for p in load_passes():
    for cap in (True, False):
      m = replay_pass(p, cap_speed=cap, ring_offset_m=a.offset, ring_cap=a.ring_cap)
      m["speed"] = "capped" if cap else "as_driven"
      rows.append(m)
  hdr = ("idx set when ring R speed v_commit gate states reasons exit_ok err_rms err_p95 err_max " +
         "accel jerk rate clip viol cap_frames wheel_accel").split()
  print(" | ".join(hdr))
  for m in rows:
    print(" | ".join(str(x) for x in (
      m["idx"], m["set"], m["when"], m["ring_id"], m["R"], m["speed"], m["v_commit_mph"], m["v_gate_mph"],
      ">".join(m["states"]), ",".join(m["reasons"]), m["exit_ok"], m["err_rms"], m["err_p95"], m["err_max"],
      m["max_accel"], m["max_jerk"], m["max_rate_dps"], m["odbc_clip_frames"], m["panda_violations"],
      m["cap_frames"], m["max_wheel_accel"])))
  if a.json:
    Path(a.json).write_text(json.dumps(rows, indent=1))


if __name__ == "__main__":
  main()
