#!/usr/bin/env python3
"""Replay the NAP model-speed blend (selfdrive/controls/lib/nap_model_speed.py) on Justin's drives.

Input is the per-sample context the exp-mode comparison built from his qlogs
(Nov 12 - Dec 2, 2026; ``exp_mode_compare/ctx.pkl`` + ``stops.json``): the
model's ``desiredAcceleration`` and planned speeds at 1-10 s (2 Hz), the map
limit, radar lead, roundabout / curve / limit-drop context and the OSM signal
and stop nodes along his tracks.

The REAL module runs at 20 Hz (model inputs held between 2 Hz samples). NAP's
own lead-free command is the planner's real map-limit tracking
(``map_track_decel_ms2`` / ``map_track_accel_ms2`` at NAPMapSpeedAccel 1).
A lead, a pedal, a disengagement or an invalid limit hands the simulated speed
back to the actual speed (lead follow keeps precedence).

Scenarios:
  shipped   stock Experimental Mode: v integrates min(NAP command, raw model accel)
  blend     this module, nap-alpha today (no signal map layer), camera silent: every stop request is
            unverified, so this is the phantom-rejection side (camera verdicts: stop_verify_eval.py)
  blend_map this module with the mapped signal / stop nodes (stop-line match verifies; needs the map layer)
  blend_tau3 sensitivity: blend, with the model assumed to see the simulated speed (3 s gap closing)

Usage: model_speed_replay.py /path/to/exp_mode_compare [--out summary.json]
"""
import argparse
import collections
import json
import os
import pickle
import sys
import time

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", ".."))
from openpilot.selfdrive.controls.lib.nap_model_speed import (
  NODE_SIGNAL, NODE_STOP, STATE_ON, BlendInputs, ModelSpeedBlend,
)
from openpilot.selfdrive.mapd.constants import LOOKAHEAD_NORMAL, map_accel_a_ms2, map_brake_a_ms2
from openpilot.selfdrive.mapd.map_speed_policy import map_track_accel_ms2, map_track_decel_ms2
import itertools

A_CLIMB = map_accel_a_ms2(LOOKAHEAD_NORMAL, 1)  # NAPMapSpeedAccel = 1
A_BRAKE = map_brake_a_ms2(LOOKAHEAD_NORMAL)

MPH = 2.23694
TV = (1.0, 2.0, 3.0, 4.0, 6.0, 8.0, 10.0)
SUB_DT = 0.05


def load(d):
  X = pickle.load(open(os.path.join(d, "ctx.pkl"), "rb"))
  def c(k):
    return X["c_" + k]
  X["vm"] = np.c_[c("vm1"), c("vm2"), c("vm3"), c("vm4"), c("vm6"), c("vm8"), c("vm10")]
  da = X["dist_ahead"]
  sig, stp = np.asarray(da["signal"]), np.asarray(da["stop"])
  X["node_d"] = np.minimum(sig, stp)
  X["node_k"] = np.where(sig <= stp, NODE_SIGNAL, NODE_STOP)
  X["stops"] = json.load(open(os.path.join(d, "stops.json")))
  return X


def lead_free_cmd(lim, vs):
  """NAP's own limit tracking: the real Accel-1 climb / map brake (planner map_track_*), 0 in the deadband."""
  a = map_track_decel_ms2(vs, lim, A_BRAKE)
  if a is not None:
    return float(a)
  a = map_track_accel_ms2(vs, lim, A_CLIMB, accel_level=1)
  return 0.0 if a is None else float(a)


class Sim:
  def __init__(self, X, mode, cam=None):
    self.X, self.mode = X, mode
    self.b = ModelSpeedBlend()
    self.cam = None if cam is None else (lambda i: cam(i, self.b.v_req))  # stopverifyd answers (sample, request)

  def inputs(self, i, vs, a_cmd, lim):
    X = self.X
    a_model = float(np.nan_to_num(X["mA"][i]))
    if self.mode == "blend_tau3":
      # Sensitivity: the logged model saw the ACTUAL speed. Assume it would ask to close the gap to it in 3 s.
      a_model += (float(X["v"][i]) - vs) / 3.0
    vp = X["vm"][i]
    t_plan, v_plan = (TV, tuple(float(x) for x in vp)) if np.isfinite(vp).all() else ((), ())
    nk = nd = None
    if self.mode == "blend_map" and np.isfinite(X["node_d"][i]):
      nk, nd = str(X["node_k"][i]), float(X["node_d"][i])
    return BlendInputs(
      dt=SUB_DT, v_ego=vs, v_limit=lim, a_cmd=a_cmd, a_model=a_model,
      t_plan=t_plan, v_plan=v_plan, blocked="roundabout" if X["rb"][i] else "",
      curve=bool(X["curve_lat"][i] > 1.5 or X["kap_ahead"][i] > 0.02), limit_drop=bool(X["limdrop"][i]),
      node_kind=nk, node_dist=nd, **(self.cam(i) if self.cam else {}),
    )

  def step(self, i, dt, vs, lim, node_shift=0.0):
    """Advance one log sample (dt s) at 20 Hz.

    node_shift: sim-vs-actual position offset (m) added to the mapped node distance.
    Returns (v, a_last, why, indication, should_stop, distance travelled).
    """
    n = max(1, int(round(dt / SUB_DT)))
    a = 0.0
    out = None
    X = self.X
    trav = 0.0
    for _ in range(n):
      a_cmd = lead_free_cmd(lim, vs)
      if self.mode == "shipped":
        a = min(a_cmd, float(np.nan_to_num(X["mA"][i])))
      else:
        x = self.inputs(i, vs, a_cmd, lim)
        if x.node_dist is not None:
          x.node_dist = max(0.0, x.node_dist + node_shift - trav)
        out = self.b.step(x)
        a = a_cmd if out.a_ceiling is None else min(a_cmd, out.a_ceiling)
      vs = max(0.0, vs + a * (dt / n))
      trav += vs * (dt / n)
    if out is None:
      return vs, a, "", 0, False, trav
    return vs, a, out.why, out.indication, out.should_stop, trav


def run_drives(X, mode):
  t, v, dt, drive = X["t"], X["v"], X["dt"], X["drive"]
  N = len(t)
  vs_arr, a_arr, why = v.copy(), np.zeros(N), [""] * N
  sim = None
  for i in range(1, N):
    if drive[i] != drive[i - 1] or not X["la"][i] or X["driver"][i] or X["lead"][i] or not X["limv"][i]:
      vs_arr[i] = v[i]
      sim = None
      continue
    if sim is None:
      sim = Sim(X, mode)
      vs_arr[i - 1] = v[i - 1]
    vs_arr[i], a_arr[i], why[i], _, _, _ = sim.step(i, dt[i], vs_arr[i - 1], float(X["lim"][i]))
  return vs_arr, a_arr, why


def runs(X, mask, gap=2.0, minlen=2.0):
  t, drive = X["t"], X["drive"]
  idx = np.where(mask)[0]
  ev = []
  if not len(idx):
    return ev
  st = pr = idx[0]
  for j in idx[1:]:
    if drive[j] != drive[pr] or t[j] - t[pr] > gap:
      ev.append((st, pr))
      st = j
    pr = j
  ev.append((st, pr))
  return [(a, b) for a, b in ev if t[b] - t[a] >= minlen]


def open_road_mask(X):
  v, lim = X["v"], X["lim"]
  m = X["la"] & X["limv"] & (v > 10) & (np.abs(v - lim) * MPH < 4) & ~X["lead"] & ~X["rb"] & ~X["limdrop"] \
    & ~X["driver"] & ~X["blink"] & (X["curve_lat"] < 1.5)
  for k in ("signal", "stop", "yield", "rail"):
    m &= ~(X["dist_ahead"][k] < 350)
  return m


def reversals_per_h(X, a, mask):
  idx = np.where(mask & (np.abs(a) > 0.3))[0]
  flips = 0
  for p, q in itertools.pairwise(idx):
    if X["drive"][p] == X["drive"][q] and np.sign(a[p]) != np.sign(a[q]):
      flips += 1
  hours = float(X["dt"][mask].sum() / 3600.0)
  return round(flips / max(hours, 1e-9), 1)


def approach(X, i_end, mode, stop_at=None, lim_override=None):
  """Forced-engaged approach from 25 s before i_end. Lead samples hand back to actual speed."""
  t, v, s, drive = X["t"], X["v"], X["s"], X["drive"]
  w = np.where((drive == drive[i_end]) & (t >= t[i_end] - 25) & (t <= t[i_end] + 3))[0]
  lim0 = float(X["lim"][w[0]]) if X["limv"][w[0]] else float(v[w[0]])
  if lim_override is not None:
    lim0 = lim_override
  sim = Sim(X, mode)
  vs = float(v[w[0]])
  vmin = vs
  ss = 0.0
  first = {}
  for k in range(1, len(w)):
    i = w[k]
    if X["lead"][i]:
      vs = float(v[i])
      sim.b.reset()
      ss = float(s[i] - s[w[0]])
      continue
    sa = float(s[i - 1] - s[w[0]])
    vs, _a, why, ind, _stop, trav = sim.step(i, float(X["dt"][i]), vs, lim0, node_shift=sa - ss)
    ss += trav
    vmin = min(vmin, vs)
    for key in ("map_stop", "cam_stop", "uncorr", "curve", "limit_drop", "rejected"):
      if why.startswith(key) and key not in first:
        first[key] = float(t[i_end] - t[i])
    if ind and "ind" not in first:
      first["ind"] = float(t[i_end] - t[i])
    if stop_at is not None:
      if vs < 0.5:
        return {"res": "stopped", "margin_m": round(float(stop_at - ss), 1), "first": first, "vmin": vmin}
      if ss > stop_at:
        return {"res": "overran", "v_mph": round(vs * MPH, 1), "first": first, "vmin": vmin}
  # Drop below min(start speed, limit): a start above the limit braking back to it is NAP, not the model.
  ref = min(float(v[w[0]]), lim0)
  return {"res": "none", "drop_mph": round(float(max(0.0, ref - vmin) * MPH), 1),
              "drop_from_start_mph": round(float((v[w[0]] - vmin) * MPH), 1), "first": first, "vmin": vmin}


def stage_timing(X, S, mode, cam=None):
  """Open-loop on the actual speed: when would each stage first fire on this stop approach?"""
  t, v, drive = X["t"], X["v"], X["drive"]
  i0 = S["i_stop"]
  w = np.where((drive == drive[i0]) & (t >= t[i0] - 30) & (t <= t[i0]))[0]
  b = ModelSpeedBlend()
  first = {}
  for i in w[1:]:
    lim = float(X["lim"][i]) if X["limv"][i] else max(float(v[i]), 1.0)
    vs = float(v[i])
    n = max(1, int(round(float(X["dt"][i]) / SUB_DT)))
    sim = Sim(X, mode, cam)
    sim.b = b
    for _ in range(n):
      x = sim.inputs(i, vs, lead_free_cmd(lim, vs), lim)
      x.blocked = ""
      out = b.step(x)
    for key in ("map_stop", "cam_stop", "stopped", "rejected"):
      if out.why.startswith(key) and key not in first:
        first[key] = {"s_before": round(float(t[i0] - t[i]), 1), "v_mph": round(vs * MPH, 1)}
    if out.verify_req and "request" not in first:
      first["request"] = {"s_before": round(float(t[i0] - t[i]), 1), "v_mph": round(vs * MPH, 1)}
    if out.verify_state in (2, 3, 4) and "verified" not in first:
      first["verified"] = {"s_before": round(float(t[i0] - t[i]), 1), "v_mph": round(vs * MPH, 1), "why": out.verify_why}
    if out.state == STATE_ON and "on" not in first:
      first["on"] = {"s_before": round(float(t[i0] - t[i]), 1), "v_mph": round(vs * MPH, 1)}
  return first


def main():
  ap = argparse.ArgumentParser()
  ap.add_argument("data_dir")
  ap.add_argument("--out", default=None)
  args = ap.parse_args()
  X = load(args.data_dir)
  t, v, lim, dt = X["t"], X["v"], X["lim"], X["dt"]
  om = open_road_mask(X)
  miles = float((v * dt)[om].sum() / 1609.34)
  R = {"open_road_miles": round(miles, 1), "open_road_hours": round(float(dt[om].sum() / 3600), 2)}
  SIM = {}
  for mode in ("shipped", "blend", "blend_map", "blend_tau3"):
    t0 = time.monotonic()
    vs, a, why = run_drives(X, mode)
    SIM[mode] = (vs, a, why)
    r = {}
    for x in (5, 10, 15):
      ev = runs(X, om & ((lim - vs) * MPH >= x))
      r[f"ge{x}"] = {"n": len(ev), "seconds": round(float(sum(t[b] - t[a_] for a_, b in ev))),
                         "per100mi": round(len(ev) / miles * 100, 1)}
    r["hold_std_mph"] = round(float(np.std((lim - vs)[om]) * MPH), 2)
    r["reversals_per_h"] = reversals_per_h(X, a, om)
    j = np.diff(a) / np.maximum(dt[1:], 1e-3)
    jm = om[1:] & om[:-1] & (dt[1:] > 0)
    r["jerk_rms"] = round(float(np.sqrt(np.mean(j[jm] ** 2))), 3)
    if mode != "shipped":
      r["why_open_road_s"] = {k: round(float(dt[om & (np.array(why) == k)].sum())) for k in set(why) if k}
      ev5 = runs(X, om & ((lim - vs) * MPH >= 5))
      r["events_ge5"] = [{
        "when": time.strftime("%b %d %I:%M:%S %p", time.localtime(t[a_])), "dur": round(float(t[b] - t[a_]), 1),
        "max_def_mph": round(float(np.max((lim - vs)[a_:b + 1]) * MPH), 1), "road": str(X["road"][a_]),
        "why": collections.Counter(why[a_:b + 1]).most_common(2)} for a_, b in ev5]
    r["runtime_s"] = round(time.monotonic() - t0, 1)
    R[mode] = r
    print(mode, json.dumps({k: r[k] for k in r if k != "events_ge5"}), flush=True)

  # Green-light passes (signal passage at >= 15 mph, no lead): speed drop, closed loop.
  gp = collections.defaultdict(list)
  for (d_, _j, k_, ic, sc, _md) in X["passages"]:
    if k_ != "signal":
      continue
    w = np.where((X["drive"] == d_) & (np.abs(X["s"] - sc) < 40))[0]
    if len(w) and v[w].min() * MPH >= 15 and not X["lead"][w].any():
      for mode in ("shipped", "blend", "blend_map"):
        gp[mode].append(approach(X, ic, mode)["drop_mph"])
  R["green_passes"] = {m: dict(n=len(x), **{f"drop_ge{k}": int((np.array(x) >= k).sum()) for k in (5, 10, 15)})
                       for m, x in gp.items()}
  print("green", json.dumps(R["green_passes"]), flush=True)

  # Red-light / stop-sign stops: stage timing (open loop, actual speed) vs Justin's braking.
  st = collections.defaultdict(list)
  for S in X["stops"]:
    if S["cat"] not in ("signal", "stop_sign"):
      continue
    f = stage_timing(X, S, "blend_map")
    f0 = stage_timing(X, S, "blend")
    st[S["cat"]].append({"when": S["when"], "red": bool(S.get("sl_red")), "brake_onset_s": S.get("brake_onset_s"),
                             "with_map": f, "nap_alpha_today": f0})
  summ = {}
  for cat, L in st.items():
    def med(key, src="with_map", L=L):
      xs = [e[src][key]["s_before"] for e in L if key in e[src]]
      return {"n": len(xs), "median_s_before": round(float(np.median(xs)), 1) if xs else None}
    before = sum(1 for e in L if "verified" in e["with_map"] and e["brake_onset_s"] is not None
                 and e["with_map"]["verified"]["s_before"] > e["brake_onset_s"])
    summ[cat] = {"n": len(L), "request": med("request"), "map_verified": med("verified"), "map_stop": med("map_stop"),
                     "verified_before_braking": before, "nap_alpha_request": med("request", "nap_alpha_today"),
                     "nap_alpha_rejected": med("rejected", "nap_alpha_today"),
                     "nap_alpha_verified": med("verified", "nap_alpha_today")}
  R["stops"] = summ
  R["stops_detail"] = st
  print("stops", json.dumps(summ), flush=True)
  if args.out:
    json.dump(R, open(args.out, "w"), indent=1, default=str)


if __name__ == "__main__":
  main()
