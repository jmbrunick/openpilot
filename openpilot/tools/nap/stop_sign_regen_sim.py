#!/usr/bin/env python3
"""Closed-loop approach to a mapped stop sign on this car's regen-only longitudinal.

The blend (nap_model_speed) runs as in the planner: the lead-free command is NAP's
map-limit tracking, the stopmapd input is a mapped stop line (map_lead when trusted),
and the model's plan shows a stop at the line once it is inside its horizon. The car
delivers min(ask, regen available at that speed): Justin's Nov-Dec drives at a max-regen
ask. The max-regen prompt is the carcontroller's RegenDecelMonitor rule. The driver
brakes once the prompt shows (or at the line).

  tools/nap/stop_sign_regen_sim.py            table for 25 / 35 / 45 / 55 mph
"""
from __future__ import annotations

import sys

import numpy as np

from openpilot.selfdrive.controls.lib import nap_model_speed as nms
from openpilot.selfdrive.controls.lib.nap_model_speed import MPH, NODE_STOP, BlendInputs, ModelSpeedBlend
from openpilot.selfdrive.mapd.constants import LOOKAHEAD_NORMAL, map_accel_a_ms2, map_brake_a_ms2
from openpilot.selfdrive.mapd.map_speed_policy import map_track_accel_ms2, map_track_decel_ms2
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.nap_stopmap.store import lead_reach
from openpilot.selfdrive.nap_stopmap.stopmapd import LEAD_STABLE_S

DT = 0.05
T_PLAN = tuple(ModelConstants.T_IDXS)
# Regen delivered at a max-regen ask vs speed (mph -> m/s^2), all.pkl Nov 12 - Dec 2:
# median below 10 mph, p10 above.
REGEN_MPH = [0.0, 2.2, 3.3, 5.6, 8.4, 13.0, 19.0, 28.0, 45.0, 67.0]
REGEN_A = [0.0, 0.15, 0.31, 0.71, 1.21, 1.52, 1.49, 1.51, 1.48, 1.32]
MODEL_HORIZON_S = 9.0     # the plan shows the stop once the line is inside ~9 s at the current speed
PROMPT_DWELL_S = 0.8      # carcontroller RegenDecelMonitor
PROMPT_MIN_V = 2.0
PROMPT_SHORTFALL = 0.35
PROMPT_ASK = -0.5


def regen_avail(v: float) -> float:
  return float(np.interp(v / MPH, REGEN_MPH, REGEN_A))


def nap_cmd(v: float, lim: float) -> float:
  a = map_track_decel_ms2(v, lim, map_brake_a_ms2(LOOKAHEAD_NORMAL))
  if a is not None:
    return float(a)
  a = map_track_accel_ms2(v, lim, map_accel_a_ms2(LOOKAHEAD_NORMAL, 1), accel_level=1)
  return 0.0 if a is None else float(a)


def stop_plan(v: float, d: float):
  a = v * v / (2.0 * max(d, 1.0))
  return tuple(max(0.0, v - a * t) for t in T_PLAN)


def approach(v0_mph: float, d0: float = 600.0, map_lead: bool = True, model_intent: bool = True) -> dict:
  """d0: metres to the stop line at the start. Returns the profile summary."""
  b = ModelSpeedBlend()
  v, x, lim = v0_mph * MPH, 0.0, v0_mph * MPH
  a_prev = 0.0
  start_d = None
  peak_ask = peak_dec = peak_jerk = 0.0
  prompt_t = 0.0
  prompt_at = None
  v_at_handoff = None
  t = 0.0
  trace = []
  trusted_t = 0.0
  while t < 120.0:
    d_line = d0 - x
    if d_line <= 0.0 or v < 0.05:
      break
    intent = model_intent and d_line <= max(v * MODEL_HORIZON_S, 25.0)
    vp = stop_plan(v, d_line) if intent else tuple(v for _ in T_PLAN)
    a_cmd = nap_cmd(v, lim)
    trusted_t = trusted_t + DT if (map_lead and d_line <= lead_reach(v)) else 0.0   # stopmapd trust reach + LeadGate
    x_in = BlendInputs(dt=DT, v_ego=v, v_limit=lim, a_cmd=a_cmd, a_model=-0.4 if intent else 0.0,
                       t_plan=T_PLAN, v_plan=vp, node_kind=NODE_STOP, node_dist=d_line + nms.STOPLINE_M,
                       map_lead=trusted_t >= LEAD_STABLE_S)
    out = b.step(x_in)
    ask = a_cmd if out.a_ceiling is None else min(a_cmd, out.a_ceiling)
    a = max(ask, -regen_avail(v)) if ask < 0 else ask
    if start_d is None and ask < a_cmd - 0.05:
      start_d = d_line
    peak_ask = min(peak_ask, ask)
    peak_dec = min(peak_dec, a)
    peak_jerk = max(peak_jerk, abs(a - a_prev) / DT) if t > 0 else 0.0
    a_prev = a
    if v_at_handoff is None and d_line <= nms.HANDOFF_M:
      v_at_handoff = v
    short = (a - ask) >= PROMPT_SHORTFALL and ask <= PROMPT_ASK and v >= PROMPT_MIN_V
    prompt_t = prompt_t + DT if short else max(0.0, prompt_t - DT)
    if prompt_at is None and prompt_t >= PROMPT_DWELL_S:
      prompt_at = (d_line, v)
    trace.append((t, d_line, v, ask, a, out.why))
    v = max(0.0, v + a * DT)
    x += v * DT
    t += DT
  return {"v0_mph": v0_mph, "start_d": start_d, "peak_ask": peak_ask, "peak_decel": peak_dec, "peak_jerk": peak_jerk,
          "v_handoff_mph": None if v_at_handoff is None else v_at_handoff / MPH,
          "prompt": None if prompt_at is None else (prompt_at[0], prompt_at[1] / MPH),
          "v_line_mph": v / MPH, "trace": trace}


def main(argv: list[str]) -> int:
  for lead in (True, False):
    print("map-led approach" if lead else "model intent only (no map lead)")
    for mph in (25, 35, 45, 55):
      r = approach(mph, map_lead=lead)
      p = r["prompt"]
      print(f"  {mph} mph: starts {r['start_d']:.0f} m out, peak ask {r['peak_ask']:.2f}, peak decel {r['peak_decel']:.2f} m/s^2," +
            f" peak jerk {r['peak_jerk']:.2f} m/s^3, {r['v_handoff_mph']:.1f} mph at {nms.HANDOFF_M:.0f} m," +
            f" max-regen prompt {'-' if p is None else f'{p[0]:.0f} m / {p[1]:.1f} mph'}, {r['v_line_mph']:.1f} mph at the line")
  return 0


if __name__ == "__main__":
  raise SystemExit(main(sys.argv[1:]))
