"""Early slow for sharp, low-speed turns: the model starts the slowdown, our curve ceiling stays the backstop.

Pre-AP, NAPTurnModelEarlySlow (default On), part of the NAP model-speed blend path (NAPModelSpeed on).

Dec 4-8 drives (109 segments, 146 km, comma "Crumbly Cheddar" model): the model sees a sharp low-speed
turn 7-8 s ahead and its plan matches the speed Justin carries through it, while our curve ceiling only
sees the bend as it is being drawn. The blend's existing corner allowance is "at most 10 mph under the
limit", which is nothing at 15-30 mph. This module lets the model's own braking start the slowdown early
and a little firmer, only when all of these hold:

  * the car is slow (<= V_MAX_MS) and the model's path ahead shows a tight turn: |curvature| >= K_TIGHT
    (radius <= 100 m) within HORIZON_S, and at the current speed that turn would ask >= LAT_MIN_MS2.
    Every highway bend in the data has a radius over 220 m, every low-speed turn is under 25 m, so the
    threshold has a 2x margin on both sides;
  * the model's filtered action accel (low-pass tau 1 s) has been under A_ENTER (-0.5 m/s^2) for ENTER_S
    (1 s) while the gate was open, and the model's near-term speed plan agrees (it sits under the car's
    speed inside PLAN_AGREE_S). The far-horizon plan is never read on its own;
  * nothing owns the pedal: no lead, no live or held gap lock, no roundabout, no gas press, long control on.

Output is a ceiling <= 0 that is only ever min()'d with the command (never adds accel):
  * no firmer than A_MAX (-1.0 m/s^2: all regen on this car; regen is ~-1.5 at 10-22 mph and fades below);
  * jerk limited, JERK_IN 0.7 m/s^3 in, JERK_OUT 1.0 m/s^3 out;
  * never below the corner speed of our own bend table (curve_speed_for_curvature, floor 6 m/s, which
    follows NAPCurveSpeedScale) for the tightest point of the path: the model may start the slowdown
    earlier, it may not take the car lower than our own corner speed. The curve ceiling (curve follow /
    preview, emergency tier) is unchanged and still min()'d separately, so it is always the backstop.

It releases when the gate closes (path straight again), when the filtered accel is above A_EXIT for
EXIT_S, or at the floor, ramping the ceiling back up at JERK_OUT.

Off (NAPTurnModelEarlySlow = 0) is the previous behavior exactly. ``step()`` never raises.
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass

from openpilot.selfdrive.controls.lib.curve_max_hold import curve_speed_for_curvature

PARAM_KEY = "NAPTurnModelEarlySlow"

V_MAX_MS = 15.0             # 33.6 mph: the three sharp turns in the data were driven at 5-31 mph
K_TIGHT = 0.01              # 1/m: radius <= 100 m
HORIZON_S = 8.0             # look this far down the model path
LAT_MIN_MS2 = 1.0           # the turn would ask at least this at the current speed
LP_TAU_S = 1.0
A_ENTER = -0.5              # filtered model accel that counts as clearly braking
ENTER_S = 1.0               # ... for this long, with the gate open
A_EXIT = -0.2
EXIT_S = 1.0
PLAN_AGREE_S = 5.6          # the model's speed plan must be under the car's speed inside this horizon
PLAN_AGREE_MS = 0.5
A_MAX = 1.0                 # m/s^2, deepest ceiling this module will ask for
JERK_IN = 0.7               # m/s^3
JERK_OUT = 1.0
FLOOR_BAND_MS = 0.25
LOG_PERIOD_S = 0.5

STATE_IDLE = 0
STATE_ARMED = 1             # gate open, waiting for the persisted braking request
STATE_ON = 2                # a ceiling is applied
STATE_RELEASE = 3           # ramping back up


def turn_param_enabled(params) -> bool:
  """Default On. Only an explicit False (param 0) turns it off; a missing key or a failing read keeps it on."""
  try:
    return params.get_bool(PARAM_KEY) is not False
  except Exception:
    return True


@dataclass
class TurnInputs:
  dt: float
  v_ego: float
  a_cmd: float                 # the lead-free command this cycle (the ceiling only min()s it)
  a_model: float               # modelV2.action.desiredAcceleration
  blocked: str = ""            # lead / gap_lock / roundabout / gas / long_off: input ignored ("no_limit" is fine)
  ts: tuple = ()               # model path times, s
  ks: tuple = ()               # signed path curvature, 1/m
  t_plan: tuple = ()           # model speed plan times, s
  v_plan: tuple = ()           # model speed plan, m/s


@dataclass
class TurnOutput:
  a_ceiling: float | None = None
  state: int = STATE_IDLE
  k_max: float = 0.0
  v_floor: float = 0.0
  gate: bool = False
  af: float = 0.0


def path_gate(v: float, ts, ks) -> tuple[bool, float, float]:
  """(tight turn ahead, k_max, corner floor speed) from the model path."""
  if v <= 0.0 or v > V_MAX_MS or not ts or len(ts) != len(ks):
    return False, 0.0, 0.0
  k_max = 0.0
  v_floor = math.inf
  for t, k in zip(ts, ks, strict=True):
    t = float(t)
    k = abs(float(k))
    if not (math.isfinite(t) and math.isfinite(k)) or t < 0.0 or t > HORIZON_S:
      continue
    if k >= K_TIGHT:
      k_max = max(k_max, k)
      vc = curve_speed_for_curvature(k)
      if vc is not None:
        v_floor = min(v_floor, vc)
  if k_max < K_TIGHT or not math.isfinite(v_floor):
    return False, k_max, 0.0
  return (v * v * k_max >= LAT_MIN_MS2), k_max, float(v_floor)


def plan_agrees(v: float, t_plan, v_plan) -> bool:
  """The model's near-term speed plan is under the car's speed (not an accel blip on its own)."""
  if not t_plan or len(t_plan) != len(v_plan):
    return False
  for t, vp in zip(t_plan, v_plan, strict=True):
    if float(t) <= PLAN_AGREE_S and float(vp) < v - PLAN_AGREE_MS:
      return True
  return False


class TurnEarlySlow:
  def __init__(self) -> None:
    self.reset()

  def reset(self) -> None:
    self.af = 0.0
    self._primed = False
    self.t_on = 0.0
    self.t_off = 0.0
    self.on = False
    self.ceiling: float | None = None
    self.last = TurnOutput()

  def _floored(self, a: float, v: float, v_floor: float) -> float | None:
    """a while above the floor, hold (0) at it, nothing below it (the same shape as the blend's floor)."""
    c = min(0.0, self.ceiling if self.ceiling is not None else 0.0)
    if v - c * c / (2.0 * JERK_OUT) > v_floor:
      return min(0.0, a)
    if v < v_floor - FLOOR_BAND_MS:
      return None
    return 0.0

  def _ramp(self, target: float, a_cmd: float, jerk_down: float, jerk_up: float, dt: float) -> float:
    c = self.ceiling
    if c is None:
      c = float(a_cmd)  # start where the command is: no step on entry
    return float(min(max(target, c - jerk_down * dt), c + jerk_up * dt))

  def step(self, x: TurnInputs) -> TurnOutput:
    try:
      return self._step(x)
    except Exception:
      self.reset()
      return self.last

  def _step(self, x: TurnInputs) -> TurnOutput:
    dt = max(0.0, float(x.dt))
    v = max(0.0, float(x.v_ego))
    if x.blocked not in ("", "no_limit"):
      self.reset()
      return self.last
    am = float(x.a_model)
    am = am if math.isfinite(am) else 0.0
    if not self._primed:
      self.af = am
      self._primed = True
    else:
      self.af += (am - self.af) * min(1.0, dt / LP_TAU_S)

    gate, k_max, v_floor = path_gate(v, x.ts, x.ks)
    braking = self.af < A_ENTER and plan_agrees(v, x.t_plan, x.v_plan)
    if not self.on:
      self.t_on = self.t_on + dt if (gate and braking) else 0.0
      if self.t_on >= ENTER_S:
        self.on = True
        self.t_off = 0.0
    else:
      releasing = (not gate) or self.af > A_EXIT
      self.t_off = self.t_off + dt if releasing else 0.0
      if self.t_off >= EXIT_S or not gate:
        self.on = False
        self.t_on = 0.0

    target = None
    if self.on and gate:
      target = self._floored(max(self.af, -A_MAX), v, v_floor)
    a_cmd = float(x.a_cmd)
    if target is not None:
      self.ceiling = self._ramp(min(float(target), 0.0), a_cmd, JERK_IN, JERK_OUT, dt)
      state = STATE_ON
    elif self.ceiling is not None:
      self.ceiling = self._ramp(max(a_cmd, 0.0) + 1.0, a_cmd, JERK_IN, JERK_OUT, dt)
      state = STATE_RELEASE
      if self.ceiling >= a_cmd:
        self.ceiling = None
        state = STATE_IDLE
    else:
      state = STATE_ARMED if gate else STATE_IDLE
    self.last = TurnOutput(a_ceiling=self.ceiling, state=state, k_max=k_max, v_floor=v_floor, gate=gate, af=self.af)
    return self.last


def format_log_line(t: float, x: TurnInputs, out: TurnOutput, a_final: float) -> str:
  """One qlog line (errorLogMessage via cloudlog.error, same route as napmodelspeed)."""
  def r(v, n=2):
    try:
      f = float(v)
    except (TypeError, ValueError):
      return None
    return round(f, n) if math.isfinite(f) else None
  rec = {"t": r(t), "st": int(out.state), "v": r(x.v_ego), "am": r(x.a_model, 3), "af": r(out.af, 3),
         "ceil": r(out.a_ceiling, 3), "cmd": r(x.a_cmd, 3), "out": r(a_final, 3), "kmax": r(out.k_max * 1e4, 0),
         "vf": r(out.v_floor), "gate": int(bool(out.gate))}
  return "napturnslow " + json.dumps(rec, separators=(",", ":"))
