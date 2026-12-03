"""NAP model-speed blend: Experimental Mode's model speed as ONE input to the unified controller (Pre-AP).

Stock Experimental Mode publishes ``aTarget = min(model.desiredAcceleration, MPC)``.
The model hovers around zero (median +0.02, p1..p99 -0.4..+0.44 m/s^2 on
Justin's Nov 12 - Dec 2 drives), so ``min()`` passes every small negative
and blocks every positive: speed walks down and never recovers. Replayed
over 235 open-road miles that is 22 sags of 15+ mph under the limit, some
lasting minutes (exp_mode_compare REPORT.md section 2).

On Pre-AP, with Experimental Mode on, the planner skips that ``min()`` and
this module runs instead. It turns the model into a smoothed, hysteretic,
jerk-limited accel CEILING (``min()`` with the lead-free command only):

- Feed: ``modelV2.action.desiredAcceleration`` (Crumbly Cheddar's action
  head, or the plan-derived value of older models) and the planned speed
  ``modelV2.velocity.x`` over ``ModelConstants.T_IDXS``. Stop intent = the
  planned speed in the 10 s horizon drops below max(1 m/s, 35 % of v).
  Its stop point is the plan integrated to the first sample under 1 m/s.
- Smoothing: low-pass tau = 1 s. The model only takes part after the
  filtered accel is below -0.3 for 1 s (or its stop point has matched a
  mapped stop line for 1 s); it releases after it is above -0.1 for 1 s
  with no stop intent. The ceiling is jerk limited (1.0 m/s^3, 1.5 in a
  confirmed stop), both on the way down and on the way back up.
- The model never adds positive accel: every ceiling is <= 0 and is only
  ever min()'d with NAP's command. Recovery to the limit is NAP's own
  climb (map limit / MAX tracking, NAPMapSpeedAccel unchanged).
- Corroboration gate, below the active limit (MAX after the map overlay):
  * none (no mapped node, red-light camera, curve, limit drop): at most
    5 mph under the limit, no firmer than -0.5 m/s^2, then hold;
  * curve forecast or limit drop ahead: down to -1.5 m/s^2 and at most
    10 mph under the limit (curve follow, glide and the map limit still own
    the corner and the new limit);
  * mapped signal / stop within max(150 m, 9 s): "prepare", no firmer than
    -0.8 m/s^2 and at most 10 mph under the limit;
  * confirmed stop (mapped node AND [plan stop point matches the stop line
    for 1 s, or the red-light camera, or stop intent held 2.5 s with its stop
    point not past the line + 20 m]): a stop
    profile to the mapped stop line (node - 10 m), <= 2.5 m/s^2, and the
    "Stopping for red light / stop sign" indication. After standstill it
    holds (shouldStop) until the driver resumes; it never launches the car.
- Precedence: a live or held lead, a roundabout (map funnel / template),
  long control off, a gas press or Gap Lock reset the module to idle and
  it outputs nothing (lead follow, Gap Lock and the ring code own those).

Everything is logged (``format_log_line``) at 2 Hz while Experimental Mode
is on so Crumbly Cheddar's inputs and the decisions can be reviewed.

With Experimental Mode off the planner never calls this module.
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass, field

MPH = 0.44704  # m/s per mph

# Tunables (exp_mode_compare/blend.py P, plus the task's corroboration rules).
LP_TAU_S = 1.0
ENTER_A = -0.3
ENTER_S = 1.0
EXIT_A = -0.1
EXIT_S = 1.0
STOP_INTENT_FRAC = 0.35
STOP_INTENT_MIN_MS = 1.0
STOP_INTENT_MIN_V = 2.0
STOP_PLAN_V = 1.0
CORR_RANGE_S = 9.0
CORR_RANGE_MIN_M = 150.0
STOPLINE_M = 10.0
CONSIST_ABS_M = 20.0
CONSIST_REL = 0.35
CONSIST_S = 1.0
PERSIST_STOP_S = 2.5
PERSIST_PAST_LINE_M = 20.0  # a held stop intent confirms only if its stop point is not past the mapped line
UNCORR_FLOOR_MPH = 5.0
PREPARE_FLOOR_MPH = 10.0
A_UNCORR = -0.5
A_PREPARE = -0.8
A_CORR = -1.5
A_STOP = -2.5
JERK = 1.0
JERK_STOP = 1.5
STANDSTILL_MS = 0.3
STOP_CREEP_MS = 3.0
A_STOP_CREEP = -0.4
STOP_HANDOFF_MS = 0.5
UNCONFIRM_S = 1.0
FLOOR_BAND_MS = 0.25
LOG_PERIOD_S = 0.5

STATE_OFF = 0        # Experimental Mode off / not Pre-AP (never published by the planner as active)
STATE_IDLE = 1       # watching, model not taking part
STATE_ON = 2         # model taking part (a ceiling is applied)
STATE_RELEASE = 3    # model released, ceiling ramping back up at the jerk limit
STATE_BLOCKED = 4    # lead / roundabout / gas / long off: input ignored

WHY = ("", "uncorr", "uncorr_hold", "curve", "limit_drop", "map_prepare", "map_prepare_hold",
       "map_stop", "cam_stop", "stopped", "release")
WHY_CODE = {w: i for i, w in enumerate(WHY)}

IND_NONE = 0
IND_RED_LIGHT = 1
IND_STOP_SIGN = 2

NODE_SIGNAL = "signal"
NODE_STOP = "stop"


@dataclass
class BlendInputs:
  dt: float
  v_ego: float
  v_limit: float                 # active limit / MAX the planner tracks, m/s (<= 0 = unknown)
  a_cmd: float                   # NAP's lead-free command this cycle (the ceiling only min()s it)
  a_model: float                 # modelV2.action.desiredAcceleration
  t_plan: tuple = ()             # s
  v_plan: tuple = ()             # m/s, modelV2.velocity.x
  blocked: str = ""              # non-empty: lead / roundabout / gas / long_off / gap_lock / no_limit
  curve: bool = False            # curve forecast binds (curve preview / follow, or path lat accel > 1.5)
  limit_drop: bool = False       # map limit drop ahead within the corroboration range
  node_kind: str | None = None   # NODE_SIGNAL / NODE_STOP from a map signal layer (None on nap-alpha today)
  node_dist: float | None = None # m to the mapped node
  red_light_cam: bool = False    # camera-confirmed red ahead


@dataclass
class BlendOutput:
  a_ceiling: float | None = None
  should_stop: bool = False
  indication: int = IND_NONE
  state: int = STATE_IDLE
  why: str = ""
  extra: dict = field(default_factory=dict)


def plan_stop_intent(v_ego: float, v_plan) -> tuple[bool, float]:
  """(stop intent, minimum planned speed) for one model frame."""
  if v_plan is None or len(v_plan) == 0:
    return False, math.nan
  vmin = min(float(x) for x in v_plan)
  intent = v_ego > STOP_INTENT_MIN_V and vmin < max(STOP_INTENT_MIN_MS, STOP_INTENT_FRAC * v_ego)
  return bool(intent), vmin


def plan_stop_distance(v_ego: float, t_plan, v_plan) -> float:
  """Distance (m) to the plan's first speed under 1 m/s, inf if none, nan if unusable."""
  if t_plan is None or v_plan is None or len(t_plan) == 0 or len(t_plan) != len(v_plan):
    return math.nan
  ts = [0.0] + [float(x) for x in t_plan]
  vs = [max(0.0, float(v_ego))] + [max(0.0, float(x)) for x in v_plan]
  if ts[1] <= 0.0:  # plan already starts at t = 0
    ts, vs = ts[1:], vs[1:]
  d = 0.0
  for k in range(1, len(ts)):
    d += 0.5 * (vs[k] + vs[k - 1]) * max(0.0, ts[k] - ts[k - 1])
    if vs[k] < STOP_PLAN_V:
      return d
  return math.inf


def stop_point_matches(stop_d: float, node_d: float | None) -> bool:
  if node_d is None or not math.isfinite(stop_d) or not math.isfinite(node_d):
    return False
  return abs(stop_d - (node_d - STOPLINE_M)) < max(CONSIST_ABS_M, CONSIST_REL * node_d)


class ModelSpeedBlend:
  """Stateful blend. ``step()`` never raises (the planner also wraps it)."""

  def __init__(self) -> None:
    self.reset()

  def reset(self) -> None:
    self.af = 0.0
    self.on = False
    self.t_on = 0.0
    self.t_off = 0.0
    self.stop_t = 0.0
    self.cons_t = 0.0
    self.ceiling: float | None = None
    self.stopped = False
    self.stopping = False
    self.unconfirmed_t = 0.0
    self.stop_kind: str | None = None
    self.last = BlendOutput(state=STATE_IDLE)
    self._primed = False

  def _ramp(self, target: float, a_cmd: float, jerk: float, dt: float) -> float:
    c = self.ceiling
    if c is None:
      c = float(a_cmd)  # start where the command is: no step on entry
    return float(min(max(target, c - jerk * dt), c + jerk * dt))

  def _floored(self, a: float, v: float, v_floor: float) -> float | None:
    """a while above the floor, hold (0) at it, nothing (None) below it.

    Anticipates the jerk-limited ramp back to 0 so the car settles at the floor
    instead of overshooting it. Below the floor (the limit just went up) the model
    may not hold the car down: NAP's own climb runs.
    """
    c = min(0.0, self.ceiling if self.ceiling is not None else 0.0)
    if v - c * c / (2.0 * JERK) > v_floor:
      return min(0.0, a)
    if v < v_floor - FLOOR_BAND_MS:
      return None
    return 0.0

  def step(self, x: BlendInputs) -> BlendOutput:
    dt = max(0.0, float(x.dt))
    v = max(0.0, float(x.v_ego))
    if x.blocked:
      self.reset()
      self.last = BlendOutput(state=STATE_BLOCKED, why=x.blocked)
      return self.last

    am = float(x.a_model) if math.isfinite(float(x.a_model)) else 0.0
    if not self._primed:
      self.af = am
      self._primed = True
    else:
      self.af += (am - self.af) * min(1.0, dt / LP_TAU_S)
    intent, vmin = plan_stop_intent(v, x.v_plan)
    if self.stopped:
      intent = True
    self.stop_t = self.stop_t + dt if intent else 0.0
    stop_d = plan_stop_distance(v, x.t_plan, x.v_plan) if intent else math.nan
    nd = None if x.node_dist is None else float(x.node_dist)
    node_in_range = x.node_kind in (NODE_SIGNAL, NODE_STOP) and nd is not None and math.isfinite(nd) and \
      nd >= 0.0 and nd < max(CORR_RANGE_MIN_M, v * CORR_RANGE_S)
    cons = node_in_range and stop_point_matches(stop_d, nd)
    self.cons_t = self.cons_t + dt if cons else 0.0

    # Hysteresis: enter on a sustained decel request (or a matched stop line), leave on a sustained release.
    if not self.on:
      self.t_on = self.t_on + dt if self.af < ENTER_A else 0.0
      if self.t_on >= ENTER_S or self.cons_t >= CONSIST_S:
        self.on = True
        self.t_off = 0.0
    elif not self.stopped:
      # A confirmed stop below 2 m/s has no fresh intent to read; it keeps going to the line.
      releasing = self.af > EXIT_A and not intent and not (self.stopping and v <= STOP_INTENT_MIN_V)
      self.t_off = self.t_off + dt if releasing else 0.0
      if self.t_off >= EXIT_S:
        self.on = False
        self.t_on = 0.0
        self.stop_kind = None
        self.stopping = False

    lim = float(x.v_limit)
    why = ""
    target = None
    jerk = JERK
    indication = IND_NONE
    should_stop = False
    if self.on:
      persist = (self.stop_t >= PERSIST_STOP_S and nd is not None and math.isfinite(stop_d)
                 and stop_d <= nd + PERSIST_PAST_LINE_M)
      confirmed = node_in_range and (self.cons_t >= CONSIST_S or x.red_light_cam or persist)
      if confirmed and nd is not None:
        self.unconfirmed_t = 0.0
      elif self.stopping and v > STOP_INTENT_MIN_V:
        # Above 2 m/s a stop stays committed only while it stays confirmed (a green the model
        # turns back from releases it); below that the stop is finished.
        self.unconfirmed_t += dt
        if self.unconfirmed_t >= UNCONFIRM_S:
          self.stopping = False
          self.stop_kind = None
      if self.stopped or self.stopping or (confirmed and nd is not None):
        if not (self.stopped or self.stopping):
          self.stop_kind = x.node_kind
        self.stopping = True
        d_line = max((nd if nd is not None else 0.0) - STOPLINE_M, 4.0)
        a_line = -v * v / (2.0 * d_line)
        if v < STOP_CREEP_MS:
          a_line = min(a_line, A_STOP_CREEP)  # finish the stop instead of creeping up to the line
        target = max(a_line, A_STOP) if not self.stopped else A_STOP
        jerk = JERK_STOP
        why = "stopped" if self.stopped else "map_stop"
        if v < STANDSTILL_MS:
          self.stopped = True
          why = "stopped"
        should_stop = self.stopped or v < STOP_HANDOFF_MS  # longcontrol's stopping state finishes it
        indication = IND_STOP_SIGN if self.stop_kind == NODE_STOP else IND_RED_LIGHT
      elif node_in_range:
        target = self._floored(max(self.af, A_PREPARE), v, lim - PREPARE_FLOOR_MPH * MPH)
        why = "map_prepare" if (target is not None and target < 0.0) else "map_prepare_hold"
      elif x.curve or x.limit_drop:
        # NAP's curve follow / glide and map limit own the corner and the new limit (they are in a_cmd);
        # the model only adds an earlier lift, down to 10 mph under the limit.
        target = self._floored(max(self.af, A_CORR), v, lim - PREPARE_FLOOR_MPH * MPH)
        why = "curve" if x.curve else "limit_drop"
      elif x.red_light_cam and math.isfinite(stop_d):
        # Camera red without a mapped node: follow the model's own stop, no firmer than A_STOP.
        target = max(min(self.af, -v * v / (2.0 * max(stop_d, 4.0))), A_STOP)
        jerk, why = JERK_STOP, "cam_stop"
        indication = IND_RED_LIGHT
      else:
        target = self._floored(max(self.af, A_UNCORR), v, lim - UNCORR_FLOOR_MPH * MPH)
        why = "uncorr" if (target is not None and target < 0.0) else "uncorr_hold"
      if target is not None:
        target = min(float(target), 0.0)  # the model never adds positive accel

    a_cmd = float(x.a_cmd)
    if target is not None:
      self.ceiling = self._ramp(target, a_cmd, jerk, dt)
      state = STATE_ON
    elif self.ceiling is not None:
      # Released (or below its floor): ramp back up at the comfort jerk, then hand the command back.
      self.ceiling = self._ramp(max(a_cmd, 0.0) + 1.0, a_cmd, JERK, dt)
      why = why or "release"
      state = STATE_RELEASE
      if self.ceiling >= a_cmd:
        self.ceiling = None
        state = STATE_IDLE
        why = ""
    else:
      state = STATE_IDLE

    self.last = BlendOutput(
      a_ceiling=self.ceiling, should_stop=should_stop, indication=indication, state=state, why=why,
      extra={"af": self.af, "intent": intent, "vmin": vmin, "sd": stop_d, "nd": nd, "cons_t": self.cons_t,
             "stop_t": self.stop_t, "tgt": target},
    )
    return self.last


def _r(x, n=2):
  try:
    xf = float(x)
  except (TypeError, ValueError):
    return None
  if not math.isfinite(xf):
    return None if math.isnan(xf) else (1e9 if xf > 0 else -1e9)
  return round(xf, n)


def format_log_line(t: float, x: BlendInputs, out: BlendOutput, a_final: float, a_stock: float) -> str:
  """One qlog line (errorLogMessage via cloudlog.error, same route as curvefollow / sightcap)."""
  e = out.extra
  rec = {
    "t": _r(t, 2), "st": int(out.state), "why": out.why, "ind": int(out.indication), "ss": int(out.should_stop),
    "v": _r(x.v_ego), "lim": _r(x.v_limit), "am": _r(x.a_model, 3), "af": _r(e.get("af"), 3),
    "ceil": _r(out.a_ceiling, 3), "cmd": _r(x.a_cmd, 3), "out": _r(a_final, 3), "stock": _r(a_stock, 3),
    "int": int(bool(e.get("intent"))), "vmin": _r(e.get("vmin")), "sd": _r(e.get("sd"), 1),
    "nk": x.node_kind or "", "nd": _r(x.node_dist, 1), "cons": _r(e.get("cons_t")), "stp": _r(e.get("stop_t")),
    "cv": int(bool(x.curve)), "ld": int(bool(x.limit_drop)), "cam": int(bool(x.red_light_cam)), "blk": x.blocked,
    "vp": [_r(vv, 1) for vv in list(x.v_plan)[::4]],
  }
  return "napmodelspeed " + json.dumps(rec, separators=(",", ":"))
