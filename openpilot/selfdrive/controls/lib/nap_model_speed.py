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
  climb (map limit / MAX tracking, EVMapSpeedAccel unchanged).
- Corroboration gate, below the active limit (MAX after the map overlay):
  * none (no verified stop, curve or limit drop): at most 5 mph under the
    limit, no firmer than -0.5 m/s^2, then hold;
  * curve forecast or limit drop ahead: down to -1.5 m/s^2 and at most
    10 mph under the limit (curve follow, glide and the map limit still own
    the corner and the new limit);
  * verified stop (below): a stop profile to the line, <= 2.5 m/s^2, and the
    "Stopping for red light / stop sign" indication; with no usable line
    distance only the "prepare" phase (>= -0.8 m/s^2, <= 10 mph under).
    After standstill it holds (shouldStop) until the driver resumes; it
    never launches the car.
- Stop verification (t1507u). The moment the plan turns toward a stop, the
  module raises a request id (``verify_req``, published as
  longitudinalPlan.napStopVerifyReq) and stopverifyd reads the road camera
  at 5 Hz. Until the stop is verified the model only gets the 5 mph
  allowance. It is verified by:
  * a red head over the planned path (2 frames) that the stop profile can
    still make (needed decel <= 2.5 m/s^2);
  * a yellow head (3 frames) more than 3.5 s from the line: a green ->
    yellow closer than that is driven through (Justin's late-yellow rule);
  * a confirmed stop sign from the optional other-sign reader;
  * the map: the plan's stop point matches a mapped stop line for 1 s.
  A confirmed green, the line getting closer than 2 s, or 10 s without a
  verdict rejects the request: the model's stop is ignored (no ceiling, NAP
  holds speed) until the plan's stop intent has been gone for 1 s. A verified
  light that turns green releases the stop the same way.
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
# Stop verification.
VERIFY_TIMEOUT_S = 10.0     # no verdict this long after the request: reject
VERIFY_BY_TTL_S = 2.0       # not verified with the line this close (s at current speed): reject
YELLOW_MIN_TTL_S = 3.5      # a yellow closer than this to the line is driven through
A_VERIFY_MAX = 2.5          # a verdict the stop profile cannot make (needed decel) is rejected
RAMP_LAG_S = 0.8            # distance lost while the ceiling ramps in at JERK_STOP, as time at v
LIGHT_TO_LINE_M = 15.0      # line estimate from a head distance when the plan has no stop point
SIGN_TO_LINE_M = 1.0        # a stop sign stands at (just past the start of) its stop line
ANSWER_STALE_S = 0.5
REOPEN_WHY = ("green", "turned_green")
EPISODE_CLEAR_S = 1.0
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
STOP_SHORT_M = 3.0
FLOOR_BAND_MS = 0.25
LOG_PERIOD_S = 0.5
# Stop-sign regen profile (t1518u / t1519u). This car has no friction-brake path (the pedal
# only spans regen .. accel; nap_conf REGEN_MAX -1.5 m/s^2), and regen fades at low speed
# (delivered at a max-regen ask, Nov-Dec drives: ~-1.5 at 10-22 mph, -1.2 at 7-10, -0.7 at
# 5-7, -0.3 at 2-4.5 mph). A stop sign (mapped, learned or camera) is approached on gentle,
# jerk-limited regen down to HANDOFF_V, reached HANDOFF_M before the line; past that the
# ceiling asks A_HANDOFF, regen gives what it can, and the existing max-regen prompt shows
# while the driver brakes the rest. Red lights keep the stop profile above.
A_REGEN_START = 0.5         # m/s^2 needed to reach the handoff: the map-only approach starts
A_REGEN_LIMIT = 1.4         # m/s^2, hard cap when started late: inside nap_conf REGEN_MAX (1.5; not imported: capnp)
JERK_REGEN = 0.5            # m/s^3
HANDOFF_V = 3.4             # m/s (7.6 mph): regen still delivers ~1.1 m/s^2 here, fading below
HANDOFF_M = 14.0            # m before the line
A_HANDOFF = -1.3            # past the handoff (still all regen: the pedal cannot brake): regen fades below it,
                            # the shortfall raises the existing max-regen prompt, the driver brakes the rest
MAP_LEAD_RANGE_M = 600.0    # a trusted mapped stop may start the approach before the model's own intent ...
MAP_LEAD_FLOOR_MPH = 12.0   # ... but alone slows the car no lower than this (the model's plan only shows a
                            # stop point ~5 s out, so the verified profile takes over close in) ...
MAP_LEAD_GIVEUP_S = 5.0     # ... and releases if the model shows no stop intent once the line is this close

STATE_OFF = 0        # Experimental Mode off / not Pre-AP (never published by the planner as active)
STATE_IDLE = 1       # watching, model not taking part
STATE_ON = 2         # model taking part (a ceiling is applied)
STATE_RELEASE = 3    # model released, ceiling ramping back up at the jerk limit
STATE_BLOCKED = 4    # lead / roundabout / gas / long off: input ignored

WHY = ("", "uncorr", "uncorr_hold", "curve", "limit_drop", "map_prepare", "map_prepare_hold",
       "map_stop", "cam_stop", "stopped", "release", "prepare", "prepare_hold", "rejected", "map_approach", "handoff")
WHY_CODE = {w: i for i, w in enumerate(WHY)}

IND_NONE = 0
IND_RED_LIGHT = 1
IND_STOP_SIGN = 2

VERIFY_NONE = 0
VERIFY_PENDING = 1
VERIFY_LIGHT = 2
VERIFY_SIGN = 3
VERIFY_MAP = 4
VERIFY_REJECTED = 5
VERIFIED = (VERIFY_LIGHT, VERIFY_SIGN, VERIFY_MAP)

LIGHT_NONE = 0
LIGHT_GREEN = 1
LIGHT_YELLOW = 2
LIGHT_RED = 3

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
  # stopverifyd's latest answer (stopVerifyNAP); used only when ans_req == this module's request id.
  ans_req: int = 0
  ans_age: float = 1e9           # s since the answer arrived
  ans_light: int = LIGHT_NONE    # confirmed head over the path: green / yellow / red
  ans_light_dist: float = -1.0   # m, -1 none
  ans_green_seen: bool = False
  ans_stop_sign: bool = False
  ans_sign_dist: float = -1.0    # m, camera stop sign distance, -1 none
  map_lead: bool = False         # the mapped stop is trusted to start the regen approach before the model's intent
  flashing_yellow: bool = False  # confirmed flashing yellow beacon: ignore it


@dataclass
class BlendOutput:
  a_ceiling: float | None = None
  should_stop: bool = False
  indication: int = IND_NONE
  state: int = STATE_IDLE
  why: str = ""
  verify_req: int = 0            # request id for stopverifyd (0: none)
  verify_state: int = VERIFY_NONE
  verify_why: str = ""
  extra: dict = field(default_factory=dict)


MODEL_SPEED_PARAM = "EVModelSpeed"


def model_speed_param_enabled(params) -> bool:
  """EVModelSpeed (default On, replaces comma's removed ExperimentalMode gate).

  True only for a real bool True. MagicMock and a missing key stay off, same
  as gap_lock_param_enabled.
  """
  try:
    return params.get_bool(MODEL_SPEED_PARAM) is True
  except Exception:
    return False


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


def regen_stop_target(v: float, d_line: float) -> float:
  """Stop-sign ceiling: the constant decel that reaches HANDOFF_V at HANDOFF_M before the line.

  Started in time (the map-led approach starts at A_REGEN_START) it stays near 0.5-0.6 m/s^2; a
  late start may use up to A_REGEN_LIMIT, still regen. A_HANDOFF once there (regen does what it
  can, the driver finishes)."""
  d_h = d_line - HANDOFF_M
  if v <= HANDOFF_V or not math.isfinite(d_h) or d_h <= 0.5:
    return A_HANDOFF
  return -min((v * v - HANDOFF_V * HANDOFF_V) / (2.0 * d_h), A_REGEN_LIMIT)


def stop_point_matches(stop_d: float, node_d: float | None) -> bool:
  if node_d is None or not math.isfinite(stop_d) or not math.isfinite(node_d):
    return False
  return abs(stop_d - (node_d - STOPLINE_M)) < max(CONSIST_ABS_M, CONSIST_REL * node_d)


class ModelSpeedBlend:
  """Stateful blend. ``step()`` never raises (the planner also wraps it)."""

  def __init__(self) -> None:
    self._req_counter = 0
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
    self.stop_d_line = math.inf
    self.unconfirmed_t = 0.0
    self.stop_kind: str | None = None
    self.ml_on = False
    self.last = BlendOutput(state=STATE_IDLE)
    self._primed = False
    self._end_episode()

  def _end_episode(self) -> None:
    self.v_state = VERIFY_NONE
    self.v_req = 0
    self.v_t = 0.0
    self.v_why = ""
    self.v_kind: str | None = None
    self.clear_t = 0.0

  def _verify(self, x: BlendInputs, intent: bool, v: float, dt: float, d_line: float, node_ok: bool) -> None:
    """Advance this stop episode's verification (request id, verdict, rejection)."""
    if self.v_state == VERIFY_NONE:
      if not (intent and v > STOP_INTENT_MIN_V):
        return
      self._req_counter = self._req_counter % 0xFFFFFFFE + 1
      self.v_state, self.v_req, self.v_t, self.v_why = VERIFY_PENDING, self._req_counter, 0.0, "pending"
    held = self.stopped or self.stopping
    self.clear_t = 0.0 if (intent or held) else self.clear_t + dt
    if self.clear_t >= EPISODE_CLEAR_S:
      self._end_episode()
      return
    self.v_t += dt
    fresh = int(x.ans_req) == self.v_req and float(x.ans_age) <= ANSWER_STALE_S
    green = fresh and int(x.ans_light) == LIGHT_GREEN
    ttl = d_line / max(v, 0.1) if math.isfinite(d_line) else math.inf
    # Decel the stop profile would need, counting its aim short of the line and the jerk-limited ramp in.
    d_eff = d_line - STOP_SHORT_M - v * RAMP_LAG_S
    a_need = v * v / (2.0 * max(d_eff, 1.0)) if math.isfinite(d_line) else 0.0
    if x.flashing_yellow or self.v_why == "flashing_yellow":
      from openpilot.selfdrive.ev.flashing_red.yellow import verify_flashing_yellow
      if verify_flashing_yellow(self, x, a_need, node_ok):
        return
    if self.v_state == VERIFY_LIGHT:
      if fresh and int(x.ans_light) == LIGHT_GREEN and v > STOP_INTENT_MIN_V:
        self.v_state, self.v_why = VERIFY_REJECTED, "turned_green"
      return
    # A green rejection can still be overturned by a later red / yellow verdict (the light changed);
    # every other rejection holds for the episode.
    if not (self.v_state == VERIFY_PENDING or (self.v_state == VERIFY_REJECTED and self.v_why in REOPEN_WHY)):
      return
    pending = self.v_state == VERIFY_PENDING
    if green:
      self.v_state, self.v_why = VERIFY_REJECTED, "green"
    elif fresh and int(x.ans_light) == LIGHT_RED:
      ok = a_need <= A_VERIFY_MAX
      self.v_state, self.v_why = (VERIFY_LIGHT, "red") if ok else (VERIFY_REJECTED, "late_red")
    elif fresh and int(x.ans_light) == LIGHT_YELLOW:
      ok = ttl > YELLOW_MIN_TTL_S and a_need <= A_VERIFY_MAX
      self.v_state, self.v_why = (VERIFY_LIGHT, "yellow") if ok else (VERIFY_REJECTED, "late_yellow")
    elif fresh and bool(x.ans_stop_sign):
      ok = a_need <= A_VERIFY_MAX
      self.v_state, self.v_why = (VERIFY_SIGN, "stop_sign") if ok else (VERIFY_REJECTED, "late_sign")
    elif node_ok and self.cons_t >= CONSIST_S:
      self.v_state, self.v_why, self.v_kind = VERIFY_MAP, "map", x.node_kind
    elif pending and self.v_t >= VERIFY_TIMEOUT_S:
      self.v_state, self.v_why = VERIFY_REJECTED, "timeout"
    elif pending and ttl < VERIFY_BY_TTL_S:
      self.v_state, self.v_why = VERIFY_REJECTED, "too_close"

  def _line_distance(self, x: BlendInputs, stop_d: float, nd: float | None, node_ok: bool) -> tuple[float, str]:
    """(m, source) to where the stop should end: the mapped line, else the plan's stop point,
    else a camera stop sign - 1 m, else head - 15 m."""
    if node_ok and nd is not None:
      return max(nd - STOPLINE_M, 0.0), "map"
    if math.isfinite(stop_d):
      return stop_d, "plan"
    mine = int(x.ans_req) == self.v_req and self.v_req
    sd = float(x.ans_sign_dist)
    if mine and bool(x.ans_stop_sign) and int(x.ans_light) == LIGHT_NONE and math.isfinite(sd) and sd > 0.0:
      return max(sd - SIGN_TO_LINE_M, 0.0), "sign"
    ld = float(x.ans_light_dist)
    if mine and math.isfinite(ld) and ld > 0.0:
      return max(ld - LIGHT_TO_LINE_M, 0.0), "head"
    return math.nan, ""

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

  def _map_lead_target(self, x: BlendInputs, v: float, nd: float | None, intent: bool) -> float | None:
    usable = (bool(x.map_lead) and x.node_kind == NODE_STOP and nd is not None and math.isfinite(nd)
              and not (self.stopping or self.stopped) and
              (self.v_state != VERIFY_REJECTED or self.v_why == "flashing_yellow"))
    d_line = (nd - STOPLINE_M) if (usable and nd is not None) else math.nan
    no_intent_close = d_line < v * MAP_LEAD_GIVEUP_S and not intent
    if not usable or not (0.0 <= d_line <= MAP_LEAD_RANGE_M) or no_intent_close:
      self.ml_on = False
      return None
    a = regen_stop_target(v, d_line)
    if not self.ml_on:
      if -a < A_REGEN_START:
        return None
      self.ml_on = True
    return self._floored(a, v, MAP_LEAD_FLOOR_MPH * MPH)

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

    d_line, d_src = self._line_distance(x, stop_d, nd, node_in_range)
    self._verify(x, intent, v, dt, d_line, node_in_range)
    verified = self.v_state in VERIFIED

    # Hysteresis: enter on a sustained decel request (or a verified stop), leave on a sustained release.
    if not self.on:
      self.t_on = self.t_on + dt if self.af < ENTER_A else 0.0
      if self.t_on >= ENTER_S or verified:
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
      confirmed = verified
      if confirmed:
        self.unconfirmed_t = 0.0
      elif self.stopping and v > STOP_INTENT_MIN_V:
        # Above 2 m/s a stop stays committed only while it stays confirmed (a green the model
        # turns back from releases it); below that the stop is finished.
        self.unconfirmed_t += dt
        if self.unconfirmed_t >= UNCONFIRM_S:
          self.stopping = False
          self.stop_kind = None
      if self.stopped or self.stopping or (confirmed and math.isfinite(d_line)):
        if not (self.stopped or self.stopping):
          self.stop_kind = NODE_STOP if (self.v_state == VERIFY_SIGN or
                                         (self.v_state == VERIFY_MAP and self.v_kind == NODE_STOP)) else NODE_SIGNAL
          self.stop_d_line = d_line
        self.stopping = True
        if math.isfinite(d_line) and (d_src != "head" or not math.isfinite(self.stop_d_line)):
          self.stop_d_line = d_line
        else:
          # No fresh map / plan distance (the plan stops reporting a stop point under 2 m/s):
          # dead-reckon the last one rather than switch to the coarser head estimate.
          self.stop_d_line = max(self.stop_d_line - v * dt, 0.0)
        # Aim a few metres short of the line: the jerk-limited ramp lags the profile, and the
        # remaining-distance law needs margin near the end instead of a floor that under-brakes.
        if self.stop_kind == NODE_STOP:
          # Stop sign: regen only, down to the handoff speed short of the line (see HANDOFF_V).
          target = regen_stop_target(v, self.stop_d_line)
          jerk = JERK_REGEN
          handoff = target == A_HANDOFF
        else:
          a_line = -v * v / (2.0 * max(self.stop_d_line - STOP_SHORT_M, 1.0))
          if v < STOP_CREEP_MS:
            a_line = min(a_line, A_STOP_CREEP)  # finish the stop instead of creeping up to the line
          target = max(a_line, A_STOP) if not self.stopped else A_STOP
          jerk = JERK_STOP
          handoff = False
        why = "stopped" if self.stopped else ("handoff" if handoff else ("map_stop" if self.v_state == VERIFY_MAP else "cam_stop"))
        if v < STANDSTILL_MS:
          self.stopped = True
          why = "stopped"
        should_stop = self.stopped or v < STOP_HANDOFF_MS  # longcontrol's stopping state finishes it
        indication = IND_STOP_SIGN if self.stop_kind == NODE_STOP else IND_RED_LIGHT
      elif confirmed:
        # Verified, but no usable distance to the line yet: prepare only.
        target = self._floored(max(self.af, A_PREPARE), v, lim - PREPARE_FLOOR_MPH * MPH)
        why = "prepare" if (target is not None and target < 0.0) else "prepare_hold"
      elif x.curve or x.limit_drop:
        # NAP's curve follow / glide and map limit own the corner and the new limit (they are in a_cmd);
        # the model only adds an earlier lift, down to 10 mph under the limit.
        target = self._floored(max(self.af, A_CORR), v, lim - PREPARE_FLOOR_MPH * MPH)
        why = "curve" if x.curve else "limit_drop"
      elif self.v_state == VERIFY_REJECTED:
        # Not verified: the model's stop is ignored and NAP holds speed.
        target, why = None, "rejected"
      else:
        target = self._floored(max(self.af, A_UNCORR), v, lim - UNCORR_FLOOR_MPH * MPH)
        why = "uncorr" if (target is not None and target < 0.0) else "uncorr_hold"
      if target is not None:
        target = min(float(target), 0.0)  # the model never adds positive accel

    # Map-led approach: a trusted mapped stop sign starts the gentle regen profile before the model's
    # own stop intent appears (at 45 mph the model's 10 s horizon is too late for regen-only).
    # Alone it slows the car no lower than MAP_LEAD_FLOOR_MPH; the stop itself still needs the
    # model's intent to verify against the map (or the camera), and it releases if the model shows no stop intent within MAP_LEAD_GIVEUP_S.
    ml = self._map_lead_target(x, v, nd, intent)
    if ml is not None and (target is None or ml < target):
      target, why, jerk = ml, "map_approach", JERK_REGEN

    ignored_yellow = False
    if x.flashing_yellow or self.v_why == "flashing_yellow":
      from openpilot.selfdrive.ev.flashing_red.yellow import clear_stop, ignore_yellow
      ignored_yellow = ignore_yellow(self, x)
      if ignored_yellow:
        clear_stop(self)
        should_stop = False
        indication = IND_NONE
        target, why = None, "rejected"
        if x.curve or x.limit_drop:
          target = self._floored(max(self.af, A_CORR), v, lim - PREPARE_FLOOR_MPH * MPH)
          why = "curve" if x.curve else "limit_drop"
          if target is not None:
            target = min(float(target), 0.0)
        if ml is not None and (target is None or ml < target):
          target, why, jerk = ml, "map_approach", JERK_REGEN

    a_cmd = float(x.a_cmd)
    if ignored_yellow and target is None:
      self.ceiling = None
      state = STATE_IDLE
    elif target is not None:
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
      verify_req=self.v_req, verify_state=self.v_state, verify_why=self.v_why,
      extra={"af": self.af, "intent": intent, "vmin": vmin, "sd": stop_d, "nd": nd, "cons_t": self.cons_t,
             "stop_t": self.stop_t, "tgt": target, "dl": d_line, "vt": self.v_t},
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
    "cv": int(bool(x.curve)), "ld": int(bool(x.limit_drop)), "blk": x.blocked,
    "vr": int(out.verify_req), "vs": int(out.verify_state), "vw": out.verify_why, "vt": _r(e.get("vt"), 1), "ml": int(bool(x.map_lead)),
    "dl": _r(e.get("dl"), 1), "ar": int(x.ans_req), "aa": _r(x.ans_age, 2), "al": int(x.ans_light),
    "ad": _r(x.ans_light_dist, 1), "ag": int(bool(x.ans_green_seen)), "as": int(bool(x.ans_stop_sign)), "sgd": _r(x.ans_sign_dist, 1),
    "vp": [_r(vv, 1) for vv in list(x.v_plan)[::4]],
  }
  return "napmodelspeed " + json.dumps(rec, separators=(",", ":"))
