"""Stop gap: settle close behind a lead that is coming to a full stop (Pre-AP).

Justin, Dec 4 2026: at a light or stop sign the car should not hold the
larger city follow gap down to a stop. The unified lead law copies the
lead's braking (k_a·a_lead, about 1.1x), so ego mirrors the lead's decel
and keeps the gap it had while moving: about 80 ft behind a car that
stopped from 25 mph on City Follow Distance 7, against a 20 ft setpoint.

This module is the controller's stop regime, run inside the unified lead
law (UnifiedLeadController.step). While the lead is committed to a stop,
the follow command blends, by a continuous commitment weight w, toward a
stop that lands STOP_GAP_SETTLE_M (3.0 m, about 10 ft) behind where the
lead will stop:

  stop point  d_stop = gap + v_lead² / (2·a_proj),  a_proj >= v_lead / TLS_START_S
  stop cmd    a_stop = −v_ego² / (2·(d_stop − STOP_GAP_SETTLE_M))
              (a car already stopped short creeps up at <= 0.15 m/s², < 1 m/s)
  desired     = (1 − w)·law + w·a_stop
  margin      w fades out while a_stop would need more than ~0.8-1.2 m/s²
              (Pre-AP regen tops out near 1.5): the law's approach runs first
  safety      desired <= decel needed to stop STOP_GAP_FLOOR_M (2.5 m) behind
              where the lead stops (the lead's decel re-read every frame)

w rises as the lead's time-to-stop (v_lead / −a_lead) falls from
TLS_START_S (8 s) to TLS_FULL_S (4 s), or while the lead stands still. A
mapped stop line ahead, or the model's own stop plan, only starts it
sooner (TLS_START_HINT_S, 12 s). A lead that releases its brake, or moves
off from a stop, drops w within a fraction of a second. Moving off from a
close stop, the law runs with its standstill distance at the settle
distance, fading back to the normal setpoint by 8 m/s, so the car leaves
with the lead instead of waiting for the gap to open to 6 m.

While w owns the stop (>= 0.5) it also owns should-stop: the MPC puts its
lead obstacle STOP_DISTANCE_M (6 m) back and would otherwise end the
approach there. FCW and force-decel keep their deeper command. The law's
own hard-decel floor, trust bound, MAX, map and curve ceilings are applied
unchanged, a leaving lead fades the regime with the law's leave fade, and
Gap Lock keeps its meters (the regime is off while locked). EVStopGap
(default on) turns it off; with it off, or w at 0, the command is the
existing law exactly. STOP_DISTANCE_M itself is not changed.
"""
from __future__ import annotations

import math

STOP_GAP_PARAM = "EVStopGap"

# Settle distance behind a stopped lead, used only for this target (~10 ft).
STOP_GAP_SETTLE_M = 3.0

# Commitment: lead time-to-stop (s). Full at TLS_FULL_S, none at TLS_START_S.
TLS_FULL_S = 4.0
TLS_START_S = 8.0
TLS_START_HINT_S = 12.0  # a stop line / stop plan ahead starts the shrink sooner
# A lead decel milder than this is not a stop.
A_STOP_MIN_MS2 = 0.25
A_STOP_BAND_MS2 = 0.25
# A standing lead: full below V_STAND_MS, gone above V_STAND_MS + band.
V_STAND_MS = 0.3
V_STAND_BAND_MS = 0.4
# ... unless it is moving off (positive accel).
A_MOVE_OFF_MS2 = 0.15
A_MOVE_OFF_BAND_MS2 = 0.30
# w filter. Rise is a little slower than fall so radar accel noise does not
# shrink the gap, and a lead that releases its brake gets the time gap back.
W_RISE_TAU_S = 0.5
W_FALL_TAU_S = 0.25
W_EPS = 1e-3
# The stop regime owns the should-stop decision once it is mostly committed:
# the car stops (longcontrol stopping state) within this of the settle point.
# Below that weight the planner's own decision stands.
STOP_OWN_W = 0.5
STOP_HOLD_M = 0.25
# Stop command. Constant-decel stop at the settle point; a car that stopped
# short creeps up (only ever under V_CREEP_MAX_MS) at no more than A_CREEP_MS2.
A_STOP_MIN_MS2_CMD = -3.5
A_CREEP_DECEL_MS2 = 0.3   # creep speed profile: sqrt(2·this·room), capped below
V_CREEP_MAX_MS = 1.0
A_CREEP_MS2 = 0.15
K_CREEP_1_S = 0.5
ROOM_MIN_M = 0.05
# Launch: once settled close, a lead moving off is followed with the
# standstill part of the setpoint at STOP_GAP_SETTLE_M, fading back to the
# normal setpoint as the lead gets up to speed, so the car moves off with
# the lead instead of waiting for the gap to open to the stock standstill.
LAUNCH_ARM_V_EGO_MS = 1.0
LAUNCH_V_LO_MS = 2.0
LAUNCH_V_HI_MS = 8.0
# Margin: the regime only takes the stop once landing at the settle point
# needs a decel well inside Pre-AP regen (~1.5 m/s²). While the stop would
# need more, the law's own approach (with its larger keep distance) runs;
# the gap is traded for comfort only when there is braking margin left.
A_MARGIN_LO_MS2 = 0.8
A_MARGIN_HI_MS2 = 1.2
# Physics guard: never brake less than stopping this far behind where the
# lead stops needs (constant lead decel, re-read every frame). Below the
# settle point so the guard is a floor, not the target.
STOP_GAP_FLOOR_M = 2.5
GUARD_ROOM_MIN_M = 0.1
A_GUARD_MIN_MS2 = -3.5


def _smooth01(x: float) -> float:
  if x <= 0.0:
    return 0.0
  if x >= 1.0:
    return 1.0
  return x * x * (3.0 - 2.0 * x)


def stop_gap_param_enabled(params) -> bool:
  """Default on. Only an explicit False turns it off; a read failure keeps it on."""
  try:
    v = params.get_bool(STOP_GAP_PARAM)
  except Exception:
    return True
  return v is not False


def commitment(v_lead: float, a_lead: float, hint: bool = False, a_move: float | None = None) -> float:
  """Raw 0..1 weight that the lead is coming to (or standing at) a full stop.

  `a_lead` is the braking read (firmer of raw and filtered); `a_move` the
  move-off read (the quicker of the two to go positive), default a_lead.
  """
  v = max(0.0, float(v_lead))
  a = float(a_lead)
  am = a if a_move is None else float(a_move)
  if not (math.isfinite(v) and math.isfinite(a) and math.isfinite(am)):
    return 0.0
  move_off = _smooth01((am - A_MOVE_OFF_MS2) / A_MOVE_OFF_BAND_MS2)
  stand = (1.0 - _smooth01((v - V_STAND_MS) / V_STAND_BAND_MS)) * (1.0 - move_off)
  brake_w = _smooth01((-a - A_STOP_MIN_MS2) / A_STOP_BAND_MS2)
  if brake_w > 0.0:
    t_ls = v / max(-a, 1e-3)
    start = TLS_START_HINT_S if hint else TLS_START_S
    braking = brake_w * (1.0 - _smooth01((t_ls - TLS_FULL_S) / (start - TLS_FULL_S)))
  else:
    braking = 0.0
  return max(stand, braking)


def stop_need_accel(gap: float, v_ego: float, v_lead: float, a_lead: float, hint: bool = False) -> float:
  """Decel (<= 0) that stops ego STOP_GAP_FLOOR_M short of the lead's stopping point."""
  v = max(0.0, float(v_ego))
  room = projected_stop_m(gap, v_lead, a_lead, hint) - STOP_GAP_FLOOR_M
  if room <= GUARD_ROOM_MIN_M:
    return A_GUARD_MIN_MS2 if v > 0.0 else 0.0
  return max(A_GUARD_MIN_MS2, -(v * v) / (2.0 * room))


def stop_accel(gap: float, v_ego: float, v_lead: float, a_lead: float, hint: bool = False) -> float:
  """Command that stops ego STOP_GAP_SETTLE_M short of where the lead stops.

  Above creep speed it is the constant decel that lands exactly there
  (gentle from far, firmer only as physics needs). A car already stopped or
  rolling slowly short of the point creeps up to it; it never accelerates
  toward a stopping lead above V_CREEP_MAX_MS.
  """
  v = max(0.0, float(v_ego))
  room = projected_stop_m(gap, v_lead, a_lead, hint) - STOP_GAP_SETTLE_M
  if room <= ROOM_MIN_M:
    return A_STOP_MIN_MS2_CMD if v > 0.05 else 0.0
  a_phys = max(A_STOP_MIN_MS2_CMD, -(v * v) / (2.0 * room))
  v_creep = min(V_CREEP_MAX_MS, math.sqrt(2.0 * A_CREEP_DECEL_MS2 * room))
  if v < v_creep:
    return max(a_phys, min(A_CREEP_MS2, K_CREEP_1_S * (v_creep - v)))
  return a_phys


def projected_stop_m(gap: float, v_lead: float, a_lead: float, hint: bool = False) -> float:
  """Distance to where the lead stops. Bounded: the lead is assumed to stop
  within the commitment window, so a mild a_lead cannot push the point out."""
  v = max(0.0, float(v_lead))
  start = TLS_START_HINT_S if hint else TLS_START_S
  a_proj = max(-float(a_lead), v / start, 1e-3)
  return max(0.0, float(gap)) + (v * v) / (2.0 * a_proj)


class StopGap:
  """Stateful commitment weight and the blended stop-regime command."""

  def __init__(self) -> None:
    self.reset()

  def reset(self) -> None:
    self.w = 0.0
    self.last_stop_m = math.nan
    self.last_stop_a = 0.0
    self.active = False
    self.launch_armed = False
    self.launch_w = 0.0
    self.margin = 1.0

  def should_stop(self) -> bool | None:
    """Stop decision while the regime owns it, else None (planner's own stands).

    The MPC places its lead obstacle STOP_DISTANCE_M back, so its should-stop
    (and the min() with its command that follows) would end the approach there.
    """
    if self.launch_armed and self.launch_w >= STOP_OWN_W:
      return False
    if (not self.active or self.w * self.margin < STOP_OWN_W
        or not math.isfinite(self.last_stop_m)):
      return None
    return self.last_stop_m - STOP_GAP_SETTLE_M <= STOP_HOLD_M

  def apply(self, desired: float, *, dt: float, enabled: bool, gap: float, v_ego: float,
            v_lead: float, a_lead: float, law, gap_set_m: float, stop_distance_m: float,
            a_move: float | None = None, hint: bool = False, on_path: float = 1.0,
            departing: bool = False) -> float:
    """Return the follow command with the stop regime (and launch) blended in.

    `law(gap, v_lead, a_lead)` is the unified law with this frame's other
    inputs bound; `gap_set_m` its normal setpoint and `stop_distance_m` its
    standstill part. The launch shifts the gap by
    (stop_distance_m - STOP_GAP_SETTLE_M) so the law's standstill lands
    at the settle distance.
    """
    if not enabled:
      self.reset()
      return float(desired)
    frame = 0.05 if dt is None or float(dt) <= 1e-6 else float(dt)
    target = 0.0 if (departing and float(a_lead) > -A_STOP_MIN_MS2) else commitment(v_lead, a_lead, hint, a_move)
    tau = W_RISE_TAU_S if target > self.w else W_FALL_TAU_S
    self.w += min(1.0, frame / tau) * (target - self.w)
    if target <= 0.0 and self.w < W_EPS:
      self.w = 0.0
    self.active = self.w >= W_EPS
    path = min(1.0, max(0.0, float(on_path)))
    out = float(desired)
    if self.active:
      d_stop = projected_stop_m(gap, v_lead, a_lead, hint)
      self.last_stop_m = d_stop
      a_stop = stop_accel(gap, v_ego, v_lead, a_lead, hint)
      self.last_stop_a = a_stop
      # A lead leaving the path (turning off) is released by the law's own
      # leave fade; the stop regime fades with it.
      margin = 1.0 - _smooth01((-a_stop - A_MARGIN_LO_MS2) / (A_MARGIN_HI_MS2 - A_MARGIN_LO_MS2))
      self.margin = margin
      w = self.w * path * margin
      if w >= W_EPS:
        out = (1.0 - w) * out + w * a_stop
        # Physics floor: never brake less than stopping STOP_GAP_FLOOR_M behind
        # where the lead stops needs (the lead's decel as it reads this frame).
        out = min(out, stop_need_accel(gap, v_ego, v_lead, a_lead, hint))
    else:
      self.last_stop_m = math.nan
      self.last_stop_a = 0.0

    # Launch from a close stop (also arm immediately when a confirmed lead is departing
    # from a close stop right after co-op release, so standstill aligns to 3 m, not 6 m).
    g = max(0.0, float(gap))
    if (not self.launch_armed and (self.w >= STOP_OWN_W or departing)
        and float(v_ego) < LAUNCH_ARM_V_EGO_MS and g < float(stop_distance_m) + 1.0):
      self.launch_armed = True
    if self.launch_armed:
      lw = 1.0 - _smooth01((float(v_lead) - LAUNCH_V_LO_MS) / (LAUNCH_V_HI_MS - LAUNCH_V_LO_MS))
      if lw <= 0.0 or g >= float(gap_set_m):
        self.launch_armed = False
        self.launch_w = 0.0
      else:
        self.launch_w = lw * (1.0 - self.w) * path
        if self.launch_w >= W_EPS:
          shift = float(stop_distance_m) - STOP_GAP_SETTLE_M
          a_launch = float(law(g + shift, float(v_lead), float(a_lead if a_move is None else a_move)))
          out = (1.0 - self.launch_w) * out + self.launch_w * a_launch
    else:
      self.launch_w = 0.0
    return out


# ---------------------------------------------------------------------------
# Launch time gap (Justin, Dec 18 2026): from a stop behind a lead, leave with
# the lead after a short settle pause, then let the follow gap grow as a time
# gap, scaled by the Follow Distance setpoint, until it is the full
# t_follow gap at the speed limit.
#
# Why: the follow law compresses a positive command toward TRICKLE_A
# (0.12 m/s^2) while a lead pulls away near or beyond the setpoint ("do not
# chase"). From a stop the standstill setpoint is 6 m, so a lead leaving at
# 6 m is already at the setpoint and the car trickles away, letting the gap
# open to 60-100 m before catching up. The stop-gap launch only helps when
# the car settled close (~3 m) on Follow Distance 7, where the large setpoint
# keeps the gap well inside it.
#
#   arm       ego stopped (< LAUNCH_ARM_V_EGO_MS) behind a standing lead
#   confirm   lead moving off for LAUNCH_SETTLE_S (0.5 s): a creep / settle
#             that stops again inside that time never launches. Until then
#             the command in force stands (no early launch).
#   launch    the law evaluated on its launch setpoint
#               d_launch = standstill + t_follow * p * v_ref
#               p = smooth01(v_ego / v_limit)   (0 at a stop, 1 at the limit)
#               v_ref = max(v_ego, v_lead)
#             and blended in: out = (1 - lw) * out + lw * max(out, a_launch)
#             lw = on-path * (1 - stop commitment) * fade(v_ego -> limit).
#             Only ever raises a non-braking command.
#   brake     a braking command (out < 0), a lead braking (<= -0.3 m/s^2) or
#             ego closing on the lead drops the launch at once.
#   end       p reaches 1 (ego at the speed limit), or ego stops again.
# ---------------------------------------------------------------------------

LAUNCH_SETTLE_S = 0.18  # was 0.5 s: confirm the lead is moving off sooner so the launch is not late
# Lead moving off: filtered lead speed above this.
LAUNCH_LEAD_MOVE_MS = 0.3
# Standing lead (arm).
LAUNCH_LEAD_STAND_MS = 0.3
# Ego stopped again after moving: launch ends.
LAUNCH_EGO_RESTOP_MS = 0.15
# Lead braking / ego closing: launch weight off.
LAUNCH_LEAD_BRAKE_MS2 = -0.3
LAUNCH_CLOSING_MS = 0.3
# Launch weight fades out as ego approaches the speed limit.
LAUNCH_FADE_LO = 0.85
LAUNCH_W_TAU_S = 0.3
# Launch command: a lead-speed copy plus a gap-to-launch-setpoint spring, so the
# car follows the lead's launch and settles on the growing launch setpoint
# instead of trickling (a 10 m slack gives ~0.2 m/s^2 in the follow law).
LAUNCH_CLOSE_V_K = 0.15       # 1/s: extra closing speed per meter of slack
LAUNCH_CLOSE_V_MAX_MS = 0.8   # ... capped
LAUNCH_K_V = 0.5    # 1/s
LAUNCH_GAP_OPEN_SPEED_FRAC = 1.0  # unified time-gap follow: no 0.875x speed handicap
LAUNCH_A_LEAD_MAX_MS2 = 1.6
# Smallest standstill part of the launch setpoint (never closer than this).
LAUNCH_STANDSTILL_MIN_M = STOP_GAP_SETTLE_M
# No speed limit / MAX known: grow to the full time gap by ~30 mph.
LAUNCH_FALLBACK_LIMIT_MS = 13.4
# A mild ease (speed matching above the setpoint) may be lifted by the launch.
LAUNCH_EASE_MIN_MS2 = -0.3


def launch_progress(v_ego: float, v_limit: float | None) -> float:
  """0 at a stop, 1 at (or above) the speed limit / MAX."""
  if v_limit is None or not math.isfinite(float(v_limit)) or float(v_limit) <= 1.0:
    v_limit = LAUNCH_FALLBACK_LIMIT_MS
  return min(1.0, max(0.0, float(v_ego)) / float(v_limit))


def launch_gap_set_m(v_ego: float, v_lead: float, t_follow: float, standstill_m: float,
                    progress: float) -> float:
  """Launch setpoint: the standstill distance plus a time gap that grows with speed."""
  v_ref = max(0.0, float(v_ego))
  return float(standstill_m) + float(t_follow) * float(progress) * v_ref


class LaunchGap:
  """Stop-and-go launch state: arm at a stop, confirm the lead is leaving, run until the limit."""

  def __init__(self) -> None:
    self.reset()

  def reset(self) -> None:
    self.armed = False
    self.confirm_s = 0.0
    self.active = False
    self.moved = False
    self.w = 0.0
    self.progress = 1.0
    self.standstill_m = 0.0
    self.t_follow = 1.45

  def update(self, *, dt: float, enabled: bool, gap: float, v_ego: float, v_lead: float,
             a_lead: float, stop_w: float, stop_distance_m: float, v_limit: float | None,
             on_path: float = 1.0, t_follow: float = 1.45) -> float:
    """Advance the state; returns the launch weight (0 = no launch)."""
    if not enabled:
      self.reset()
      return 0.0
    frame = 0.05 if dt is None or float(dt) <= 1e-6 else float(dt)
    self.t_follow = float(t_follow)
    v_e = max(0.0, float(v_ego))
    v_l = max(0.0, float(v_lead))
    g = max(0.0, float(gap))
    if not self.armed and not self.active:
      if v_e < LAUNCH_ARM_V_EGO_MS and v_l < LAUNCH_LEAD_STAND_MS:
        self.armed = True
        self.confirm_s = 0.0
        # Standstill part: where we actually stand, between the settle and stock distance.
        self.standstill_m = min(float(stop_distance_m), max(LAUNCH_STANDSTILL_MIN_M, g))
    if self.armed and not self.active:
      if v_l > LAUNCH_LEAD_MOVE_MS:
        self.confirm_s += frame
        if self.confirm_s + 1e-9 >= LAUNCH_SETTLE_S:
          self.active = True
          self.armed = False
          self.moved = False
      elif v_l < LAUNCH_LEAD_STAND_MS:
        self.confirm_s = 0.0
    target = 0.0
    if self.active:
      if v_e > LAUNCH_ARM_V_EGO_MS:
        self.moved = True
      p = launch_progress(v_e, v_limit)
      self.progress = p
      if (self.moved and v_e < LAUNCH_EGO_RESTOP_MS) or p >= 1.0 - 1e-6:
        self.active = False
      else:
        brake_off = 1.0 - _smooth01((LAUNCH_LEAD_BRAKE_MS2 - float(a_lead)) / 0.3)
        # Ego faster than the lead only drops the launch once the gap is
        # inside the normal follow setpoint; outside it the launch keeps
        # closing gently onto the growing launch setpoint.
        gs_full = float(self.t_follow) * v_l + float(stop_distance_m)
        inside = _smooth01((gs_full - g) / 2.0)
        close_off = 1.0 - _smooth01(((v_e - v_l) - LAUNCH_CLOSING_MS) / 0.5) * inside
        fade = 1.0 - _smooth01((p - LAUNCH_FADE_LO) / (1.0 - LAUNCH_FADE_LO))
        target = (min(1.0, max(0.0, float(on_path))) * (1.0 - min(1.0, max(0.0, float(stop_w))))
                  * brake_off * close_off * fade)
    self.w += min(1.0, frame / LAUNCH_W_TAU_S) * (target - self.w)
    if target <= 0.0 and self.w < W_EPS:
      self.w = 0.0
    return self.w

  def holding(self) -> bool:
    """Armed, lead has started to move, but the settle pause is not over yet."""
    return self.armed and not self.active and self.confirm_s > 0.0


def launch_accel(gap: float, v_ego: float, v_lead: float, a_lead: float, gap_set_launch: float) -> float:
  """Accel that follows the lead's launch and settles on the launch setpoint."""
  a_l = min(max(float(a_lead), 0.0), LAUNCH_A_LEAD_MAX_MS2)
  # Closing the slack onto the launch setpoint at a bounded extra speed, so
  # ego never runs well past the lead's speed and overshoots the setpoint.
  slack = max(0.0, float(gap) - float(gap_set_launch))
  v_close_des = min(LAUNCH_CLOSE_V_MAX_MS, LAUNCH_CLOSE_V_K * slack)
  v_target = float(v_lead) + v_close_des
  # Below the follow setpoint, aim for ~0.875x the lead speed so a smooth gap
  # opens right away instead of the car lagging behind the lead.
  if float(gap) < float(gap_set_launch) and float(v_lead) > 0.5:
    if float(v_ego) <= LAUNCH_GAP_OPEN_SPEED_FRAC * float(v_lead):
      v_target = min(v_target, LAUNCH_GAP_OPEN_SPEED_FRAC * float(v_lead))
  return a_l + LAUNCH_K_V * (v_target - float(v_ego))

# ---------------------------------------------------------------------------
# Shared lead-departure detector (used by both coop_braking and unified_lead).
# Releases smoothly once a confirmed lead is moving off and the gap is growing,
# avoiding stacked stop holds while rejecting stationary radar jitter.
# ---------------------------------------------------------------------------
DEPART_V_MIN_MS = 0.10        # filtered lead speed for confirmed-lead creep (> 0.084 m/s stationary jitter)
DEPART_GAP_GROW_M = 0.15      # gap growth since standstill anchor (> 0.125 m stationary span)
DEPART_CONFIRM_S = 0.15       # sustain dwell for confirmed low-speed departure (3x 20Hz / 15x 100Hz frames)
DEPART_FAST_V_MS = 0.50       # fast lead moving-off threshold
DEPART_FAST_S = 0.20          # sustain dwell for fast moving-off lead
DEPART_GAP_OPEN_M = 0.50      # unconditional gap-opening release threshold
DEPART_MODEL_PROB_MIN = 0.70  # strong camera confirmation floor for low-speed creep release
DEPART_V_TAU_S = 0.10         # low-pass filter on v_lead to reject radar velocity jitter


class LeadDepartureTracker:
  """Single shared lead-departure state for coop braking and the unified planner."""

  def __init__(self) -> None:
    self.reset()

  def reset(self) -> None:
    self.v_f: float | None = None
    self.d_anchor: float | None = None
    self.confirm_s = 0.0
    self.fast_s = 0.0
    self.departing = False

  def anchor(self, d_rel: float | None) -> None:
    self.d_anchor = None if d_rel is None else max(0.0, float(d_rel))
    self.confirm_s = 0.0
    self.fast_s = 0.0
    self.departing = False

  def update(self, *, dt: float, present: bool, v_lead: float, d_rel: float | None,
             model_prob: float = 1.0, v_ego: float = 0.0) -> bool:
    if not present:
      self.reset()
      return False
    frame = max(0.0, min(0.25, float(dt)))
    v_l = float(v_lead or 0.0)
    d = None if d_rel is None else max(0.0, float(d_rel))
    if self.v_f is None or frame <= 0.0:
      self.v_f = v_l
    else:
      alpha = min(1.0, frame / (DEPART_V_TAU_S + frame))
      self.v_f += alpha * (v_l - self.v_f)
    if d is not None:
      if self.d_anchor is None:
        self.d_anchor = d
      elif self.v_f < 0.10 and float(v_ego) < 0.30 and d < self.d_anchor:
        # Lead settled slightly closer while stopped: track downward only.
        self.d_anchor = d

    gap_growth = (d - self.d_anchor) if (d is not None and self.d_anchor is not None) else 0.0

    # Path 1: camera-confirmed lead actively pulling away (v_lead > v_ego) with measurable gap growth.
    if (float(model_prob) >= DEPART_MODEL_PROB_MIN
        and v_l > float(v_ego)
        and self.v_f >= DEPART_V_MIN_MS
        and gap_growth >= DEPART_GAP_GROW_M):
      self.confirm_s += frame
    else:
      self.confirm_s = 0.0

    # Path 2: lead clearly above moving-off speed.
    if v_l > DEPART_FAST_V_MS:
      self.fast_s += frame
    else:
      self.fast_s = 0.0

    if (self.confirm_s + 1e-6 >= DEPART_CONFIRM_S
        or self.fast_s + 1e-6 >= DEPART_FAST_S
        or gap_growth >= DEPART_GAP_OPEN_M):
      self.departing = True
    elif v_l < 0.05 and self.v_f < 0.08 and gap_growth < DEPART_GAP_GROW_M:
      self.departing = False
    return self.departing
