"""EV steering torque blend with gentle return (Pre-AP, angle steering).

Settings -> EV -> Steering: "Handoff Style" selects Release (0) or Blend (1)
on EVLatHandoffMode (default 1 = Blend on ev-alpha). It only matters while
Soft Lateral Handoff (EVDriverLatHandoff) is On:
  Release: the existing push-to-take / release-to-give-back lat_yield, unchanged.
  Blend:   a driver push smoothly moves the commanded steering angle with the
           driver's wheel (plus a modest lead so it does not drag behind his
           motion), stays consistent through brief torque dips, and returns
           slowly and gently to openpilot's path from any offset once his hands
           ease off.

Speed gradient (Dec 24 curve, reused unchanged):
  shape(v) = 1 / (1 + (max(v_mph, 1) / 18) ** 2.5)
  value(v) = highway_floor + (low_speed - highway_floor) * shape(v)
  Used for the offset cap (15 deg highway -> 50 deg low speed), hands-off dwell
  (0.35 s highway -> 0.55 s low speed), and gentle return rate (8 deg/s highway
  -> 18 deg/s low speed). Torque entry/hold thresholds stay light across speeds.

Escape into Release:
  - Non-blinker: sustained deliberate push (>= 1.50 Nm for 0.15 s) past the
    speed-scheduled offset cap (with blend offset >= 80% of cap) hands off to
    Release until authority bleeds back to 1.0.
  - Latched driver blinker turn (blinker_lat_hold.turn_active, never ALC):
    sustained deliberate push (>= 1.50 Nm for 0.15 s) hands off to Release so
    low-speed blinker turns yield completely without fighting, while the 0.15 s
    hold keeps the #473 guard against brief 80 ms turn-in torsion spikes.

Applied in controlsd on actuators.steeringAngleDeg, upstream of the Pre-AP
carcontroller (ring cap / apply_steer_angle_limits_vm), so EPAS angle-rate
limits are always enforced afterwards. Type-1/type-0 steering switching is
untouched.
"""
from __future__ import annotations

import math

PARAM_LAT_HANDOFF_MODE = "EVLatHandoffMode"  # INT: 0 = Release, 1 = Blend
MODE_RELEASE = 0
MODE_BLEND = 1
MODE_DEFAULT = MODE_BLEND

# Torque filtering & entry/hold (light and consistent across all speeds)
LP_TAU_S = 0.035
TAU_ON_NM = 0.50
HOLD_S = 0.070
TAU_HOLD_NM = 0.25

# Modest lead in the direction the driver is pushing (eliminates follow lag drag)
K_TAU_DEG_PER_NM = 0.5
TAU_LEAD_MAX_DEG = 3.0
K_RATE_S = 0.04
RATE_LEAD_MAX_DEG = 6.0

# Smooth tracking during blend
FOLLOW_SMOOTH_S = 0.020

# Dec 24 speed gradient curve
MPH_TO_MS = 0.44704
SPEED_SHAPE_MPH = 18.0
SPEED_SHAPE_EXP = 2.5
DEFAULT_V_EGO = 25.0  # m/s (~56 mph) when speed is unknown -> highway end

# Speed-scheduled offset cap: bounded at highway, generous at low turn speeds
OFFSET_MAX_HIGHWAY_DEG = 15.0
OFFSET_MAX_LOW_DEG = 50.0
ESCAPE_DELTA_FRAC = 0.80  # 12 deg at highway (matches #473)

# Past-cap / blinker-turn escape guards (#473: reject brief turn-in spikes)
ESCAPE_TAU_NM = 1.50
ESCAPE_HOLD_S = 0.15

# Gentle return from any offset once torque eases
RETURN_NEAR_FRAC = 0.25
RETURN_NEAR_MIN_DEG = 1.5
RETURN_NEAR_HOLD_S = 0.15
QUIET_HOLD_HIGHWAY_S = 0.35
QUIET_HOLD_LOW_S = 0.55
RETURN_T_MIN_S = 1.2
RETURN_T_MAX_S = 4.0
RETURN_RATE_HIGHWAY_DEG_S = 6.0
RETURN_RATE_LOW_DEG_S = 14.0
RETURN_TOWARD_RATE_DEG_S = 3.0
WHEEL_MOVING_DEG_S = 3.0  # active turn with near-zero resistance is not hands-off
RATE_MAX_DT_S = 0.1
_EPS = 1e-9


def speed_shape(v_ego: float) -> float:
  try:
    v = float(v_ego)
  except (TypeError, ValueError):
    v = DEFAULT_V_EGO
  if not math.isfinite(v):
    v = DEFAULT_V_EGO
  mph = max(v / MPH_TO_MS, 1.0)
  return 1.0 / (1.0 + (mph / SPEED_SHAPE_MPH) ** SPEED_SHAPE_EXP)


def speed_sched(floor: float, low: float, v_ego: float) -> float:
  return float(floor) + (float(low) - float(floor)) * speed_shape(v_ego)


def _sign(x: float) -> float:
  return 1.0 if x > 0 else (-1.0 if x < 0 else 0.0)


def parse_mode(raw) -> int:
  if raw is None:
    return MODE_DEFAULT
  try:
    v = int(raw.decode().strip() if isinstance(raw, (bytes, bytearray)) else str(raw).strip())
  except (ValueError, UnicodeDecodeError):
    return MODE_DEFAULT
  return v if v in (MODE_RELEASE, MODE_BLEND) else MODE_DEFAULT


def blend_mode_active(handoff_on: bool, mode: int) -> bool:
  return bool(handoff_on) and int(mode) == MODE_BLEND


def release_mode_active(handoff_on: bool, mode: int) -> bool:
  return bool(handoff_on) and int(mode) == MODE_RELEASE


class SteerBlend:
  """Torque-blend + gentle-return state machine. step() returns the angle to command."""

  def __init__(self, dt: float = 0.01):
    self.dt = float(dt)
    self._prev_angle: float | None = None
    self.reset()

  def reset(self) -> None:
    self.mode = "idle"  # idle | blend | return
    self.tau_f = 0.0
    self.held = 0.0
    self.hold_sign = 0.0
    self.quiet = 0.0
    self.near = 0.0
    self.delta = 0.0
    self.delta_dot = 0.0
    self.t_blend = 0.0
    self.push_sign = 0.0
    self.ret_t = 0.0
    self.ret_T = RETURN_T_MIN_S
    self.ret_d0 = 0.0
    self.ret_d0dot = 0.0
    self.ret_rate_lim = RETURN_RATE_HIGHWAY_DEG_S
    self.v_ego = DEFAULT_V_EGO

  @property
  def active(self) -> bool:
    return self.mode != "idle"

  def _start_blend(self) -> None:
    self.mode = "blend"
    self.t_blend = 0.0
    self.quiet = 0.0
    self.near = 0.0
    self.held = 0.0

  def _start_return(self, v_ego: float) -> None:
    self.mode = "return"
    self.ret_t = 0.0
    self.ret_d0 = self.delta
    ret_rate = speed_sched(RETURN_RATE_HIGHWAY_DEG_S, RETURN_RATE_LOW_DEG_S, v_ego)
    # Keep C1 continuity inward without ever carrying outward past ret_d0.
    if self.ret_d0 > 0.0:
      self.ret_d0dot = max(-ret_rate, min(0.0, self.delta_dot))
    elif self.ret_d0 < 0.0:
      self.ret_d0dot = min(ret_rate, max(0.0, self.delta_dot))
    else:
      self.ret_d0dot = 0.0
    t_for_offset = abs(self.ret_d0) / max(ret_rate * 0.6, 1.0)
    self.ret_T = min(RETURN_T_MAX_S, max(RETURN_T_MIN_S, t_for_offset))
    self.ret_rate_lim = ret_rate

  def _finish(self) -> None:
    self.mode = "idle"
    self.delta = 0.0
    self.delta_dot = 0.0
    self.held = 0.0
    self.hold_sign = 0.0
    self.quiet = 0.0
    self.near = 0.0

  def step(self, theta_op: float, theta: float, tau: float, *, allowed: bool = True,
           dt: float | None = None, v_ego: float | None = None) -> float:
    """theta_op: openpilot's commanded angle, theta: measured wheel angle,
    tau: compensated driver torque. Returns the (possibly blended) command."""
    dt = self.dt if dt is None else float(dt)
    if not math.isfinite(dt) or dt <= 0.0:
      dt = self.dt
    theta_op = float(theta_op)
    theta = float(theta)
    tau = float(tau)
    if not (math.isfinite(theta_op) and math.isfinite(theta) and math.isfinite(tau)):
      self.reset()
      self._prev_angle = None
      return theta_op
    v = DEFAULT_V_EGO if v_ego is None else float(v_ego)
    if not math.isfinite(v):
      v = DEFAULT_V_EGO
    self.v_ego = v

    cap = speed_sched(OFFSET_MAX_HIGHWAY_DEG, OFFSET_MAX_LOW_DEG, v)
    quiet_hold = speed_sched(QUIET_HOLD_HIGHWAY_S, QUIET_HOLD_LOW_S, v)
    ret_rate_max = speed_sched(RETURN_RATE_HIGHWAY_DEG_S, RETURN_RATE_LOW_DEG_S, v)

    # Signed wheel rate from measured angle (steeringRateDeg is SNA on Pre-AP).
    prev = self._prev_angle
    self._prev_angle = theta
    rate = 0.0 if prev is None or dt > RATE_MAX_DT_S else (theta - prev) / dt

    # 35 ms torque low-pass (runs even while not allowed so it is settled on re-enable).
    a_lp = dt / (LP_TAU_S + dt)
    self.tau_f += a_lp * (tau - self.tau_f)
    tf = self.tau_f
    a = abs(tf)

    if not allowed:
      if self.active or self.held > 0.0:
        self._finish()
      return theta_op

    # ---- state machine ----
    if self.mode == "idle":
      sgn = _sign(tf)
      if a >= TAU_ON_NM and (self.hold_sign == 0.0 or sgn == self.hold_sign):
        self.held += dt
        self.hold_sign = sgn
      elif a >= TAU_ON_NM:
        self.held = dt  # direction flipped: restart hold
        self.hold_sign = sgn
      else:
        self.held = 0.0
        self.hold_sign = 0.0
      if self.held >= HOLD_S - _EPS:
        self._start_blend()
        self.push_sign = self.hold_sign
      else:
        return theta_op
    elif self.mode == "blend":
      # Stay with the driver through brief torque dips; once torque stays eased
      # for quiet_hold (from any offset) or RETURN_NEAR_HOLD_S (near path),
      # return gently to openpilot's path.
      err = theta - theta_op
      near_deg = max(RETURN_NEAR_MIN_DEG, RETURN_NEAR_FRAC * cap)
      eased = a < TAU_HOLD_NM
      toward = self.push_sign != 0.0 and rate * self.push_sign <= -RETURN_TOWARD_RATE_DEG_S
      still = abs(rate) < WHEEL_MOVING_DEG_S
      away = self.push_sign != 0.0 and rate * self.push_sign >= WHEEL_MOVING_DEG_S
      back = (abs(err) <= near_deg and not away) or (toward and abs(err) <= 2.0 * near_deg)
      self.quiet = self.quiet + dt if (eased and still) else 0.0
      self.near = self.near + dt if (eased and back) else 0.0
      if self.near >= RETURN_NEAR_HOLD_S - _EPS or self.quiet >= quiet_hold - _EPS:
        self._start_return(v)
    elif self.mode == "return":
      if a >= TAU_ON_NM:  # re-push: straight back to blending from current delta
        self._start_blend()
        self.push_sign = _sign(tf)

    if self.mode == "blend":
      self.t_blend += dt
      err = theta - theta_op
      if a >= TAU_ON_NM:
        self.push_sign = _sign(tf)
      elif abs(err) > 0.5:
        self.push_sign = _sign(err)
      # Torque relief:
      # - Pushing above deadband: move command with wheel + modest lead until torque -> ~0.
      # - Inside deadband & wheel still: hold current offset (zero push-back, zero drift,
      #   zero windup from residual sensor bias).
      # - Inside deadband & wheel actively turning: track wheel with zero lead.
      if a > TAU_HOLD_NM:
        tau_lead = min(TAU_LEAD_MAX_DEG, K_TAU_DEG_PER_NM * (a - TAU_HOLD_NM)) * _sign(tf)
        rate_lead = max(-RATE_LEAD_MAX_DEG, min(RATE_LEAD_MAX_DEG, K_RATE_S * rate)) if (rate * tf > 0.0) else 0.0
        want = max(-cap, min(cap, (theta + tau_lead + rate_lead) - theta_op))
      elif abs(rate) >= WHEEL_MOVING_DEG_S:
        want = max(-cap, min(cap, err))
      else:
        want = max(-cap, min(cap, self.delta))
      # If speed rises and cap shrinks below current delta, ease inward gently
      # rather than snapping at FOLLOW_SMOOTH_S.
      if abs(self.delta) > cap + _EPS and abs(want) < abs(self.delta):
        step = want - self.delta
        lim = ret_rate_max * dt
        new_delta = self.delta + max(-lim, min(lim, step))
      else:
        new_delta = self.delta + (want - self.delta) * min(1.0, dt / FOLLOW_SMOOTH_S)
      self.delta_dot = (new_delta - self.delta) / dt
      self.delta = new_delta
      return theta_op + self.delta

    if self.mode == "return":
      if abs(self.ret_d0) < _EPS:
        self._finish()
        return theta_op
      self.ret_t += dt
      T = self.ret_T
      x = min(self.ret_t / T, 1.0)
      h = (1.0 - x) ** 3 * (1.0 + 3.0 * x)
      carry = self.ret_d0dot * T * x * (1.0 - x) ** 3
      delta = self.ret_d0 * h + carry
      # Cap how fast the offset returns (gentle, speed-scheduled).
      lim = self.ret_rate_lim * dt
      if abs(delta - self.delta) > lim:
        delta = self.delta + _sign(delta - self.delta) * lim
      # Crossed to opposite side of openpilot's path: clamp and end.
      if delta * self.ret_d0 <= 0.0 or abs(delta) < _EPS:
        self._finish()
        return theta_op
      # Never hold the command farther from openpilot's path than the wheel itself
      # (if driver actively brings wheel back faster than the S-curve, come with it).
      err = theta - theta_op
      if delta * err <= 0.0:
        self._finish()
        return theta_op
      if abs(delta) > abs(err):
        delta = err
      self.delta_dot = (delta - self.delta) / dt
      self.delta = delta
      if x >= 1.0 and abs(delta) < 0.05:
        self._finish()
        return theta_op
      return theta_op + delta

    return theta_op


class SteerBlendHook:
  """controlsd hook: reads the mode param, applies the guards, returns the command."""

  def __init__(self, params=None, is_preap: bool = True, dt: float = 0.01):
    self.params = params
    self.is_preap = bool(is_preap)
    self.blend = SteerBlend(dt)
    self._mode = MODE_DEFAULT
    self._handoff_on = True
    self._tick = 0
    self.escape = False
    self._escape_enter = False
    self._escape_hold_s = 0.0
    self._theta_op_prev: float | None = None
    self._read_params()

  def _read_params(self) -> None:
    if self.params is None:
      return
    if self._tick % 50 == 0:
      try:
        self._mode = parse_mode(self.params.get(PARAM_LAT_HANDOFF_MODE, return_default=True))
      except Exception:
        self._mode = MODE_DEFAULT
      try:
        self._handoff_on = bool(self.params.get_bool("EVDriverLatHandoff"))
      except Exception:
        self._handoff_on = True
    self._tick += 1

  @property
  def blend_selected(self) -> bool:
    return self.is_preap and blend_mode_active(self._handoff_on, self._mode)

  def suppress_release(self) -> bool:
    """True when Blend is selected: controlsd keeps lat_yield from yielding.

    False while an escape (past-cap or blinker turn) is running, so
    lat_handoff (Release) owns the yield and the smooth bleed-in.
    """
    self._read_params()
    return self.blend_selected and not self.escape

  def check_escape(self, CS, *, engaged: bool, dt: float | None = None,
                   blinker_turn: bool = False) -> None:
    """Start of the controlsd cycle: trip escape once a deliberate driver push
    past the cap (or during a latched driver blinker turn) is sustained for
    ESCAPE_HOLD_S."""
    self._read_params()
    step_dt = self.blend.dt if dt is None else float(dt)
    if (self.blend_selected and engaged and not self.escape
        and self._theta_op_prev is not None
        and self._should_escape(self._theta_op_prev, CS, blinker_turn=blinker_turn)):
      self._escape_hold_s += step_dt
      if self._escape_hold_s >= ESCAPE_HOLD_S - 1e-9:
        self.escape = True
        self._escape_enter = True
        self._escape_hold_s = 0.0
        self.blend.reset()
        self._theta_op_prev = None
    else:
      self._escape_hold_s = 0.0

  def escape_entered(self) -> bool:
    """True once, on the first cycle after the escape triggered."""
    e = self._escape_enter
    self._escape_enter = False
    return e and self.blend_selected

  def note_handoff(self, *, engaged: bool, yielded: bool, authority: float) -> None:
    """End the escape once lat_handoff is back at full authority."""
    if not self.escape:
      return
    if not self.blend_selected or not engaged:
      self.escape = False
      return
    if not yielded and float(authority) >= 1.0 - 1e-6:
      self.escape = False

  def _should_escape(self, theta_op: float, CS, *, blinker_turn: bool = False) -> bool:
    b = self.blend
    if b.mode != "blend" or b.push_sign == 0.0:
      return False
    if b.tau_f * b.push_sign < ESCAPE_TAU_NM:
      return False
    if blinker_turn:
      # Latched driver blinker turn (not ALC): deliberate push yields to Release
      # without waiting to hit the offset cap (0.15 s hold keeps #473 guard).
      return True
    v = b.v_ego
    cap = speed_sched(OFFSET_MAX_HIGHWAY_DEG, OFFSET_MAX_LOW_DEG, v)
    if b.delta * b.push_sign < ESCAPE_DELTA_FRAC * cap - 1e-6:
      return False
    try:
      theta = float(getattr(CS, "steeringAngleDeg", 0.0) or 0.0)
    except (TypeError, ValueError):
      return False
    if not math.isfinite(theta):
      return False
    return (theta - theta_op) * b.push_sign >= cap - 1e-6

  def apply(self, theta_op: float, CS, *, engaged: bool, lat_active: bool,
            lat_authority: float, lat_handoff_paused: bool, rest_bias: float = 0.0,
            angle_control: bool = True, dt: float | None = None) -> float:
    if not self.blend_selected or not angle_control:
      if self.blend.active:
        self.blend.reset()
      return float(theta_op)
    if self.escape:
      # Release owns the wheel until it has bled back to full authority.
      if self.blend.active:
        self.blend.reset()
      self._theta_op_prev = None
      return float(theta_op)
    allowed = (bool(engaged) and bool(lat_active) and float(lat_authority) >= 1.0 - 1e-6
               and not bool(lat_handoff_paused))
    try:
      v_ego = float(getattr(CS, "vEgo", DEFAULT_V_EGO))
    except (TypeError, ValueError):
      v_ego = DEFAULT_V_EGO
    try:
      tau = float(getattr(CS, "steeringTorque", 0.0) or 0.0) - float(rest_bias or 0.0)
      theta = float(getattr(CS, "steeringAngleDeg", 0.0) or 0.0)
    except (TypeError, ValueError):
      self.blend.reset()
      return float(theta_op)
    out = self.blend.step(theta_op, theta, tau, allowed=allowed, dt=dt, v_ego=v_ego)
    self._theta_op_prev = float(theta_op) if allowed else None
    return out
