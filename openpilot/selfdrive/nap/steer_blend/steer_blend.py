"""EV steering admittance blend with gentle return (Pre-AP, angle steering).

Settings -> EV -> Steering: "Handoff Style" selects Release (0) or Blend (1)
on EVLatHandoffMode (default 1 = Blend on ev-alpha). It only matters while
Soft Lateral Handoff (EVDriverLatHandoff) is On:
  Release: the existing push-to-take / release-to-give-back lat_yield, unchanged.
  Blend:   a driver push drives a critically damped admittance follow that
           scales smoothly with net driver torque (driver torque minus expected
           vehicle/rack torque), never leads the measured wheel by more than a
           small torque-scaled margin (zero overshoot), settles cleanly where
           the driver holds the wheel with no push-back, and returns lightly
           and slowly to openpilot's path once hands come off.

Unified continuous speed curve (no speed bands; 0 mph to highway):
  shape(v)  = 1 / (1 + (max(v_mph, 1) / 18) ** 2.5)
  value(v)  = highway_floor + (low_speed - highway_floor) * shape(v)
  lag_behind = max(0, -(theta - cmd_ref) * sign(des_rate_f)) when |des_rate_f| >= 5
  tau_dyn    = min(1.10, 0.045 * lag_behind + 0.014 * |des_rate_f|)
  tau_on(v)  = 0.55 + (0.25 + tau_dyn) * shape(v)  (60 ms hold + 0.015 Nm*s impulse)

Admittance-style follow:
  tau_net     = max(0, |tau_f| - tau_drive(v))   (tau_drive: 0.12 -> 0.25 Nm)
  target_rate = sign(tau_f) * adm_gain(v) * tau_net  (45 -> 160 deg/s/Nm)
  adm_rate    first-order critically damped filter (25 ms time constant)
  margin      = margin_max(v) * min(1, tau_net / 0.80)  (0.55 -> 0.90 deg max)
  In the push direction, the commanded angle advances with adm_rate and stays
  within [theta, theta + sign * margin]: never lagging behind the wheel (no
  wrestling) and never pushing past where the driver is steering (no overshoot).
  When torque eases, margin shrinks to 0 and the command settles onto theta.

Hands-off exit & gentle return:
  Uses a 50 ms filtered wheel rate (rejecting 0.1 deg quantization steps), a
  leaky quiet timer, and a 2.5 s no-clear-push backstop. Return runs a smooth,
  very light Hermite S-curve (5 deg/s highway -> 12 deg/s low speed, 1.5–4.5 s).

Escape into Release:
  - Outside driver blinker turns: sustained deliberate push (>= 1.50 -> 2.00 Nm
    for 0.15 s) past the speed-scheduled offset cap (blend offset >= 80% of cap,
    wheel past cap) hands off to Release until authority bleeds back to 1.0.
  - Latched driver blinker turn (blinker_lat_hold.turn_active, at any speed):
    Release (lat_handoff) owns driver pushes and frees the wheel on its normal
    Release entry. Lane-change blinkers keep Blend.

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

# Unified continuous speed gradient curve (no speed bands)
MPH_TO_MS = 0.44704
SPEED_SHAPE_MPH = 18.0
SPEED_SHAPE_EXP = 2.5
DEFAULT_V_EGO = 25.0  # m/s (~56 mph) when speed is unknown -> highway end

# Filtering & dynamic vehicle-envelope entry
LP_TAU_S = 0.030          # 30 ms low-pass on steeringTorque
RATE_LP_TAU_S = 0.050     # 50 ms low-pass on wheel & desired angle rates (rejects 0.1 deg quantization)
TAU_ON_HIGHWAY_NM = 0.55
TAU_ON_LOW_BASE_NM = 0.80
DYN_ERR_NM_PER_DEG = 0.045
DYN_DES_RATE_NM_PER_DEG_S = 0.014
DYN_DES_RATE_MIN_DEG_S = 5.0
DYN_MAX_NM = 1.10
HOLD_S = 0.060            # 60 ms same-direction persistence (idle & return re-entry)
ENTRY_IMPULSE_NM_S = 0.015  # excess-torque impulse integral above tau_on (rejects bumps/gravel)

# Speed-aware deadband & critically damped admittance follow (zero overshoot)
TAU_HOLD_HIGHWAY_NM = 0.28
TAU_HOLD_LOW_NM = 0.55
TAU_DRIVE_HIGHWAY_NM = 0.12
TAU_DRIVE_LOW_NM = 0.25
ADM_GAIN_HIGHWAY_DEG_S_NM = 45.0
ADM_GAIN_LOW_DEG_S_NM = 160.0
ADM_TAU_S = 0.025         # critically damped velocity lag (non-oscillatory)
MARGIN_MAX_HIGHWAY_DEG = 0.55
MARGIN_MAX_LOW_DEG = 0.90
MARGIN_REF_NM = 0.80
SETTLE_SMOOTH_S = 0.040
WHEEL_MOVING_DEG_S = 4.0  # on 50 ms filtered wheel rate (0.1 deg LSB -> ~1.7 deg/s)
CLEAR_TURN_RATE_DEG_S = 8.0

# Speed-scheduled offset cap: bounded at highway, generous at low turn speeds
OFFSET_MAX_HIGHWAY_DEG = 15.0
OFFSET_MAX_LOW_DEG = 50.0
ESCAPE_DELTA_FRAC = 0.80  # 12 deg at highway (matches #473)

# Past-cap escape guards (#473)
ESCAPE_TAU_HIGHWAY_NM = 1.50
ESCAPE_TAU_LOW_NM = 2.00
ESCAPE_HOLD_S = 0.15

# Hands-off exit & very light, slow return from any offset
RETURN_NEAR_FRAC = 0.25
RETURN_NEAR_MIN_DEG = 1.5
RETURN_NEAR_HOLD_S = 0.15
QUIET_HOLD_HIGHWAY_S = 0.35
QUIET_HOLD_LOW_S = 0.55
QUIET_LEAK_RATIO = 0.5
NO_PUSH_BACKSTOP_S = 2.5
RETURN_T_MIN_S = 1.5
RETURN_T_MAX_S = 4.5
RETURN_RATE_HIGHWAY_DEG_S = 5.0
RETURN_RATE_LOW_DEG_S = 12.0
RETURN_TOWARD_RATE_DEG_S = 4.0
RATE_MAX_DT_S = 0.1
_EPS = 1e-9

# Highway floor aliases for callers/tests inspecting baseline constants
TAU_ON_NM = TAU_ON_HIGHWAY_NM
TAU_HOLD_NM = TAU_HOLD_HIGHWAY_NM
ESCAPE_TAU_NM = ESCAPE_TAU_HIGHWAY_NM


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


def dynamic_tau_on(err_deg: float, des_rate_deg_s: float, v_ego: float) -> float:
  """Continuous speed-scaled entry threshold with directional vehicle turn-in envelope.

  Only counts wheel lag trailing behind openpilot's own active commanded motion
  (err * des_rate < 0), so a driver's own push never raises the threshold against him.
  """
  dr_abs = abs(des_rate_deg_s)
  lag_behind = max(0.0, -err_deg * _sign(des_rate_deg_s)) if dr_abs >= DYN_DES_RATE_MIN_DEG_S else 0.0
  dyn = min(DYN_MAX_NM, DYN_ERR_NM_PER_DEG * lag_behind + DYN_DES_RATE_NM_PER_DEG_S * dr_abs)
  return TAU_ON_HIGHWAY_NM + (TAU_ON_LOW_BASE_NM - TAU_ON_HIGHWAY_NM + dyn) * speed_shape(v_ego)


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
  """Critically damped admittance blend + gentle-return state machine."""

  def __init__(self, dt: float = 0.01):
    self.dt = float(dt)
    self._prev_angle: float | None = None
    self._prev_op: float | None = None
    self.reset()

  def reset(self) -> None:
    self.mode = "idle"  # idle | blend | return
    self.tau_f = 0.0
    self.rate_f = 0.0
    self.des_rate_f = 0.0
    self.held = 0.0
    self.hold_imp = 0.0
    self.hold_sign = 0.0
    self.quiet = 0.0
    self.near = 0.0
    self.no_push_s = 0.0
    self.delta = 0.0
    self.delta_dot = 0.0
    self.adm_rate = 0.0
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

  def _update_hold(self, a: float, sgn: float, tau_on: float, dt: float) -> bool:
    if a >= tau_on and (self.hold_sign == 0.0 or sgn == self.hold_sign):
      self.held += dt
      self.hold_imp += (a - tau_on) * dt
      self.hold_sign = sgn
    elif a >= tau_on:
      self.held = dt
      self.hold_imp = (a - tau_on) * dt
      self.hold_sign = sgn
    else:
      self.held = 0.0
      self.hold_imp = 0.0
      self.hold_sign = 0.0
    return self.held >= HOLD_S - _EPS and self.hold_imp >= ENTRY_IMPULSE_NM_S - _EPS

  def _start_blend(self) -> None:
    self.mode = "blend"
    self.t_blend = 0.0
    self.quiet = 0.0
    self.near = 0.0
    self.no_push_s = 0.0
    self.held = 0.0
    self.hold_imp = 0.0
    self.hold_sign = 0.0
    self.adm_rate = 0.0

  def _start_return(self, v_ego: float) -> None:
    self.mode = "return"
    self.ret_t = 0.0
    self.ret_d0 = self.delta
    self.adm_rate = 0.0
    self.held = 0.0
    self.hold_imp = 0.0
    self.hold_sign = 0.0
    self.quiet = 0.0
    self.near = 0.0
    self.no_push_s = 0.0
    ret_rate = speed_sched(RETURN_RATE_HIGHWAY_DEG_S, RETURN_RATE_LOW_DEG_S, v_ego)
    # Keep C1 continuity inward without ever carrying outward past ret_d0.
    if self.ret_d0 > 0.0:
      self.ret_d0dot = max(-ret_rate, min(0.0, self.delta_dot))
    elif self.ret_d0 < 0.0:
      self.ret_d0dot = min(ret_rate, max(0.0, self.delta_dot))
    else:
      self.ret_d0dot = 0.0
    t_for_offset = abs(self.ret_d0) / max(ret_rate * 0.55, 1.0)
    self.ret_T = min(RETURN_T_MAX_S, max(RETURN_T_MIN_S, t_for_offset))
    self.ret_rate_lim = ret_rate

  def _finish(self) -> None:
    self.mode = "idle"
    self.delta = 0.0
    self.delta_dot = 0.0
    self.adm_rate = 0.0
    self.held = 0.0
    self.hold_imp = 0.0
    self.hold_sign = 0.0
    self.quiet = 0.0
    self.near = 0.0
    self.no_push_s = 0.0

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
      self._prev_op = None
      return theta_op
    v = DEFAULT_V_EGO if v_ego is None else float(v_ego)
    if not math.isfinite(v):
      v = DEFAULT_V_EGO
    self.v_ego = v

    cap = speed_sched(OFFSET_MAX_HIGHWAY_DEG, OFFSET_MAX_LOW_DEG, v)
    tau_hold = speed_sched(TAU_HOLD_HIGHWAY_NM, TAU_HOLD_LOW_NM, v)
    tau_drive = speed_sched(TAU_DRIVE_HIGHWAY_NM, TAU_DRIVE_LOW_NM, v)
    quiet_hold = speed_sched(QUIET_HOLD_HIGHWAY_S, QUIET_HOLD_LOW_S, v)
    ret_rate_max = speed_sched(RETURN_RATE_HIGHWAY_DEG_S, RETURN_RATE_LOW_DEG_S, v)

    # 50 ms filtered wheel & desired angle rates (steeringRateDeg is SNA on Pre-AP;
    # filtering suppresses 0.1 deg quantization steps that look like 10 deg/s raw).
    prev_a = self._prev_angle
    self._prev_angle = theta
    prev_op = self._prev_op
    self._prev_op = theta_op
    a_r = dt / (RATE_LP_TAU_S + dt)
    if prev_a is None or dt > RATE_MAX_DT_S:
      self.rate_f = 0.0
    else:
      self.rate_f += a_r * (((theta - prev_a) / dt) - self.rate_f)
    if prev_op is None or dt > RATE_MAX_DT_S:
      self.des_rate_f = 0.0
    else:
      self.des_rate_f += a_r * (((theta_op - prev_op) / dt) - self.des_rate_f)
    rate = self.rate_f

    # 30 ms torque low-pass (runs even while not allowed so it is settled on re-enable).
    a_lp = dt / (LP_TAU_S + dt)
    self.tau_f += a_lp * (tau - self.tau_f)
    tf = self.tau_f
    a = abs(tf)

    if not allowed:
      if self.active or self.held > 0.0:
        self._finish()
      return theta_op

    cmd_ref = theta_op + (self.delta if self.mode != "idle" else 0.0)
    tau_on = dynamic_tau_on(theta - cmd_ref, self.des_rate_f, v)

    # ---- state machine ----
    if self.mode == "idle":
      if self._update_hold(a, _sign(tf), tau_on, dt):
        sgn = self.hold_sign
        self._start_blend()
        self.push_sign = sgn
        # Seed delta at current wheel offset if the wheel already moved in push dir.
        err0 = theta - theta_op
        if err0 * sgn > 0.0:
          self.delta = max(-cap, min(cap, err0))
      else:
        return theta_op
    elif self.mode == "blend":
      err = theta - theta_op
      near_deg = max(RETURN_NEAR_MIN_DEG, RETURN_NEAR_FRAC * cap)
      eased = a < tau_hold
      toward = self.push_sign != 0.0 and rate * self.push_sign <= -RETURN_TOWARD_RATE_DEG_S
      still = abs(rate) < WHEEL_MOVING_DEG_S
      away = self.push_sign != 0.0 and rate * self.push_sign >= WHEEL_MOVING_DEG_S
      back = (abs(err) <= near_deg and not away) or (toward and abs(err) <= 2.0 * near_deg)
      clear_input = a >= tau_on or abs(rate) >= CLEAR_TURN_RATE_DEG_S

      if eased and back:
        self.near += dt
      elif clear_input:
        self.near = 0.0
      else:
        self.near = max(0.0, self.near - QUIET_LEAK_RATIO * dt)

      if eased and still:
        self.quiet += dt
      elif clear_input:
        self.quiet = 0.0
      else:
        self.quiet = max(0.0, self.quiet - QUIET_LEAK_RATIO * dt)

      if clear_input:
        self.no_push_s = 0.0
      else:
        self.no_push_s += dt

      if (self.near >= RETURN_NEAR_HOLD_S - _EPS
          or self.quiet >= quiet_hold - _EPS
          or self.no_push_s >= NO_PUSH_BACKSTOP_S - _EPS):
        self._start_return(v)
    elif self.mode == "return":
      # Re-entry requires the same persistence + impulse buffer so rack return
      # torque cannot bounce us back into blend.
      if self._update_hold(a, _sign(tf), tau_on, dt):
        sgn = self.hold_sign
        self._start_blend()
        self.push_sign = sgn

    if self.mode == "blend":
      self.t_blend += dt
      err = theta - theta_op
      if a >= tau_on:
        self.push_sign = _sign(tf)
      elif abs(err) > 0.5:
        self.push_sign = _sign(err)

      # Critically damped admittance follow:
      # Net torque drives angular velocity scaled continuously with speed; the
      # commanded angle stays within [theta, theta + sign * margin], where margin
      # scales with net torque up to a small cap (0.55 -> 0.90 deg) and collapses
      # to 0 when the driver eases off (zero overshoot, zero push-back).
      adm_gain = speed_sched(ADM_GAIN_HIGHWAY_DEG_S_NM, ADM_GAIN_LOW_DEG_S_NM, v)
      margin_max = speed_sched(MARGIN_MAX_HIGHWAY_DEG, MARGIN_MAX_LOW_DEG, v)
      tau_net = max(0.0, a - tau_drive)
      sgn = _sign(tf)
      target_rate = sgn * adm_gain * tau_net if tau_net > 0.0 else 0.0
      self.adm_rate += (dt / (ADM_TAU_S + dt)) * (target_rate - self.adm_rate)

      cmd_cur = theta_op + self.delta
      if tau_net > 0.0:
        cmd_prop = cmd_cur + self.adm_rate * dt
        margin = margin_max * min(1.0, tau_net / MARGIN_REF_NM)
        if sgn > 0.0:
          cmd_new = max(theta, min(theta + margin, cmd_prop))
        else:
          cmd_new = min(theta, max(theta - margin, cmd_prop))
        want = max(-cap, min(cap, cmd_new - theta_op))
      elif abs(rate) >= WHEEL_MOVING_DEG_S:
        want = max(-cap, min(cap, err))
      else:
        if (cmd_cur - theta) * self.push_sign > 0.0:
          want = max(-cap, min(cap, err))
        else:
          want = max(-cap, min(cap, self.delta))

      # If speed rises and cap shrinks below current delta, ease inward gently.
      if abs(self.delta) > cap + _EPS and abs(want) < abs(self.delta):
        step = want - self.delta
        lim = ret_rate_max * dt
        new_delta = self.delta + max(-lim, min(lim, step))
      else:
        alpha = 1.0 if tau_net > 0.0 else min(1.0, dt / SETTLE_SMOOTH_S)
        new_delta = self.delta + (want - self.delta) * alpha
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
      # Cap how fast the offset returns (very light, slow, speed-scheduled).
      lim = self.ret_rate_lim * dt
      if abs(delta - self.delta) > lim:
        delta = self.delta + _sign(delta - self.delta) * lim
      if delta * self.ret_d0 <= 0.0 or abs(delta) < _EPS:
        self._finish()
        return theta_op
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

    False while an escape (past-cap or driver blinker turn) is running, so
    lat_handoff (Release) owns the yield and the smooth bleed-in.
    """
    self._read_params()
    return self.blend_selected and not self.escape

  def check_escape(self, CS, *, engaged: bool, dt: float | None = None,
                   blinker_turn: bool = False) -> None:
    """Start of the controlsd cycle: trip the escape once a deliberate driver
    push past the cap has been sustained for ESCAPE_HOLD_S.

    blinker_turn: the latched driver-turn blinker (BlinkerLateralHold.turn_active,
    not ALC). While it is set, Release (lat_handoff) owns driver pushes instead
    of Blend, without forcing a yield: the wheel is only freed if the driver
    pushes hard enough for the normal Release entry."""
    self._read_params()
    step_dt = self.blend.dt if dt is None else float(dt)
    if self.blend_selected and engaged and bool(blinker_turn):
      self.escape = True
      self._escape_hold_s = 0.0
      self.blend.reset()
      self._theta_op_prev = None
      return
    if (self.blend_selected and engaged and not self.escape
        and self._theta_op_prev is not None
        and self._should_escape(self._theta_op_prev, CS)):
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

  def note_handoff(self, *, engaged: bool, yielded: bool, authority: float,
                   blinker_turn: bool = False) -> None:
    """End the escape once lat_handoff is back at full authority."""
    if not self.escape:
      return
    if not self.blend_selected or not engaged:
      self.escape = False
      return
    if bool(blinker_turn):
      # Driver-turn blinker still latched: Release keeps owning the wheel.
      return
    if not yielded and float(authority) >= 1.0 - 1e-6:
      self.escape = False

  def _should_escape(self, theta_op: float, CS) -> bool:
    b = self.blend
    if b.mode != "blend" or b.push_sign == 0.0:
      return False
    v = b.v_ego
    esc_tau = speed_sched(ESCAPE_TAU_HIGHWAY_NM, ESCAPE_TAU_LOW_NM, v)
    if b.tau_f * b.push_sign < esc_tau:
      return False
    try:
      theta = float(getattr(CS, "steeringAngleDeg", 0.0) or 0.0)
    except (TypeError, ValueError):
      return False
    if not math.isfinite(theta):
      return False
    err = theta - theta_op
    cap = speed_sched(OFFSET_MAX_HIGHWAY_DEG, OFFSET_MAX_LOW_DEG, v)
    if b.delta * b.push_sign < ESCAPE_DELTA_FRAC * cap - 1e-6:
      return False
    return err * b.push_sign >= cap - 1e-6

  def apply(self, theta_op: float, CS, *, engaged: bool, lat_active: bool,
            lat_authority: float, lat_handoff_paused: bool, rest_bias: float = 0.0,
            angle_control: bool = True, dt: float | None = None,
            blinker: bool = False) -> float:
    if not self.blend_selected or not angle_control:
      if self.blend.active:
        self.blend.reset()
      return float(theta_op)
    if self.escape:
      if self.blend.active:
        self.blend.reset()
      self._theta_op_prev = None
      return float(theta_op)
    allowed = (bool(engaged) and bool(lat_active) and float(lat_authority) >= 1.0 - 1e-6
               and not bool(lat_handoff_paused) and not bool(blinker))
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
