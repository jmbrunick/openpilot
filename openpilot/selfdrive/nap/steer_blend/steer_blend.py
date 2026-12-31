"""EV unified road-physics steering blend with gentle return (Pre-AP, angle steering).

Settings -> EV -> Steering: "Handoff Style" selects Release (0) or Blend (1)
on EVLatHandoffMode (default 1 = Blend on ev-alpha). It only matters while
Soft Lateral Handoff (EVDriverLatHandoff) is On:
  Release: the existing push-to-take / release-to-give-back lat_yield, unchanged.
  Blend:   one unified road-physics rule converts net driver torque into a
           lateral-jerk follow rate and a bounded lateral-acceleration lead
           ahead of the measured wheel, then maps road curvature to wheel angle
           via the live VehicleModel (steerRatio, wheelbase, slip factor) and
           travel speed. Zero overshoot, no push-back when holding, and a very
           light comfort-jerk return once hands come off.

Unified road-physics + travel-speed conversion (no speed bands, no separate tables):
  G_theta(v) = (180 / pi) * steerRatio / VM.curvature_factor(v)   [deg / (1/m)]
  v_eff^2    = v^2 + v0^2                                         (v0 = 9.0 m/s)
  S(v)       = G_theta(v) / v_eff^2                               [deg / (m/s^2)]
  phi(v)     = v0^2 / v_eff^2                                     [0..1]

All motion, authority, and torque quantities derive from S(v) and phi(v):
  - Admittance rate:  target_rate = sign(tau_f) * J_ADM * tau_net * S(v)
                      (critically damped 25 ms filter; J_ADM = 10.0 m/s^3/Nm)
  - Lead margin:      margin_max(v) = min(MARGIN_CAP_DEG, A_LEAD * S(v))
                      margin = margin_max(v) * min(1, tau_net / MARGIN_REF_NM)
  - Return rate:      ret_rate(v) = max(RETURN_RATE_MIN_DEG_S, J_RET * S(v))
  - Offset cap:       cap(v) = clamp(A_CAP * S(v), CAP_MIN_DEG, CAP_MAX_DEG)
  - Near-path band:   near(v) = clamp(A_NEAR * S(v), NEAR_MIN_DEG, NEAR_MAX_DEG)
  - Torque envelope:  tau_base(v)  = TAU_HWY + TAU_LOW_ADD * phi(v)
                      tau_on(v)    = tau_base(v) + tau_dyn(lag, des_rate) * phi(v)
                      tau_hold(v)  = HOLD_FRAC * tau_base(v)
                      tau_drive(v) = DRIVE_FRAC * tau_base(v)
                      tau_esc(v)   = ESCAPE_FRAC * tau_base(v)

Applied in controlsd on actuators.steeringAngleDeg, upstream of the Pre-AP
carcontroller's apply_steer_angle_limits_vm, so vehicle rate/accel/angle
limits are always enforced afterwards. Type-1/type-0 steering switching is
untouched.
"""
from __future__ import annotations

import math

PARAM_LAT_HANDOFF_MODE = "EVLatHandoffMode"  # INT: 0 = Release, 1 = Blend
MODE_RELEASE = 0
MODE_BLEND = 1
MODE_DEFAULT = MODE_BLEND

# Unit conversion & fallback vehicle geometry (2014 Pre-AP Tesla Model S)
MPH_TO_MS = 0.44704
DEFAULT_V_EGO = 25.0         # m/s (~56 mph) when speed is unknown
DEFAULT_WHEELBASE_M = 2.960
DEFAULT_STEER_RATIO = 15.0
DEFAULT_SLIP_FACTOR = -0.000567  # s^2/m^2 (understeer gradient from VehicleModel)

# Single travel-speed transition constant fitted on 100 Hz discovery + held-out + Dec 30 logs
V0_MS = 9.0                  # m/s (~20.1 mph): kinematic-to-lateral-accel transition speed

# Filtering & dynamic vehicle-envelope entry
LP_TAU_S = 0.030             # 30 ms low-pass on steeringTorque
RATE_LP_TAU_S = 0.050        # 50 ms low-pass on wheel & desired angle rates (rejects 0.1 deg LSB)
TAU_HWY_NM = 0.54            # highway base entry torque
TAU_LOW_ADD_NM = 0.24        # standstill base torque addition via phi(v)
DYN_ERR_NM_PER_DEG = 0.045
DYN_DES_RATE_NM_PER_DEG_S = 0.014
DYN_DES_RATE_MIN_DEG_S = 5.0
DYN_MAX_NM = 1.10
HOLD_S = 0.060               # 60 ms same-direction persistence
ENTRY_IMPULSE_NM_S = 0.015   # excess-torque impulse integral above tau_on (rejects bumps/gravel)

# Consistent dimensionless torque ratios (fractions of tau_base(v))
HOLD_FRAC = 0.50             # tau_hold(v)  = 0.50 * tau_base(v)
DRIVE_FRAC = 0.22            # tau_drive(v) = 0.22 * tau_base(v)
ESCAPE_FRAC = 2.70           # tau_esc(v)   = 2.70 * tau_base(v)

# Road-physics motion & authority constants (all mapped to wheel angle via S(v))
J_ADM_MPS3_PER_NM = 10.0     # lateral jerk commanded per Nm of net driver torque
ADM_TAU_S = 0.025            # critically damped velocity lag (non-oscillatory)
A_LEAD_MPS2 = 0.11           # max lateral-accel lead ahead of measured path (~0.011 g)
MARGIN_CAP_DEG = 0.85        # sub-degree EPAS torsion-bar ceiling (guarantees zero overshoot >= 1.0 deg)
MARGIN_REF_NM = 0.80         # net torque for full lead margin
J_RET_MPS3 = 0.55            # comfort lateral jerk for gentle return
RETURN_RATE_MIN_DEG_S = 3.0  # floor so very high-speed returns still complete cleanly
A_CAP_MPS2 = 3.5             # lateral-accel authority cap (~0.36 g)
CAP_MIN_DEG = 12.0
CAP_MAX_DEG = 55.0
A_NEAR_MPS2 = 0.30           # near-path lateral-accel band for prompt return
NEAR_MIN_DEG = 1.5
NEAR_MAX_DEG = 6.0

SETTLE_SMOOTH_S = 0.040
WHEEL_MOVING_DEG_S = 4.0     # on 50 ms filtered wheel rate (0.1 deg LSB -> ~1.7 deg/s)
CLEAR_TURN_RATE_DEG_S = 8.0

# Past-cap escape guards (#473)
ESCAPE_DELTA_FRAC = 0.80
ESCAPE_HOLD_S = 0.15

# Hands-off exit & gentle return timing
RETURN_NEAR_HOLD_S = 0.15
QUIET_HOLD_BASE_S = 0.50
QUIET_HOLD_LOW_ADD_S = 0.20
QUIET_LEAK_RATIO = 0.5
NO_PUSH_BACKSTOP_S = 2.5
RETURN_T_MIN_S = 1.5
RETURN_T_MAX_S = 4.5
RETURN_TOWARD_RATE_DEG_S = 4.0
RATE_MAX_DT_S = 0.1
_EPS = 1e-9

# Baseline highway aliases for callers/tests
TAU_ON_NM = TAU_HWY_NM
TAU_HOLD_NM = HOLD_FRAC * TAU_HWY_NM
ESCAPE_TAU_NM = ESCAPE_FRAC * TAU_HWY_NM


def _clean_v(v_ego: float | None) -> float:
  if v_ego is None:
    return DEFAULT_V_EGO
  try:
    v = float(v_ego)
  except (TypeError, ValueError):
    return DEFAULT_V_EGO
  if not math.isfinite(v):
    return DEFAULT_V_EGO
  return max(0.0, v)


def angle_per_curvature_deg(v_ego: float, vm=None) -> float:
  """VehicleModel conversion G_theta(v) = d(wheel_angle_deg) / d(curvature) [deg / (1/m)].

  Uses live VehicleModel (steerRatio, wheelbase, slip factor from CarParams/liveParameters)
  when available, falling back to Pre-AP Model S geometry otherwise.
  """
  v = _clean_v(v_ego)
  if vm is not None:
    try:
      cf = float(vm.curvature_factor(v))
      sr = float(vm.sR)
      if math.isfinite(cf) and cf > 1e-6 and math.isfinite(sr) and sr > 0.1:
        return math.degrees(sr / cf)
    except Exception:
      pass
  cf_default = 1.0 / ((1.0 - DEFAULT_SLIP_FACTOR * v * v) * DEFAULT_WHEELBASE_M)
  return math.degrees(DEFAULT_STEER_RATIO / cf_default)


def road_sensitivity(v_ego: float, vm=None) -> tuple[float, float]:
  """Unified road-to-wheel sensitivity S(v) [deg/(m/s^2)] and speed weight phi(v) [0..1]."""
  v = _clean_v(v_ego)
  g_theta = angle_per_curvature_deg(v, vm)
  v0_sq = V0_MS * V0_MS
  v_eff_sq = v * v + v0_sq
  return g_theta / v_eff_sq, v0_sq / v_eff_sq


def speed_weight(v_ego: float) -> float:
  """Dimensionless low-speed weight phi(v) = v0^2 / (v^2 + v0^2) in (0, 1]."""
  v = _clean_v(v_ego)
  v0_sq = V0_MS * V0_MS
  return v0_sq / (v * v + v0_sq)


def tau_base_nm(v_ego: float) -> float:
  """Base steady-road entry torque threshold [Nm] from phi(v)."""
  return TAU_HWY_NM + TAU_LOW_ADD_NM * speed_weight(v_ego)


def escape_tau_nm(v_ego: float) -> float:
  """Past-cap escape torque threshold [Nm], derived from tau_base(v)."""
  return ESCAPE_FRAC * tau_base_nm(v_ego)


def offset_cap_deg(v_ego: float, vm=None) -> float:
  """Lateral-accel authority cap [deg], derived from A_CAP * S(v)."""
  S, _ = road_sensitivity(v_ego, vm)
  return max(CAP_MIN_DEG, min(CAP_MAX_DEG, A_CAP_MPS2 * S))


def admittance_gain_deg_s_nm(v_ego: float, vm=None) -> float:
  """Wheel follow rate per Nm of net torque [deg/s/Nm], derived from J_ADM * S(v)."""
  S, _ = road_sensitivity(v_ego, vm)
  return J_ADM_MPS3_PER_NM * S


def lead_margin_max_deg(v_ego: float, vm=None) -> float:
  """Maximum bounded lead ahead of measured wheel [deg], derived from A_LEAD * S(v)."""
  S, _ = road_sensitivity(v_ego, vm)
  return min(MARGIN_CAP_DEG, A_LEAD_MPS2 * S)


def return_rate_deg_s(v_ego: float, vm=None) -> float:
  """Gentle return wheel rate [deg/s], derived from comfort jerk J_RET * S(v)."""
  S, _ = road_sensitivity(v_ego, vm)
  return max(RETURN_RATE_MIN_DEG_S, J_RET_MPS3 * S)


def near_path_deg(v_ego: float, vm=None) -> float:
  """Near-path return band [deg], derived from A_NEAR * S(v)."""
  S, _ = road_sensitivity(v_ego, vm)
  return max(NEAR_MIN_DEG, min(NEAR_MAX_DEG, A_NEAR_MPS2 * S))


def dynamic_tau_on(err_deg: float, des_rate_deg_s: float, v_ego: float) -> float:
  """Continuous speed-scaled entry threshold with directional vehicle turn-in envelope.

  Only counts wheel lag trailing behind openpilot's own active commanded motion
  (err * des_rate < 0), so a driver's own push never raises the threshold against him.
  """
  dr_abs = abs(des_rate_deg_s)
  lag_behind = max(0.0, -err_deg * _sign(des_rate_deg_s)) if dr_abs >= DYN_DES_RATE_MIN_DEG_S else 0.0
  dyn = min(DYN_MAX_NM, DYN_ERR_NM_PER_DEG * lag_behind + DYN_DES_RATE_NM_PER_DEG_S * dr_abs)
  return TAU_HWY_NM + (TAU_LOW_ADD_NM + dyn) * speed_weight(v_ego)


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
  """Unified road-physics admittance blend + gentle-return state machine."""

  def __init__(self, dt: float = 0.01, vm=None):
    self.dt = float(dt)
    self.vm = vm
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
    self.ret_rate_lim = RETURN_RATE_MIN_DEG_S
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

  def _start_return(self, v_ego: float, vm=None) -> None:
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
    ret_rate = return_rate_deg_s(v_ego, vm)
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
           dt: float | None = None, v_ego: float | None = None, vm=None) -> float:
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
    if vm is not None:
      self.vm = vm
    v = _clean_v(v_ego)
    self.v_ego = v

    S, phi = road_sensitivity(v, self.vm)
    tb = TAU_HWY_NM + TAU_LOW_ADD_NM * phi
    cap = max(CAP_MIN_DEG, min(CAP_MAX_DEG, A_CAP_MPS2 * S))
    tau_hold = HOLD_FRAC * tb
    tau_drive = DRIVE_FRAC * tb
    quiet_hold = QUIET_HOLD_BASE_S + QUIET_HOLD_LOW_ADD_S * phi
    ret_rate_max = max(RETURN_RATE_MIN_DEG_S, J_RET_MPS3 * S)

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
      near_deg = max(NEAR_MIN_DEG, min(NEAR_MAX_DEG, A_NEAR_MPS2 * S))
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
        self._start_return(v, self.vm)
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

      # Unified road-physics admittance follow:
      # Net torque commands lateral jerk (mapped to wheel rate via S(v)) and a
      # bounded lateral-accel lead ahead of the measured wheel (capped below 1 deg).
      adm_gain = J_ADM_MPS3_PER_NM * S
      margin_max = min(MARGIN_CAP_DEG, A_LEAD_MPS2 * S)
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
      # Cap how fast the offset returns (comfort lateral jerk via S(v)).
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

  def __init__(self, params=None, is_preap: bool = True, dt: float = 0.01, vm=None):
    self.params = params
    self.is_preap = bool(is_preap)
    self.blend = SteerBlend(dt, vm=vm)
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
    esc_tau = escape_tau_nm(v)
    if b.tau_f * b.push_sign < esc_tau:
      return False
    try:
      theta = float(getattr(CS, "steeringAngleDeg", 0.0) or 0.0)
    except (TypeError, ValueError):
      return False
    if not math.isfinite(theta):
      return False
    err = theta - theta_op
    cap = offset_cap_deg(v, b.vm)
    if b.delta * b.push_sign < ESCAPE_DELTA_FRAC * cap - 1e-6:
      return False
    return err * b.push_sign >= cap - 1e-6

  def apply(self, theta_op: float, CS, *, engaged: bool, lat_active: bool,
            lat_authority: float, lat_handoff_paused: bool, rest_bias: float = 0.0,
            angle_control: bool = True, dt: float | None = None,
            blinker: bool = False, vm=None) -> float:
    if vm is not None:
      self.blend.vm = vm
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
    out = self.blend.step(theta_op, theta, tau, allowed=allowed, dt=dt, v_ego=v_ego, vm=vm)
    self._theta_op_prev = float(theta_op) if allowed else None
    return out
