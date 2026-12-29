"""EV steering torque blend with mirrored S-curve return (Pre-AP, angle steering).

Settings -> EV -> Steering: "Handoff Style" selects Release (0) or Blend (1)
on EVLatHandoffMode (default 1 = Blend on ev-alpha). It only matters while
Soft Lateral Handoff (EVDriverLatHandoff) is On:
  Release: the existing push-to-take / release-to-give-back lat_yield, unchanged.
  Blend:   lat_yield never yields; instead a driver push smoothly moves the
           commanded steering angle toward the driver's wheel, and letting go
           returns along a mirrored S-curve.

Law (fit to Justin's Dec 2026 ev-alpha drives, stress-tested offline):
  tau_f   35 ms first-order low-pass of compensated torsion torque (Nm)
  enter   |tau_f| >= 0.60 held 75 ms in the same direction (rejects bumps)
  exit    |tau_f| <  0.35 for 100 ms -> mirrored return
  w       smoothstep((|tau_f| - 0.35) / (1.80 - 0.35)); alpha follows w with
          0.10 s rise / 0.25 s fall
  target  theta + 1.1*sign(tau_f)*max(|tau_f| - 0.35, 0) + lead,
          lead = clip(0.12*rate, +-8 deg) only when the wheel turns the way
          the driver pushes
  cmd     theta_op + clip(alpha*(target - theta_op), +-15 deg), offset
          first-order smoothed 0.05 s
  return  T = clamp(t_blend, 0.6, 2.0) s; cubic Hermite
          d(x) = d0*(1-x)^3*(1+3x) + d0dot*T*x*(1-x)^3, x = t/T
          return rate of the offset capped to the captured swerve-out peak
          wheel rate (clamp 6..40 deg/s); d clamped to 0 (return ends) if it
          starts on, or crosses to, the side opposite the driver's push;
          a re-push >= 0.60 resumes blending at once.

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

LP_TAU_S = 0.035
TAU_ON_NM = 0.60
HOLD_S = 0.075
TAU_HOLD_NM = 0.35
EXIT_S = 0.100
TAU_FULL_NM = 1.80
K_TAU_DEG_PER_NM = 1.1
K_RATE_S = 0.12
LEAD_MAX_DEG = 8.0
ALPHA_RISE_S = 0.10
ALPHA_FALL_S = 0.25
OFFSET_SMOOTH_S = 0.05
OFFSET_MAX_DEG = 15.0
# Past-the-cap escape guards: require Blend's own offset to be near the cap
# and a deliberate sustained driver push, so EPAS tracking lag + brief torsion
# spikes during rapid 90-deg turn-in never falsely drop latActive and unwind
# the wheel (which trips the Model S mechanical blinker self-cancel).
ESCAPE_DELTA_DEG = 12.0
ESCAPE_TAU_NM = 1.50
ESCAPE_HOLD_S = 0.15
RETURN_T_MIN_S = 0.6
RETURN_T_MAX_S = 2.0
RETURN_RATE_MIN_DEG_S = 6.0
RETURN_RATE_MAX_DEG_S = 40.0
RATE_MAX_DT_S = 0.1
_EPS = 1e-9


def smoothstep(x: float) -> float:
  x = min(1.0, max(0.0, float(x)))
  return x * x * (3.0 - 2.0 * x)


def _sign(x: float) -> float:
  return 1.0 if x > 0 else (-1.0 if x < 0 else 0.0)


def parse_mode(raw) -> int:
  """0 = Release, 1 = Blend; anything unreadable falls back to the default."""
  try:
    if isinstance(raw, (bytes, bytearray)):
      raw = raw.decode()
    v = int(str(raw).strip())
  except (TypeError, ValueError):
    return MODE_DEFAULT
  return v if v in (MODE_RELEASE, MODE_BLEND) else MODE_DEFAULT


def blend_mode_active(handoff_on: bool, mode: int) -> bool:
  """Blend runs only when Soft Lateral Handoff is On and the style is Blend."""
  return bool(handoff_on) and int(mode) == MODE_BLEND


def release_mode_active(handoff_on: bool, mode: int) -> bool:
  """Existing lat_yield release runs only when handoff is On and style is Release."""
  return bool(handoff_on) and int(mode) == MODE_RELEASE


class SteerBlend:
  """Torque-blend + mirrored-return state machine. step() returns the angle to command."""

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
    self.alpha = 0.0
    self.delta = 0.0
    self.delta_dot = 0.0
    self.t_blend = 0.0
    self.peak_rate = 0.0
    self.push_sign = 0.0
    self.ret_t = 0.0
    self.ret_T = RETURN_T_MIN_S
    self.ret_d0 = 0.0
    self.ret_d0dot = 0.0
    self.ret_rate_lim = RETURN_RATE_MAX_DEG_S

  @property
  def active(self) -> bool:
    return self.mode != "idle"

  def _start_blend(self) -> None:
    self.mode = "blend"
    self.t_blend = 0.0
    self.peak_rate = 0.0
    self.quiet = 0.0
    self.held = 0.0

  def _start_return(self) -> None:
    self.mode = "return"
    self.ret_t = 0.0
    self.ret_d0 = self.delta
    self.ret_d0dot = self.delta_dot
    self.ret_T = min(RETURN_T_MAX_S, max(RETURN_T_MIN_S, self.t_blend))
    self.ret_rate_lim = min(RETURN_RATE_MAX_DEG_S, max(RETURN_RATE_MIN_DEG_S, self.peak_rate))
    self.alpha = 0.0

  def _finish(self) -> None:
    self.mode = "idle"
    self.delta = 0.0
    self.delta_dot = 0.0
    self.alpha = 0.0
    self.held = 0.0
    self.hold_sign = 0.0
    self.quiet = 0.0

  def step(self, theta_op: float, theta: float, tau: float, *, allowed: bool = True,
           dt: float | None = None) -> float:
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

    # Signed wheel rate from the measured angle (steeringRateDeg is SNA on Pre-AP).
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
        self.held = dt  # direction flipped: restart the hold
        self.hold_sign = sgn
      else:
        self.held = 0.0
        self.hold_sign = 0.0
      if self.held >= HOLD_S - _EPS:
        self._start_blend()
      else:
        return theta_op
    elif self.mode == "blend":
      self.quiet = self.quiet + dt if a < TAU_HOLD_NM else 0.0
      if self.quiet >= EXIT_S - _EPS:
        self._start_return()
    elif self.mode == "return":
      if a >= TAU_ON_NM:  # re-push: straight back to blending
        self._start_blend()

    if self.mode == "blend":
      if a >= TAU_HOLD_NM:
        self.push_sign = _sign(tf)
      self.t_blend += dt
      self.peak_rate = max(self.peak_rate, abs(rate))
      w = smoothstep((a - TAU_HOLD_NM) / (TAU_FULL_NM - TAU_HOLD_NM))
      tc = ALPHA_RISE_S if w > self.alpha else ALPHA_FALL_S
      self.alpha += (w - self.alpha) * min(1.0, dt / tc)
      lead_tq = K_TAU_DEG_PER_NM * max(a - TAU_HOLD_NM, 0.0) * _sign(tf)
      same_way = _sign(rate) == _sign(tf) and a >= TAU_HOLD_NM
      lead_rate = min(LEAD_MAX_DEG, max(-LEAD_MAX_DEG, K_RATE_S * rate)) if same_way else 0.0
      target = theta + lead_tq + lead_rate
      want = self.alpha * (target - theta_op)
      want = min(OFFSET_MAX_DEG, max(-OFFSET_MAX_DEG, want))
      new_delta = self.delta + (want - self.delta) * min(1.0, dt / OFFSET_SMOOTH_S)
      self.delta_dot = (new_delta - self.delta) / dt
      self.delta = new_delta
      return theta_op + self.delta

    if self.mode == "return":
      # Offset already on the side opposite the driver's push: nothing to mirror.
      if self.push_sign != 0.0 and self.ret_d0 * self.push_sign < 0.0:
        self._finish()
        return theta_op
      if abs(self.ret_d0) < _EPS:
        self._finish()
        return theta_op
      self.ret_t += dt
      T = self.ret_T
      x = min(self.ret_t / T, 1.0)
      h = (1.0 - x) ** 3 * (1.0 + 3.0 * x)
      carry = self.ret_d0dot * T * x * (1.0 - x) ** 3
      delta = self.ret_d0 * h + carry
      # Cap how fast the offset itself returns, to the driver's swerve-out peak rate.
      lim = self.ret_rate_lim * dt
      if abs(delta - self.delta) > lim:
        delta = self.delta + _sign(delta - self.delta) * lim
      # Crossed to the opposite side of openpilot's command: clamp and end.
      if delta * self.ret_d0 < 0.0 or abs(delta) < _EPS:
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
    self._tick = 0
    self._mode = MODE_DEFAULT
    self._handoff_on = True
    # Past-the-cap escape: Blend hands off to the Release lat_handoff.
    self.escape = False
    self._escape_enter = False
    self._escape_hold_s = 0.0
    self._theta_op_prev: float | None = None

  def _read_params(self) -> None:
    if self.params is None:
      return
    # Re-read ~2x per second so the Steering selector applies without a restart.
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

    False while the past-the-cap escape is running, so lat_handoff
    (Release) owns the yield and the smooth bleed-in.
    """
    self._read_params()
    return self.blend_selected and not self.escape

  def check_escape(self, CS, *, engaged: bool, dt: float | None = None) -> None:
    """Start of the controlsd cycle: trip the escape once a deliberate driver
    push past the cap has been sustained for ESCAPE_HOLD_S."""
    self._read_params()
    step_dt = self.blend.dt if dt is None else float(dt)
    if (self.blend_selected and engaged and not self.escape
        and self._theta_op_prev is not None and self._past_cap(self._theta_op_prev, CS)):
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

  def _past_cap(self, theta_op: float, CS) -> bool:
    # Blending, Blend's own offset has saturated near the cap in the push
    # direction, driver is applying deliberate takeover torque, and the wheel
    # is >= 15 deg past openpilot's own command in the push direction.
    b = self.blend
    if b.mode != "blend" or b.push_sign == 0.0:
      return False
    if b.tau_f * b.push_sign < ESCAPE_TAU_NM:
      return False
    if b.delta * b.push_sign < ESCAPE_DELTA_DEG - 1e-6:
      return False
    try:
      theta = float(getattr(CS, "steeringAngleDeg", 0.0) or 0.0)
    except (TypeError, ValueError):
      return False
    if not math.isfinite(theta):
      return False
    return (theta - theta_op) * b.push_sign >= OFFSET_MAX_DEG - 1e-6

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
      tau = float(getattr(CS, "steeringTorque", 0.0) or 0.0) - float(rest_bias or 0.0)
      theta = float(getattr(CS, "steeringAngleDeg", 0.0) or 0.0)
    except (TypeError, ValueError):
      self.blend.reset()
      return float(theta_op)
    out = self.blend.step(theta_op, theta, tau, allowed=allowed, dt=dt)
    self._theta_op_prev = float(theta_op) if allowed else None
    return out
