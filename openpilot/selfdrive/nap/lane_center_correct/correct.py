"""NAP lane-center correction (steering only, removable).

The global lane-center trim (``nap/lane_center_trim``) learns ONE curvature number for
the whole car, so it fixes the camera's constant yaw bias but cannot follow a
bias that depends on WHERE the car is. Dec 5 2026, route 0000004e: in the middle
lane the trim (pegged at its -1.5e-4 cap) left the car about 0.0-0.1 m off
centre, but in the left lane, next to a barrier, the model's own path pulled a
further 0.3-0.5 m to the right and the trim had no headroom left.

This module is a second, much faster-reacting but strictly bounded layer on top
of the trim. It never replaces it.

How it works, in plain terms:
* Measure how far the car is from the middle of its lane from the two ego lane
  lines (+ = car right of centre). Only when both lines are well seen and the
  lane width is plausible.
* Only on straight-ish road, above a minimum speed, with steering active and
  nothing else steering (no lane change, blinker, wheel override, cone / roundabout
  / maneuver logic).
* Wait until the (smoothed) offset has stayed beyond 0.30 m, on the same side, for
  9 s. Short bumps never count.
* Then slowly ramp a small curvature push toward the lane centre, rate limited,
  and never more than the equivalent of 0.30 m of offset (about 7e-5 1/m; the
  global trim alone may use 1.5e-4). It stops pushing once the car is about
  0.1 m from centre and holds that value while conditions stay good.
* If conditions drop (curve, wheel override, slow, weak lines) it keeps the value
  for a 1.5 s grace and then fades out over ~30 s. A lane change, blinker or a
  sudden lane-line jump (the model re-indexing lines) fades it out in ~1 s and
  forgets the 9 s wait, so every lane starts from zero.

Signs: device y and offset are +right, openpilot curvature is POSITIVE = right.
A car right of centre needs NEGATIVE curvature, so the correction is
``-GAIN_PER_M * c_m`` where ``c_m`` is the offset (m) being compensated.

controlsd calls ``LaneCenterCorrect.apply(...)`` once per loop right after the
global trim. Disabled or gated: output unchanged.
"""
from __future__ import annotations

import math

PARAM_ENABLED = "NAPLaneCenterCorrect"  # BOOL, default On

MIN_SPEED = 15.0          # m/s (~33 mph)
MIN_PROB = 0.7            # both ego lines
WIDTH_MIN, WIDTH_MAX = 2.8, 4.5
STRAIGHT_K = 3.0e-4       # |curvature| above this is a curve (1/m)
LOOK_AHEAD_M = 8.0        # same short look-ahead the global trim uses

ARM_OFFSET_M = 0.30       # offset must stay beyond this ...
ARM_HOLD_OFFSET_M = 0.20  # ... and only a fall below this restarts the wait
ARM_DWELL_S = 9.0         # ... for this long
DEADBAND_M = 0.10         # stop pushing when closer to centre than this
RELEASE_M = 0.12          # armed state ends below this
UNWIND_M = 0.20           # an opposite offset beyond this unwinds a held correction
OFFSET_TAU_S = 2.0        # smoothing of the measured offset
JUMP_M = 0.60             # one-sample offset jump = lane lines re-indexed (lane change)

C_MAX_M = 0.30            # correction cap, metres of offset equivalent
KI_PER_S = 0.05           # integrator gain (1/s) on the offset beyond the deadband
RATE_UP_M_S = 0.010       # max ramp: the full 0.30 m takes at least 30 s
RATE_FADE_M_S = 0.010     # fade-out after conditions drop (and grace)
RATE_RESET_M_S = 0.300    # fade-out after lane change / blinker / jump (~1 s)
GRACE_S = 1.5             # keep the value this long through a short condition drop
GAIN_PER_M = 2.4e-4       # curvature per metre: the model restores ~1.2e-4 per 0.5 m
K_MAX = C_MAX_M * GAIN_PER_M  # 7.2e-5 1/m hard bound of this module's contribution
OFFSET_MAX_SANE_M = 2.0   # ignore absurd offsets


def _interp(xs, ys, x):
  if len(xs) < 2 or len(xs) != len(ys):
    return None
  if x < xs[0] or x > xs[-1]:
    return None
  lo, hi = 0, len(xs) - 1
  while hi - lo > 1:
    mid = (lo + hi) // 2
    if xs[mid] <= x:
      lo = mid
    else:
      hi = mid
  dx = xs[hi] - xs[lo]
  if dx <= 0:
    return None
  return ys[lo] + (ys[hi] - ys[lo]) * (x - xs[lo]) / dx


def lane_geometry(model):
  """(offset +right, lane width, min ego line prob) from modelV2, or None."""
  try:
    lines, probs = list(model.laneLines), list(model.laneLineProbs)
    if len(lines) < 3 or len(probs) < 3:
      return None
    p = min(float(probs[1]), float(probs[2]))
    lx, ly = [float(v) for v in lines[1].x], [float(v) for v in lines[1].y]
    rx, ry = [float(v) for v in lines[2].x], [float(v) for v in lines[2].y]
  except (TypeError, ValueError, AttributeError):
    return None
  l0, r0 = _interp(lx, ly, LOOK_AHEAD_M), _interp(rx, ry, LOOK_AHEAD_M)
  if l0 is None or r0 is None or not (math.isfinite(l0) and math.isfinite(r0)):
    return None
  return -(l0 + r0) * 0.5, r0 - l0, p


def _clip(x, lo, hi):
  return lo if x < lo else hi if x > hi else x


class LaneCenterCorrect:
  def __init__(self, params=None) -> None:
    self.params = params
    self.enabled = True
    self.c_m = 0.0            # offset (m, +right) currently being compensated
    self.k = 0.0              # curvature added (1/m), = -GAIN_PER_M * c_m
    self.o_f = 0.0            # smoothed measured offset (m, +right)
    self._o_f_valid = False
    self._last_raw = None
    self.dwell = 0.0
    self.dwell_sign = 0
    self.armed = False
    self._bad_s = 0.0
    self._resetting = False   # lane change / jump: finish the ~1 s fade-out before learning again
    self._frame = -1
    self.state = "init"       # for tests / debugging: off, idle, waiting, armed, hold, fade, reset

  # -- params ---------------------------------------------------------------
  def _read_params(self) -> None:
    self._frame += 1
    if self.params is None or self._frame % 100:
      return
    try:
      self.enabled = bool(self.params.get_bool(PARAM_ENABLED))
    except Exception:
      self.enabled = True

  # -- state ----------------------------------------------------------------
  def reset(self) -> None:
    """Hard zero (calibration reset, disabled)."""
    self.c_m = 0.0
    self.k = 0.0
    self._resetting = False
    self._forget()

  def _forget(self) -> None:
    self.dwell = 0.0
    self.dwell_sign = 0
    self.armed = False
    self._o_f_valid = False
    self._last_raw = None

  def _move_to_zero(self, rate: float, dt: float) -> None:
    step = rate * dt
    if abs(self.c_m) <= step:
      self.c_m = 0.0
    else:
      self.c_m -= math.copysign(step, self.c_m)

  def _set_k(self) -> None:
    self.c_m = _clip(self.c_m, -C_MAX_M, C_MAX_M)
    self.k = -GAIN_PER_M * self.c_m

  def _valid(self, geom, model_k, v_ego, lat_active, blocked) -> bool:
    if blocked or not lat_active or v_ego < MIN_SPEED or geom is None:
      return False
    off, width, prob = geom
    if prob < MIN_PROB or not (WIDTH_MIN <= width <= WIDTH_MAX) or abs(off) > OFFSET_MAX_SANE_M:
      return False
    return abs(model_k) <= STRAIGHT_K

  # -- core update (one model frame; dt is the time since the last one) ----
  def update(self, geom, model_k: float, v_ego: float, lat_active: bool, blocked: bool,
             lane_change: bool, dt: float) -> float:
    """Advance one step. Returns the curvature to add (1/m)."""
    if lane_change:
      # Every lane starts from zero: forget the wait and fade out fast.
      self._resetting = True
    if self._resetting:
      self._forget()
      self._bad_s = 0.0
      self._move_to_zero(RATE_RESET_M_S, dt)
      self._resetting = self.c_m != 0.0 or lane_change
      self.state = "reset"
      self._set_k()
      return self.k

    ok = self._valid(geom, model_k, v_ego, lat_active, blocked)
    if ok:
      raw = geom[0]
      if self._last_raw is not None and abs(raw - self._last_raw) > JUMP_M:
        # Lane lines re-indexed (a lane change the stalk logic did not see).
        self._last_raw = raw
        self._resetting = True
        self._forget()
        self._last_raw = raw
        self._move_to_zero(RATE_RESET_M_S, dt)
        self._resetting = self.c_m != 0.0
        self.state = "reset"
        self._set_k()
        return self.k
      self._last_raw = raw

    if not ok:
      self._bad_s += dt
      self._last_raw = None
      if self._bad_s <= GRACE_S:
        self.state = "hold" if abs(self.c_m) > 0 else "idle"
        return self.k
      self.dwell = 0.0
      self.dwell_sign = 0
      self.armed = False
      self._o_f_valid = False
      self._move_to_zero(RATE_FADE_M_S, dt)
      self.state = "fade" if self.c_m != 0.0 else "idle"
      self._set_k()
      return self.k

    self._bad_s = 0.0
    raw = geom[0]
    if not self._o_f_valid:
      self.o_f = raw
      self._o_f_valid = True
    else:
      self.o_f += (raw - self.o_f) * min(dt / OFFSET_TAU_S, 1.0)
    o = self.o_f
    mag = abs(o)
    sign = 1 if o > 0 else -1

    # 9 s wait: offset beyond 0.30 m on one side. A dip below 0.20 m restarts it.
    if mag >= ARM_OFFSET_M and (self.dwell_sign in (0, sign)):
      self.dwell_sign = sign
      self.dwell += dt
    elif mag < ARM_HOLD_OFFSET_M or (self.dwell_sign and sign != self.dwell_sign and mag >= ARM_OFFSET_M):
      self.dwell = 0.0
      self.dwell_sign = 0
      if mag >= ARM_OFFSET_M:
        self.dwell_sign = sign
        self.dwell = dt
    if not self.armed and self.dwell >= ARM_DWELL_S:
      self.armed = True
    if self.armed and mag < RELEASE_M:
      self.armed = False
      self.dwell = 0.0
      self.dwell_sign = 0

    # A held correction that now over-corrects (offset on the other side) unwinds.
    overcorrect = self.c_m != 0.0 and o * self.c_m < 0.0 and mag >= UNWIND_M
    if self.armed or overcorrect:
      err = o - math.copysign(min(mag, DEADBAND_M), o)
      self.c_m += _clip(KI_PER_S * err, -RATE_UP_M_S, RATE_UP_M_S) * dt
      self.state = "armed" if self.armed else "unwind"
    else:
      self.state = "hold" if self.c_m != 0.0 else ("waiting" if self.dwell > 0.0 else "idle")
    self._set_k()
    return self.k

  # -- controlsd entry -------------------------------------------------------
  def apply(self, model_k: float, model_v2, v_ego: float, lat_active: bool, blocked: bool,
            lane_change: bool, model_updated: bool, dt: float = 0.05, calibrated: bool = True) -> float:
    """Return model_k plus the correction.

    blocked: any other steering logic or driver input (override, cone, roundabout, ...).
    lane_change: lane change in progress / armed or a blinker lamp on.
    Almost every cycle is model_updated=False and only adds the current value.
    """
    if not calibrated:
      self.reset()
      return model_k
    if not model_updated:
      return model_k + self.k if self.enabled else model_k
    self._read_params()
    try:
      model_k, v_ego = float(model_k), float(v_ego)
    except (TypeError, ValueError):
      return model_k
    if not (math.isfinite(model_k) and math.isfinite(v_ego)):
      return model_k
    if not self.enabled:
      self.reset()
      self.state = "off"
      return model_k
    self.update(lane_geometry(model_v2), model_k, v_ego, bool(lat_active), bool(blocked),
                bool(lane_change), dt)
    return model_k + self.k
