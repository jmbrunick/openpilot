"""NAP lane-center trim (steering only, removable).

Slowly learns the car's steady left/right offset from the lane centre (measured from the
model's two ego lane lines) and adds a small, capped curvature that removes it.

Why: a small camera yaw error shifts every lane line sideways by about 0.3 m per degree,
so the car holds a constant offset the model cannot see. This is a slow integrator on top of
the model; it is not a fast lane-keeping loop and never reacts inside a curve, exit or fork.

controlsd calls LaneCenterTrim.apply(...) once per loop. Disabled or gated: output unchanged.
Positive curvature is left. Device y and offset are +right.
"""
from __future__ import annotations

import math

PARAM_ENABLED = "NAPLaneCenterTrim"   # BOOL, default On

MIN_SPEED = 15.0          # m/s
MIN_PROB = 0.7            # both ego lane lines
WIDTH_MIN, WIDTH_MAX = 2.8, 4.6
WIDTH_JUMP_M = 0.4        # width vs its 3 s average: lane widening = exit/fork/merge
STRAIGHT_K = 3.0e-4       # |model curvature| below this counts as straight (1/m)
STRAIGHT_K_PREV = 3.0e-4  # same, on the 2 s smoothed value
OFFSET_JUMP_M = 0.4       # offset change inside one model frame pair -> freeze
LOOKAHEAD_M = 40.0        # same lookahead as cone_avoid.offset_to_curvature at highway speed
TAU_OFFSET_S = 3.0        # offset smoothing
TI_S = 75.0               # integrator time constant
K_CAP = 2.0e-4            # max trim curvature (1/m), ~0.18 m/s^2 at 30 m/s
LEAK_TAU_S = 600.0        # stale trim fades when the car never gets clean straights
FREEZE_S = 3.0            # hold after a jump or a gate loss
MODEL_DT = 0.05
LOOP_DT = 0.01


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
  """(offset +right at the car, lane width, min line prob) or None."""
  try:
    lines, probs = list(model.laneLines), list(model.laneLineProbs)
    if len(lines) < 3 or len(probs) < 3:
      return None
    p = min(float(probs[1]), float(probs[2]))
    lx, ly = [float(v) for v in lines[1].x], [float(v) for v in lines[1].y]
    rx, ry = [float(v) for v in lines[2].x], [float(v) for v in lines[2].y]
  except (TypeError, ValueError, AttributeError):
    return None
  # The two lines are compared at the car's front, a short look-ahead where the model is steady.
  x = 8.0
  l0, r0 = _interp(lx, ly, x), _interp(rx, ry, x)
  if l0 is None or r0 is None or not (math.isfinite(l0) and math.isfinite(r0)):
    return None
  return -(l0 + r0) * 0.5, r0 - l0, p


class LaneCenterTrim:
  def __init__(self, params=None) -> None:
    self.params = params
    self.enabled = True
    self.trim = 0.0           # curvature added to the model (1/m)
    self.offset_f = 0.0       # smoothed offset, +right (m)
    self.width_f = None
    self.k_f = 0.0            # smoothed |model curvature|
    self.freeze_t = 0.0
    self._last_off = None
    self._frame = -1
    self.learning = False
    self.gated = "init"

  def _read_params(self) -> None:
    self._frame += 1
    if self.params is None or self._frame % 100:
      return
    try:
      self.enabled = bool(self.params.get_bool(PARAM_ENABLED))
    except Exception:
      self.enabled = True

  def _gate(self, model_k, v_ego, lat_active, blocked, model, geom) -> str:
    if not self.enabled:
      return "off"
    if blocked or not lat_active:
      return "blocked"
    if v_ego < MIN_SPEED:
      return "slow"
    if geom is None:
      return "nolines"
    off, width, prob = geom
    if prob < MIN_PROB or not (WIDTH_MIN <= width <= WIDTH_MAX):
      return "weak"
    if abs(model_k) > STRAIGHT_K or self.k_f > STRAIGHT_K_PREV:
      return "curve"
    return ""

  def apply(self, model_k: float, model_v2, v_ego: float, lat_active: bool, blocked: bool,
            model_updated: bool, dt: float = LOOP_DT) -> float:
    """Return model_k plus the learned trim. blocked: lane change, blinker, override, cone/roundabout/maneuver."""
    self._read_params()
    try:
      model_k, v_ego = float(model_k), float(v_ego)
    except (TypeError, ValueError):
      return model_k
    if not (math.isfinite(model_k) and math.isfinite(v_ego)):
      return model_k
    self.trim *= 1.0 - dt / LEAK_TAU_S
    if model_updated:
      self.k_f += (min(abs(model_k), 2e-3) - self.k_f) * (MODEL_DT / 2.0)
      geom = lane_geometry(model_v2)
      why = self._gate(model_k, v_ego, bool(lat_active), bool(blocked), model_v2, geom)
      if not why:
        off, width, _ = geom
        if self.width_f is None:
          self.width_f = width
        wide = width - self.width_f > WIDTH_JUMP_M
        self.width_f += (width - self.width_f) * (MODEL_DT / 3.0)
        jump = self._last_off is not None and abs(off - self._last_off) > OFFSET_JUMP_M
        self._last_off = off
        if wide or jump:
          self.freeze_t = FREEZE_S
          why = "jump"
        else:
          self.offset_f += (off - self.offset_f) * (MODEL_DT / TAU_OFFSET_S)
      else:
        self._last_off = None
        if why != "off":
          self.freeze_t = max(self.freeze_t, FREEZE_S if why in ("weak", "nolines") else 0.0)
      self.gated = why
      self.learning = not why and self.freeze_t <= 0.0
    if self.freeze_t > 0.0:
      self.freeze_t = max(0.0, self.freeze_t - dt)
      self.learning = False
    if not self.enabled:
      self.trim = 0.0
      return model_k
    if self.learning:
      ki = 2.0 / (LOOKAHEAD_M * LOOKAHEAD_M) / TI_S   # curvature per (m*s)
      self.trim += ki * self.offset_f * dt
    self.trim = min(max(self.trim, -K_CAP), K_CAP)
    return model_k + self.trim
