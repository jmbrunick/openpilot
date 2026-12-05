"""NAP lane-center trim (steering only, removable).

Every ~20 s of valid straight driving, take the median lane-center offset from the
model's two ego lane lines and nudge a small, capped curvature that removes it.

Why: a small camera yaw error shifts every lane line sideways by about 0.3 m per
degree, so the car holds a constant offset the model cannot see. This is a slow
auto-adjust, not a fast lane-keeping loop. It never samples inside a curve, exit
or fork, and most controlsd cycles only add the already-learned trim.

controlsd calls LaneCenterTrim.apply(...) once per loop. Disabled or gated: output
unchanged.

SIGNS (checked against the Dec 5 08:33-08:37 qlog, route 49): device y and offset are +right,
and openpilot's desiredCurvature is POSITIVE = RIGHT turn (the model's own curvature went
negative, about -1.2e-4, when the car sat 0.5 m right of centre). So a car right of centre
(offset > 0) needs a NEGATIVE trim. The first version added +offset and pushed the car further
right (offset 0.14 -> 0.53 m in two minutes).

When the learned trim reaches 75% of its cap (or two straight windows in a row
show a median offset of 0.28 m or more), trim stops increasing and a once-per-drive
recalibrate banner is raised. selfdrived turns that into the on-road alert and the
off-road notice.

A Reset Calibration (or any live/extrinsics calibration status that is not
calibrated) zeros the trim immediately and learning starts over once the device
is calibrated again.
"""
from __future__ import annotations

import math

PARAM_ENABLED = "NAPLaneCenterTrim"  # BOOL, default On
OFFROAD_ALERT = "Offroad_LaneCenterTrim"

MIN_SPEED = 15.0
MIN_PROB = 0.7
WIDTH_MIN, WIDTH_MAX = 2.8, 4.6
WIDTH_JUMP_M = 0.4
STRAIGHT_K = 3.0e-4
OFFSET_JUMP_M = 0.4
SAMPLE_DT = 0.5          # seconds between offset looks
SAMPLE_EVERY = 10        # model frames between looks (20 Hz * 0.5 s); integer, no float drift
WINDOW_S = 20.0          # seconds of valid straight samples per adjust
WINDOW_SAMPLES = 40      # WINDOW_S / SAMPLE_DT
MAX_SAMPLES = 48
K_CAP = 2.0e-4           # hard cap (1/m); ~0.18 m/s^2 at 30 m/s
WARN_FRAC = 0.75
WARN_TRIM = WARN_FRAC * K_CAP  # stop increasing here (1.5e-4)
WARN_OFFSET_M = 0.28     # two windows at or above this also warn
WARN_HOLD_S = 5.0
CONSEC_OFFSET_WINDOWS = 2
# Per-window trim step vs median residual (m). A 0.12 m bias (typical with a
# healthy calibration) moves trim by 3e-5; a persistent 0.30 m bias reaches
# WARN_TRIM in two windows. Much smaller than 2*offset/lookahead^2 so one
# window cannot slam the cap against the model's own lane-keeping.
GAIN_PER_M = 2.5e-4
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


def _median(xs):
  n = len(xs)
  if n == 0:
    return 0.0
  s = sorted(xs)
  mid = n // 2
  return s[mid] if n & 1 else 0.5 * (s[mid - 1] + s[mid])


def lane_geometry(model):
  """(offset +right at a short look-ahead, lane width, min line prob) or None."""
  try:
    lines, probs = list(model.laneLines), list(model.laneLineProbs)
    if len(lines) < 3 or len(probs) < 3:
      return None
    p = min(float(probs[1]), float(probs[2]))
    lx, ly = [float(v) for v in lines[1].x], [float(v) for v in lines[1].y]
    rx, ry = [float(v) for v in lines[2].x], [float(v) for v in lines[2].y]
  except (TypeError, ValueError, AttributeError):
    return None
  x = 8.0
  l0, r0 = _interp(lx, ly, x), _interp(rx, ry, x)
  if l0 is None or r0 is None or not (math.isfinite(l0) and math.isfinite(r0)):
    return None
  return -(l0 + r0) * 0.5, r0 - l0, p


class LaneCenterTrim:
  def __init__(self, params=None) -> None:
    self.params = params
    self.enabled = True
    self.trim = 0.0          # curvature added to the model (1/m)
    self.width_f = None
    self.k_f = 0.0           # smoothed |model curvature|
    self._last_off = None
    self._frame = -1
    self._sample_i = 0
    self._buf: list[float] = []
    self._valid_t = 0.0
    self._consec_large = 0
    self._warned = False
    self._alert_t = 0.0
    self.alert = False       # on-road banner; held WARN_HOLD_S, once per drive
    self.recalibrate = False # sticky this drive; off-road notice
    self.last_median = 0.0
    self.gated = "init"
    self.learning = False

  def _read_params(self) -> None:
    self._frame += 1
    if self.params is None or self._frame % 100:
      return
    try:
      self.enabled = bool(self.params.get_bool(PARAM_ENABLED))
    except Exception:
      self.enabled = True

  def _drop_window(self) -> None:
    self._buf.clear()
    self._valid_t = 0.0
    self._last_off = None

  def reset_learning(self) -> None:
    """Zero the trim and all learning/warning state (calibration reset or not calibrated)."""
    if (self.trim == 0.0 and not self._buf and not self._warned and not self.alert
        and not self.recalibrate and self._valid_t == 0.0 and self._alert_t == 0.0):
      return
    self.trim = 0.0
    self.width_f = None
    self.k_f = 0.0
    self._sample_i = 0
    self._consec_large = 0
    self._warned = False
    self._alert_t = 0.0
    self.alert = False
    self.recalibrate = False
    self.last_median = 0.0
    self.learning = False
    self.gated = "uncalibrated"
    self._drop_window()

  def _gate(self, model_k, v_ego, lat_active, blocked, geom) -> str:
    if not self.enabled:
      return "off"
    if blocked or not lat_active:
      return "blocked"
    if v_ego < MIN_SPEED:
      return "slow"
    if geom is None:
      return "nolines"
    _off, width, prob = geom
    if prob < MIN_PROB or not (WIDTH_MIN <= width <= WIDTH_MAX):
      return "weak"
    if abs(model_k) > STRAIGHT_K or self.k_f > STRAIGHT_K:
      return "curve"
    return ""

  def _raise_warning(self) -> None:
    if self._warned:
      return
    self._warned = True
    self.recalibrate = True
    self._alert_t = WARN_HOLD_S
    self.alert = True

  def _apply_window(self) -> None:
    median = _median(self._buf)
    self.last_median = median
    self._drop_window()
    if abs(median) >= WARN_OFFSET_M:
      self._consec_large += 1
    else:
      self._consec_large = 0
    step = -median * GAIN_PER_M   # +offset = right of centre; positive curvature = right, so steer negative
    at_stop = abs(self.trim) >= WARN_TRIM - 1e-12
    # Stop increasing toward the cap; still allow a step back if the residual flips.
    if at_stop and step * self.trim > 0.0:
      step = 0.0
    new_trim = min(max(self.trim + step, -WARN_TRIM), WARN_TRIM)
    new_trim = min(max(new_trim, -K_CAP), K_CAP)
    self.trim = new_trim
    if abs(self.trim) >= WARN_TRIM - 1e-12 or self._consec_large >= CONSEC_OFFSET_WINDOWS:
      self._raise_warning()

  def apply(self, model_k: float, model_v2, v_ego: float, lat_active: bool, blocked: bool,
            model_updated: bool, dt: float = LOOP_DT, calibrated: bool = True) -> float:
    """Return model_k plus the learned trim.

    blocked: lane change, blinker, override, cone/roundabout/maneuver.
    calibrated: False when extrinsics/live calibration is uncalibrated,
    recalibrating or invalid, or a Reset Calibration has just been triggered.
    Almost every cycle is model_updated=False and only adds the current trim.
    """
    if not calibrated:
      self.reset_learning()
      return model_k
    if not model_updated:
      return model_k if not self.enabled else model_k + self.trim

    self._read_params()
    try:
      model_k, v_ego = float(model_k), float(v_ego)
    except (TypeError, ValueError):
      return model_k
    if not (math.isfinite(model_k) and math.isfinite(v_ego)):
      return model_k

    if not self.enabled:
      self.trim = 0.0
      self.alert = False
      self._drop_window()
      return model_k

    if self._alert_t > 0.0:
      self._alert_t = max(0.0, self._alert_t - MODEL_DT)
      self.alert = self._alert_t > 0.0

    self.k_f += (min(abs(model_k), 2e-3) - self.k_f) * (MODEL_DT / 2.0)
    self._sample_i += 1
    if self._sample_i < SAMPLE_EVERY:
      return model_k + self.trim
    self._sample_i = 0

    geom = lane_geometry(model_v2)
    why = self._gate(model_k, v_ego, bool(lat_active), bool(blocked), geom)
    self.learning = False
    if why:
      self.gated = why
      if why in ("weak", "nolines", "jump"):
        self._drop_window()
      return model_k + self.trim

    off, width, _ = geom
    if self.width_f is None:
      self.width_f = width
    wide = width - self.width_f > WIDTH_JUMP_M
    self.width_f += (width - self.width_f) * (SAMPLE_DT / 3.0)
    jump = self._last_off is not None and abs(off - self._last_off) > OFFSET_JUMP_M
    self._last_off = off
    if wide or jump:
      self.gated = "jump"
      self._drop_window()
      return model_k + self.trim

    self.gated = ""
    self.learning = True
    if len(self._buf) < MAX_SAMPLES:
      self._buf.append(off)
    self._valid_t += SAMPLE_DT
    if len(self._buf) >= WINDOW_SAMPLES:
      self._apply_window()
    return model_k + self.trim
