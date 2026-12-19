import math
from types import SimpleNamespace as NS

from openpilot.selfdrive.nap.lane_center_trim.trim import (
  GAIN_PER_M, K_CAP, WARN_HOLD_S, WARN_OFFSET_M, WARN_TRIM, WINDOW_S,
  LaneCenterTrim,
)


def model(offset=0.0, width=3.6, prob=0.9):
  """Lane lines for a car `offset` m right of centre (+right)."""
  xs = [float(i) for i in range(0, 120, 5)]
  l = -width / 2 - offset
  r = width / 2 - offset
  def mk(y):
    return NS(x=xs, y=[y] * len(xs))
  return NS(laneLines=[mk(-9), mk(l), mk(r), mk(9)], laneLineProbs=[0.5, prob, prob, 0.5])


class Params:
  def __init__(self, v):
    self.v = v

  def get_bool(self, k):
    return self.v


def drive(t, seconds, offset_fn, k=0.0, v=30.0, lat=True, blocked=False, mdl=None, dt=0.01,
          calibrated=True):
  """Run controlsd-like cycles: 100 Hz apply, model updates every 5th cycle (20 Hz)."""
  steps = int(round(seconds / dt))
  for i in range(steps):
    off = offset_fn() if callable(offset_fn) else offset_fn
    m = mdl if mdl is not None else model(off)
    t.apply(k, m, v, lat, blocked, i % 5 == 0, dt=dt, calibrated=calibrated)
  return t


def simulate(trim_sign=1.0, b=7.4e-5, secs=400, v=30.0):
  """Car in the REAL openpilot sign convention: positive curvature = RIGHT turn, offset +right.

  Model lane-keeping loop settles in a few s; b is a constant push to the right (yaw bias).
  trim_sign=-1 flips the module's output to emulate the Dec 5 sign bug.
  """
  ke, kp = 2.8e-4, 0.033
  t = LaneCenterTrim()
  e = psi = 0.0               # e: m right of centre; psi: heading, + = turning right
  dt = 0.01
  hist = []
  for i in range(int(secs / dt)):
    k_model = -(ke * e + kp * psi) + b
    k_out = t.apply(k_model, model(e), v, True, False, i % 5 == 0, dt=dt)
    k_out = k_model + trim_sign * (k_out - k_model)
    psi += v * k_out * dt
    e += v * psi * dt
    hist.append(e)
  return t, hist


def test_closed_loop_removes_steady_offset():
  t, hist = simulate()
  assert hist[int(5 / 0.01)] < 0.5
  assert abs(hist[-1]) < 0.05
  assert max(abs(x) for x in hist) < 0.6
  assert t.trim < 0 and abs(t.trim) <= WARN_TRIM   # cancels a push to the right
  assert not t.alert and not t.recalibrate


def test_flipped_sign_would_grow_offset_and_hit_the_warning():
  # The Dec 5 bug: the same module with the wrong sign pushes the car outward until the cap.
  t, hist = simulate(trim_sign=-1.0, secs=200)
  assert hist[-1] > 0.4          # offset grew (was ~0.26 m with no trim)
  assert t.recalibrate           # and it ended at the warning/cap


def test_sign_matches_route_49_log():
  # qlog route 49 (ev-alpha 3d7b26c77), straight road, car 0.52 m right of centre: the model's own
  # curvature was -1.19e-4. The trim must have that same sign (a re-centering push), never the opposite.
  t = LaneCenterTrim()
  drive(t, WINDOW_S + 1, 0.52)
  model_recentering = -1.19e-4
  assert t.trim * model_recentering > 0
  # and the output curvature moves toward the model's re-centering direction
  assert t.apply(0.0, model(0.52), 30.0, True, False, False) * model_recentering > 0


def test_no_learning_in_curve_blocked_or_slow():
  for kw in ({"k": 2e-3}, {"blocked": True}, {"lat": False}, {"v": 10.0}):
    t = LaneCenterTrim()
    t.k_f = 2e-3
    drive(t, WINDOW_S * 2, 0.4, **kw)
    assert t.trim == 0.0, kw
    assert not t.recalibrate


def test_weak_or_odd_lane_ignored():
  for mdl in (model(0.4, prob=0.5), model(0.4, width=5.5), model(0.4, width=2.0)):
    t = LaneCenterTrim()
    drive(t, WINDOW_S * 2, 0.4, mdl=mdl)
    assert t.trim == 0.0


def test_exit_widening_does_not_update():
  t = LaneCenterTrim()
  drive(t, WINDOW_S + 2, 0.3)
  before = t.trim
  assert before < 0   # right of centre -> negative curvature (positive = right)
  # lane doubles in width over a short stretch (gore) with a growing apparent offset
  for i in range(int(10 / 0.01)):
    t.apply(0.0, model(0.3 + min(i, 200) * 0.01, width=3.6 + min(i, 200) * 0.02),
            30.0, True, False, i % 5 == 0, dt=0.01)
  assert abs(t.trim - before) < 1e-12


def test_windowed_median_updates_once_per_window():
  t = LaneCenterTrim()
  drive(t, WINDOW_S - 1, 0.20)
  assert t.trim == 0.0  # window not full yet
  drive(t, 2.0, 0.20)
  expected = -0.20 * GAIN_PER_M
  assert math.isclose(t.trim, expected, rel_tol=1e-6, abs_tol=1e-9)
  # next seconds of the same offset must not keep adding until another window completes
  held = t.trim
  drive(t, WINDOW_S - 2, 0.20)
  assert math.isclose(t.trim, held, rel_tol=1e-6, abs_tol=1e-9)
  drive(t, 3.0, 0.20)
  assert t.trim < held
  assert t.trim >= 2 * expected - 1e-12


def test_fast_path_is_add_only():
  t = LaneCenterTrim()
  t.trim = 1.0e-4
  mdl = model(1.0)
  for _ in range(10000):
    out = t.apply(1e-4, mdl, 30.0, True, False, False, dt=0.01)
    assert math.isclose(out, 2.0e-4, rel_tol=1e-12)
  assert t.trim == 1.0e-4
  assert t._buf == []


def test_trim_clamps_and_warning_fires_at_threshold():
  t = LaneCenterTrim()
  # One window of a 1 m right offset would request 2.5e-4, above WARN_TRIM.
  drive(t, WINDOW_S + 1, 1.0)
  assert math.isclose(t.trim, -WARN_TRIM, rel_tol=1e-9, abs_tol=1e-12)
  assert abs(t.trim) <= K_CAP
  assert t.alert and t.recalibrate
  # Further windows must not increase trim, and the banner is once per drive.
  drive(t, WARN_HOLD_S + WINDOW_S + 1, 1.0)
  assert math.isclose(t.trim, -WARN_TRIM, rel_tol=1e-9, abs_tol=1e-12)
  assert t.recalibrate
  assert not t.alert  # hold ended; not raised again


def test_warning_fires_on_two_large_offset_windows():
  t = LaneCenterTrim()
  drive(t, WINDOW_S + 1, WARN_OFFSET_M)
  assert t.trim < 0
  assert abs(t.trim) < WARN_TRIM
  assert not t.recalibrate  # first large window alone is not enough
  drive(t, WINDOW_S + 1, WARN_OFFSET_M)
  assert t.recalibrate and t.alert
  assert abs(t.trim) <= WARN_TRIM


def test_cap_and_sign():
  t = LaneCenterTrim()
  drive(t, WINDOW_S * 4, 1.0)
  assert math.isclose(t.trim, -WARN_TRIM, rel_tol=1e-9, abs_tol=1e-12)
  assert t.trim < 0  # car right of centre: steer left = negative curvature
  t2 = LaneCenterTrim()
  drive(t2, WINDOW_S + 1, -0.5)
  assert t2.trim > 0  # car left of centre: steer right = positive curvature
  assert not t2.recalibrate


def test_disabled_is_identity_and_clears():
  t = LaneCenterTrim(Params(False))
  # Force a params read (every 100 model frames).
  for _i in range(101):
    out = t.apply(1e-4, model(0.4), 30.0, True, False, True, dt=0.05)
  assert out == 1e-4
  assert t.trim == 0.0
  assert not t.alert


def test_garbage_inputs_safe():
  t = LaneCenterTrim()
  assert math.isnan(t.apply(float("nan"), None, 30.0, True, False, True))
  assert t.apply(1e-4, None, 30.0, True, False, True) == 1e-4

def test_resets_on_uncalibrated_and_relearns():
  t = LaneCenterTrim()
  drive(t, WINDOW_S + 1, 0.20)
  assert t.trim < 0
  learned = t.trim
  # Reset Calibration / not-calibrated must zero trim on the cheap 100 Hz path too.
  out = t.apply(1e-4, model(0.20), 30.0, True, False, False, calibrated=False)
  assert out == 1e-4
  assert t.trim == 0.0
  assert t._buf == []
  assert not t.alert and not t.recalibrate and not t._warned
  # Stay uncalibrated: do not learn.
  drive(t, WINDOW_S + 1, 0.20, calibrated=False)
  assert t.trim == 0.0
  # Recalibrating and invalid also clear (already zero) and block learning.
  for _ in range(3):
    t.trim = learned
    t.apply(1e-4, model(0.20), 30.0, True, False, True, calibrated=False)
    assert t.trim == 0.0
  # Once calibrated again, learning starts from scratch (one full window).
  drive(t, WINDOW_S - 1, 0.20)
  assert t.trim == 0.0
  drive(t, 2.0, 0.20)
  assert math.isclose(t.trim, -0.20 * GAIN_PER_M, rel_tol=1e-6, abs_tol=1e-9)


def test_calibration_reset_clears_warning_state():
  t = LaneCenterTrim()
  drive(t, WINDOW_S + 1, 1.0)
  assert t.recalibrate and t.alert
  assert math.isclose(t.trim, -WARN_TRIM, rel_tol=1e-9, abs_tol=1e-12)
  t.apply(0.0, model(1.0), 30.0, True, False, True, calibrated=False)
  assert t.trim == 0.0
  assert not t.alert and not t.recalibrate and not t._warned
