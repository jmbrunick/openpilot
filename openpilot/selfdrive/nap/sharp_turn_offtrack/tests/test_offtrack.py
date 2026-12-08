import math

import numpy as np

from openpilot.selfdrive.nap.sharp_turn_offtrack.offtrack import (
  K_FULL, K_ZERO, SHIFT_M, SPEED_FULL_MS, TAU_MAX_S, TAU_SLEW_S_PER_S, SPEED_ZERO_MS, SharpTurnOfftrack, curvature_weight, speed_weight, target_tau)

DT = 0.01
MPH = 0.44704


class P:
  def __init__(self, v): self.v = v
  def get_bool(self, k): return self.v


def drive(k_fn, v_fn, T, **kw):
  s = SharpTurnOfftrack()
  out = []
  for i in range(int(T / DT)):
    t = i * DT
    out.append(s.apply(k_fn(t), v_fn(t), kw.get("lat", True), kw.get("blocked", False)))
  return s, np.array(out)


def test_zero_effect_at_highway_speed_any_curvature():
  rng = np.random.default_rng(0)
  for v in (13.4, 15.0, 20.0, 29.0, 35.0):
    ks = rng.uniform(-0.03, 0.03, 600)
    s = SharpTurnOfftrack()
    out = [s.apply(float(k), v, True) for k in ks]
    assert out == [float(k) for k in ks]       # bit for bit
    assert s.tau == 0.0


def test_zero_effect_gentle_curvature_any_low_speed():
  rng = np.random.default_rng(1)
  for v in (0.5, 3.0, 6.0, 11.0, 12.0):
    ks = rng.uniform(-K_ZERO, K_ZERO, 600)
    s = SharpTurnOfftrack()
    out = [s.apply(float(k), v, True) for k in ks]
    assert out == [float(k) for k in ks]
    assert s.tau == 0.0


def test_highway_curve_70mph_and_ramp_45mph():
  for v, k in ((31.0, 0.004), (31.0, 0.02), (20.1, 0.008), (20.1, 0.02)):
    _, out = drive(lambda t, k=k: k, lambda t, v=v: v, 3.0)
    assert np.all(out == k)


def test_weights():
  assert speed_weight(SPEED_FULL_MS) == 1.0 and speed_weight(SPEED_ZERO_MS) == 0.0
  assert 0.0 < speed_weight(12.3) < 1.0
  assert curvature_weight(K_ZERO) == 0.0 and curvature_weight(K_FULL) == 1.0
  assert curvature_weight(-K_FULL) == 1.0
  assert target_tau(25 * MPH, 0.012) > 0.0
  assert target_tau(30 * MPH, 0.05) == 0.0


def test_disabled_lat_off_and_blocked_are_identity():
  v, k = 5.0, 0.1
  s = SharpTurnOfftrack(P(False))
  s._frame = 99
  assert s.apply(k, v, True) == k
  s2 = SharpTurnOfftrack()
  assert s2.apply(k, v, False) == k
  for _ in range(300):
    assert s2.apply(k, v, True, blocked=True) == k


def test_nan_is_passed_through_and_clears_state():
  s = SharpTurnOfftrack()
  for _ in range(100):
    s.apply(0.1, 5.0, True)
  assert math.isnan(s.apply(float("nan"), 5.0, True))
  assert s.tau == 0.0 and not s._buf


def test_delay_is_smooth_and_bounded():
  # curvature ramps 0 -> 0.1 at 4 m/s; no step in the output, never ahead of the input, never exceeds it
  def ramp(t):
    return min(0.1, 0.05 * t)

  s, out = drive(ramp, lambda t: 4.0, 6.0)
  ins = np.array([ramp(i * DT) for i in range(len(out))])
  assert np.max(np.abs(np.diff(out))) < 0.0025   # no step in the command
  assert np.all(out <= ins + 1e-12)
  assert abs(s.tau - min(TAU_MAX_S, SHIFT_M / 4.0)) < 1e-9


def test_tau_slew_limited():
  s = SharpTurnOfftrack()
  prev = 0.0
  for _ in range(200):
    s.apply(0.1, 5.0, True)
    assert abs(s.tau - prev) <= TAU_SLEW_S_PER_S * DT + 1e-12
    prev = s.tau


def test_exits_window_back_to_identity():
  s = SharpTurnOfftrack()
  for _ in range(200):
    s.apply(0.1, 5.0, True)
  assert s.tau > 0.1
  for _ in range(300):
    out = s.apply(0.0, 5.0, True)
  assert s.tau == 0.0 and out == 0.0


def _rear_inside_and_shift(tau_on):
  """Open-loop kinematic replay of the Dec 5 turn: speed 11 m/s, curvature 0 -> 0.0217 -> 0 over 20 s."""
  v = 11.0
  def kf(t):
    return 0.0217 * math.exp(-((t - 9.0) / 3.0) ** 2)

  def run(on):
    s = SharpTurnOfftrack() if on else None
    th = x = y = 0.0
    P = []
    for i in range(int(20 / DT)):
      k = kf(i * DT)
      kc = s.apply(k, v, True) if s else k
      th += v * kc * DT
      x += v * math.cos(th) * DT
      y += v * math.sin(th) * DT
      P.append((x, y, th))
    return np.array(P)
  return run(False), run(True)


def test_turn_like_dec5_swings_wide_by_at_least_40cm():
  base, new = _rear_inside_and_shift(True)
  # outside of a CCW turn is negative left-normal distance
  dev = []
  for p in new[::10]:
    d = np.hypot(base[:, 0] - p[0], base[:, 1] - p[1])
    j = int(np.argmin(d))
    h = base[j, 2]
    dev.append((p[0] - base[j, 0]) * -math.sin(h) + (p[1] - base[j, 1]) * math.cos(h))
  # heading change of this synthetic turn is ~40 deg, so SHIFT_M*sin(40deg) is about 0.65 m
  assert -1.2 < min(dev) < -0.4, min(dev)
  assert max(dev) < 0.05            # never swings to the inside


def _intersection(R, v, lead_s=2.0):
  k0 = 1.0 / R
  Tt = (math.pi / 2) * R / v
  tt = np.arange(0, Tt + lead_s + 12, DT)
  k = np.convolve(np.where((tt > lead_s) & (tt < lead_s + Tt), k0, 0.0), np.ones(100) / 100, "same")
  def run(on):
    s = SharpTurnOfftrack()
    th = x = y = 0.0
    P = []
    for ki in k:
      kc = s.apply(float(ki), v, True) if on else float(ki)
      th += v * kc * DT
      x += v * math.cos(th) * DT
      y += v * math.sin(th) * DT
      P.append((x, y, th))
    return np.array(P)
  return run(False), run(True)


def test_90deg_intersection_turns_swing_wide_and_end_heading_neutral():
  for R, v in ((12, 4.5), (15, 5.0), (25, 8.0), (50, 11.0)):
    base, new = _intersection(R, v)
    cross = []
    for i in range(0, len(base), 10):
      d = new[i, :2] - base[i, :2]
      h = base[i, 2]
      cross.append(-(d[0] * -math.sin(h) + d[1] * math.cos(h)))   # + = outside of the turn
    cross = np.array(cross)
    assert cross.max() > 0.7, (R, cross.max())        # clears the inside by >= 0.7 m, open loop
    assert cross.min() > -0.02, (R, cross.min())      # never swings to the inside
    assert abs(math.degrees(new[-1, 2] - base[-1, 2])) < 0.3   # same final heading: no leftover steering error
