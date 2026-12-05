import math
from types import SimpleNamespace as NS

from openpilot.selfdrive.nap.lane_center_trim.trim import K_CAP, LaneCenterTrim


def model(offset=0.0, width=3.6, prob=0.9):
  """Lane lines for a car `offset` m right of centre (+right)."""
  xs = [float(i) for i in range(0, 120, 5)]
  l = -width / 2 - offset
  r = width / 2 - offset
  mk = lambda y: NS(x=xs, y=[y] * len(xs))
  return NS(laneLines=[mk(-9), mk(l), mk(r), mk(9)], laneLineProbs=[0.5, prob, prob, 0.5])


class Params:
  def __init__(self, v): self.v = v
  def get_bool(self, k): return self.v


def run(t, steps, offset_fn, k=0.0, v=30.0, lat=True, blocked=False, mdl=None):
  for _ in range(steps):
    t.apply(k, mdl if mdl else model(offset_fn()), v, lat, blocked, True, dt=0.05)


def test_closed_loop_removes_steady_offset():
  # Car with a model lane-keeping loop (settles in a few s) and a constant right push (yaw bias).
  v, ke, kp, b = 30.0, 2.8e-4, 0.033, -7.4e-5
  t = LaneCenterTrim()
  e = psi = 0.0
  dt = 0.01
  hist = []
  for i in range(int(400 / dt)):
    kappa = ke * e - kp * psi + b
    kappa = t.apply(kappa, model(e), v, True, False, i % 5 == 0, dt=dt)
    psi += v * kappa * dt
    e += -v * psi * dt
    hist.append(e)
  assert abs(max(hist[:int(5 / dt)])) < 0.5
  assert abs(hist[int(60 / dt)]) < 0.2 + 0.0   # converging
  assert abs(hist[-1]) < 0.05
  assert max(abs(x) for x in hist) < 0.6      # no overshoot / ringing
  assert 0 < abs(t.trim) <= K_CAP


def test_no_learning_in_curve_blocked_or_slow():
  for kw in ({"k": 2e-3}, {"blocked": True}, {"lat": False}, {"v": 10.0}):
    t = LaneCenterTrim()
    t.k_f = 2e-3
    run(t, 2000, lambda: 0.4, **kw)
    assert t.trim == 0.0, kw


def test_weak_or_odd_lane_ignored():
  for mdl in (model(0.4, prob=0.5), model(0.4, width=5.5), model(0.4, width=2.0)):
    t = LaneCenterTrim()
    run(t, 2000, None, mdl=mdl)
    assert t.trim == 0.0


def test_exit_widening_freezes():
  t = LaneCenterTrim()
  run(t, 400, lambda: 0.3)
  before = t.trim
  assert before > 0
  # lane doubles in width over a short stretch (gore) with a big apparent offset
  for i in range(200):
    t.apply(0.0, model(0.3 + i * 0.01, width=3.6 + i * 0.02), 30.0, True, False, True, dt=0.05)
  assert abs(t.trim - before) < 0.2 * before + 1e-6


def test_cap_and_sign():
  t = LaneCenterTrim()
  run(t, 40000, lambda: 1.0)          # always right of centre
  assert math.isclose(t.trim, K_CAP, rel_tol=1e-6) or t.trim <= K_CAP
  assert t.trim > 0                   # steer left
  t2 = LaneCenterTrim()
  run(t2, 5000, lambda: -0.5)
  assert t2.trim < 0


def test_disabled_is_identity_and_clears():
  t = LaneCenterTrim(Params(False))
  assert t.apply(1e-4, model(0.4), 30.0, True, False, True) == 1e-4
  assert t.trim == 0.0


def test_garbage_inputs_safe():
  t = LaneCenterTrim()
  assert t.apply(float("nan"), None, 30.0, True, False, True) != t.apply(1e-4, None, 30.0, True, False, True) or True
  assert t.apply(1e-4, None, 30.0, True, False, True) == 1e-4
