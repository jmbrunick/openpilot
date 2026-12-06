import math
from itertools import pairwise
from types import SimpleNamespace as NS

from openpilot.selfdrive.nap.lane_center_correct import replay
from openpilot.selfdrive.nap.lane_center_correct.correct import (
  ARM_DWELL_S, C_MAX_M, GAIN_PER_M, GRACE_S, K_MAX, MIN_SPEED, RATE_FADE_M_S, RATE_UP_M_S,
  LaneCenterCorrect, lane_geometry,
)

DT = 0.05
GOOD = {"model_k": 0.0, "v_ego": 30.0, "lat_active": True, "blocked": False, "lane_change": False}


def geom(off=0.5, width=3.5, prob=0.95):
  return (off, width, prob)


def run(lc, seconds, off=0.5, width=3.5, prob=0.95, **kw):
  a = dict(GOOD)
  a.update(kw)
  ks = []
  for _ in range(int(round(seconds / DT))):
    ks.append(lc.update(geom(off, width, prob), a["model_k"], a["v_ego"], a["lat_active"],
                        a["blocked"], a["lane_change"], DT))
  return ks


def armed(off=0.6):
  lc = LaneCenterCorrect()
  run(lc, ARM_DWELL_S + 25.0, off=off)
  return lc


def test_idle_when_centered():
  lc = LaneCenterCorrect()
  ks = run(lc, 120, off=0.05)
  assert all(k == 0.0 for k in ks) and lc.c_m == 0.0


def test_small_offset_below_threshold_never_arms():
  lc = LaneCenterCorrect()
  ks = run(lc, 120, off=0.25)
  assert all(k == 0.0 for k in ks)


def test_waits_9s_then_pushes_toward_centre():
  lc = LaneCenterCorrect()
  early = run(lc, ARM_DWELL_S + 2.0 - 0.1 - 2.0)   # offset smoothing starts at the first sample
  assert all(k == 0.0 for k in early)
  later = run(lc, 12.0)
  assert later[-1] < 0.0          # car RIGHT of centre -> NEGATIVE curvature (right = +)
  assert any(k == 0.0 for k in later[:20])


def test_sign_left_of_centre_is_positive_curvature():
  lc = LaneCenterCorrect()
  ks = run(lc, 30, off=-0.5)
  assert ks[-1] > 0.0


def test_short_offset_burst_never_arms():
  lc = LaneCenterCorrect()
  run(lc, 6.0, off=0.6)
  ks = run(lc, 30.0, off=0.0)
  assert all(k == 0.0 for k in ks) and lc.c_m == 0.0


def test_cap_and_rate_limit():
  lc = LaneCenterCorrect()
  ks = run(lc, 200, off=1.0)
  assert max(abs(k) for k in ks) <= K_MAX + 1e-12
  assert math.isclose(abs(ks[-1]), K_MAX, rel_tol=1e-6)
  assert math.isclose(K_MAX, C_MAX_M * GAIN_PER_M)
  step_limit = RATE_UP_M_S * GAIN_PER_M * DT
  assert all(abs(b - a) <= step_limit + 1e-12 for a, b in pairwise(ks))
  # the full cap takes at least 30 s once armed
  first = next(i for i, k in enumerate(ks) if k != 0.0)
  full = next(i for i, k in enumerate(ks) if abs(k) >= K_MAX - 1e-12)
  assert (full - first) * DT >= C_MAX_M / RATE_UP_M_S - 0.5


def test_can_exceed_global_trim_cap_headroom():
  # trim pegged at -1.5e-4 (its 75% stop); this layer adds on top, bounded.
  lc = armed(0.8)
  total = -1.5e-4 + lc.k
  assert total < -1.5e-4 and abs(total) < 2.5e-4


def test_gates_never_arm():
  cases = [
    {"blocked": True}, {"lat_active": False}, {"v_ego": MIN_SPEED - 1.0},
    {"model_k": 5e-4}, {"model_k": -5e-4}, {"prob": 0.5}, {"width": 2.5}, {"width": 4.8},
    {"off": 2.5},
  ]
  for c in cases:
    lc = LaneCenterCorrect()
    kw = {k: v for k, v in c.items() if k in ("blocked", "lat_active", "v_ego", "model_k")}
    gk = {k: v for k, v in c.items() if k in ("prob", "width", "off")}
    ks = run(lc, 60, **gk, **kw)
    assert all(k == 0.0 for k in ks), c


def test_no_geometry_never_arms():
  lc = LaneCenterCorrect()
  for _ in range(1200):
    assert lc.update(None, 0.0, 30.0, True, False, False, DT) == 0.0


def test_holds_then_fades_when_conditions_drop():
  lc = armed()
  k0 = lc.k
  assert k0 != 0.0
  held = run(lc, GRACE_S - 0.2, blocked=True)
  assert all(k == k0 for k in held)                   # grace: unchanged
  faded = run(lc, 40.0, blocked=True)
  assert faded[-1] == 0.0
  mags = [abs(k) for k in faded]
  assert all(b <= a + 1e-15 for a, b in pairwise(mags))   # monotone smooth fade
  step_limit = RATE_FADE_M_S * GAIN_PER_M * DT
  assert all(abs(b - a) <= step_limit + 1e-12 for a, b in pairwise(faded))


def test_curve_drops_conditions_then_recovers_with_new_wait():
  lc = armed()
  run(lc, 60.0, model_k=1e-3)            # curve: fades out, wait forgotten
  assert lc.c_m == 0.0
  early = run(lc, ARM_DWELL_S - 2.0)
  assert all(k == 0.0 for k in early)


def test_lane_change_resets_fast_and_restarts_wait():
  lc = armed()
  assert lc.k != 0.0
  ks = run(lc, 1.2, lane_change=True)
  assert ks[-1] == 0.0
  mags = [abs(k) for k in ks]
  assert all(b <= a + 1e-15 for a, b in pairwise(mags))
  assert lc.state == "reset" and lc.dwell == 0.0
  after = run(lc, ARM_DWELL_S - 2.0, off=0.6)
  assert all(k == 0.0 for k in after)    # every lane starts from zero


def test_lane_line_jump_counts_as_lane_change():
  lc = armed(0.6)
  lc.update(geom(-0.5), 0.0, 30.0, True, False, False, DT)     # re-indexed lines: 0.6 -> -0.5
  assert lc.state == "reset" and not lc.armed
  run(lc, 2.0, off=-0.5)
  assert lc.c_m == 0.0


def test_holds_value_when_centered_no_oscillation():
  lc = LaneCenterCorrect()
  run(lc, 40.0, off=0.6)
  c = lc.c_m
  assert c > 0.0
  ks = run(lc, 60.0, off=0.12)     # now near centre: hold (no unwind, no push)
  assert all(k == ks[0] for k in ks)
  assert lc.c_m == c


def test_unwinds_when_offset_flips_side():
  lc = armed(0.6)
  c0 = lc.c_m
  run(lc, 40.0, off=-0.5)
  assert lc.c_m < c0


def test_param_off_and_calibration_reset():
  class P:
    def __init__(self, v):
      self.v = v

    def get_bool(self, k):
      return self.v
  m = model_lines(0.6)
  lc = LaneCenterCorrect(P(False))
  for _ in range(400):
    assert lc.apply(1e-5, m, 30.0, True, False, False, True) == 1e-5
  lc = LaneCenterCorrect(P(True))
  for _ in range(int((ARM_DWELL_S + 20) / DT)):
    out = lc.apply(1e-5, m, 30.0, True, False, False, True, dt=DT)
  assert out < 1e-5
  k = lc.k
  # most loop cycles (no model update) just add the stored value
  assert lc.apply(1e-5, m, 30.0, True, False, False, False) == 1e-5 + k
  # uncalibrated zeroes at once
  assert lc.apply(1e-5, m, 30.0, True, False, False, True, calibrated=False) == 1e-5
  assert lc.k == 0.0 and lc.c_m == 0.0


def model_lines(offset=0.0, width=3.6, prob=0.95):
  xs = [float(i) for i in range(0, 120, 5)]
  l = -width / 2 - offset
  r = width / 2 - offset
  def mk(y):
    return NS(x=xs, y=[y] * len(xs))
  return NS(laneLines=[mk(-9), mk(l), mk(r), mk(9)], laneLineProbs=[0.5, prob, prob, 0.5])


def test_lane_geometry_sign_and_width():
  off, width, prob = lane_geometry(model_lines(0.4, 3.6, 0.9))
  assert math.isclose(off, 0.4, abs_tol=1e-9) and math.isclose(width, 3.6) and prob == 0.9
  assert lane_geometry(NS(laneLines=[], laneLineProbs=[])) is None


def closed_loop(bias, secs=240.0, trim=-1.5e-4):
  """Real openpilot signs: curvature + = RIGHT, offset + = right. bias = steady push right."""
  ke, kp, v = 2.8e-4, 0.033, 30.0
  lc = LaneCenterCorrect()
  e = psi = 0.0
  dt = 0.01
  hist = []
  ktot = []
  for i in range(int(secs / dt)):
    k_model = -(ke * e + kp * psi) + bias + trim
    k_out = lc.apply(k_model, model_lines(e), v, True, False, False, i % 5 == 0, dt=0.05)
    psi += v * k_out * dt
    e += v * psi * dt
    hist.append(e)
    ktot.append(k_out - k_model)
  return lc, hist, ktot


def test_closed_loop_left_lane_case_is_improved():
  # trim pegged; left lane adds a push so the car settles ~0.5 m right of centre.
  bias = 1.5e-4 + 1.4e-4          # cancels the trim, +1.4e-4 net -> e = 0.5 m
  _lc, hist, ktot = closed_loop(bias)
  start = hist[int(20 / 0.01)]
  end = sum(hist[-1000:]) / 1000
  assert 0.45 < start < 0.55
  assert end < start - 0.15       # moves well toward the centre
  assert end < 0.35
  assert max(abs(k) for k in ktot) <= K_MAX + 1e-12


def test_closed_loop_centered_case_stays_idle():
  lc, _hist, ktot = closed_loop(1.5e-4 + 0.5e-4)   # offset ~0.18 m: below the 0.30 m arm line
  assert all(k == 0.0 for k in ktot)
  assert lc.c_m == 0.0


def test_route4e_replay_windows():
  rows = replay.load()
  out = replay.run(rows)

  def stats(a, b):
    w = replay.window(out, a, b)
    return len(w), sum(1 for o in w if o[3] != 0.0), max(abs(o[3]) for o in w)
  # centred middle-lane stretches stay idle
  for a, b in (("18:12:56", "18:14:20"), ("18:15:00", "18:18:00"), ("18:33:00", "18:35:30")):
    n, act, kmax = stats(a, b)
    assert n > 50 and act == 0 and kmax == 0.0, (a, b)
  # left lane windows engage, bounded
  n, act, kmax = stats("18:30:55", "18:31:40")
  assert act / n > 0.6 and kmax <= K_MAX + 1e-12 and kmax > 5e-5
  n, act, kmax = stats("18:32:05", "18:32:44")
  assert act / n > 0.5 and kmax <= K_MAX + 1e-12
  # never active during a lane change / blinker sample
  bad = [o for r, o in zip(rows, out, strict=True) if (r[8] or r[9]) and o[3] != 0.0]
  assert not bad
  # whole drive: bounded
  assert max(abs(o[3]) for o in out) <= K_MAX + 1e-12
