from openpilot.selfdrive.nap.curve_speed.median_table import (
  LAT_CAP_MS2, MEDIAN_ROWS, corner_speed, median_speed_for_radius, steering_cap_speed,
)


def test_rows_are_the_table():
  for r, v, _ in MEDIAN_ROWS:
    assert abs(median_speed_for_radius(r) - v) < 1e-9


def test_monotone_in_radius():
  prev = 0.0
  for r in range(5, 1500, 3):
    v = corner_speed(1.0 / r)
    assert v >= prev - 1e-9
    prev = v


def test_never_over_steering_cap():
  for r in range(10, 2000, 7):
    v = corner_speed(1.0 / r)
    assert v * v / r <= LAT_CAP_MS2 + 1e-9
    assert v <= steering_cap_speed(r) + 1e-9


def test_straight_is_none():
  assert corner_speed(0.0) is None


# --- fast_speed_for_radius: same answers as the original walk from 0.5 m/s, far fewer steps (Dec 5 2026) ---
import math
import random

from openpilot.selfdrive.nap.curve_speed import median_table as mt


def _reference_fast_speed(r_m):
  """The original implementation: walk up from 0.5 m/s in 0.25 steps."""
  r = max(1.0, float(r_m))
  v = 0.5
  while v < 60.0 and v * v / r < mt._interp(v, mt.FAST_LAT_BP_MS, mt.FAST_LAT_MS2):
    v += 0.25
  return v


def test_fast_speed_matches_the_original_walk():
  rng = random.Random(5)
  radii = [rng.uniform(0.0, 3.0) for _ in range(50)]  # below 1 m clamps to 1
  radii += [10 ** rng.uniform(0.0, 6.0) for _ in range(20000)]
  radii += list(range(1, 4000)) + [1e5, 1e7, 1e12]
  for r in radii:
    assert mt.fast_speed_for_radius(r) == _reference_fast_speed(r), r


def test_fast_speed_matches_at_every_grid_boundary():
  """Radii where sqrt(min lat * r) lands exactly on a 0.25 m/s grid point (float edge)."""
  lat0 = min(mt.FAST_LAT_MS2)
  for k in range(260):
    v = 0.5 + 0.25 * k
    for r in (v * v / lat0, math.nextafter(v * v / lat0, 0.0), math.nextafter(v * v / lat0, math.inf)):
      assert mt.fast_speed_for_radius(r) == _reference_fast_speed(r), (k, r)


def test_fast_speed_gentle_bends_take_few_steps(monkeypatch):
  """A highway-gentle bend must not walk the whole 0.5..60 grid (that was ~65% of plannerd's CPU)."""
  calls = []
  real = mt._interp
  monkeypatch.setattr(mt, "_interp", lambda *a: calls.append(1) or real(*a))
  for r in (300.0, 800.0, 2000.0, 20000.0):
    calls.clear()
    mt.fast_speed_for_radius(r)
    assert len(calls) <= 60, (r, len(calls))
