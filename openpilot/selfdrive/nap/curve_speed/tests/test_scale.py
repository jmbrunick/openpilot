"""NAPCurveSpeedScale: one speed scale for every curve speed source (longitudinal only)."""
import math
from pathlib import Path

import pytest

from openpilot.selfdrive.controls.lib import curve_max_hold as cmh
from openpilot.selfdrive.controls.lib import curve_preview as cp
from openpilot.selfdrive.controls.lib.curve_follow import curve_follow_raw, curve_speed_for_curvature as cf_speed
from openpilot.selfdrive.nap.curve_speed import median_table as mt
from openpilot.selfdrive.nap.curve_speed import scale as sc

ROOT = Path(__file__).resolve().parents[5]
RADII = [20.0, 48.0, 60.0, 85.0, 107.0, 125.0, 142.0, 184.0, 227.0, 260.0, 300.0, 400.0, 600.0]


class _Params:
  def __init__(self, value=None, boom=False):
    self.value, self.boom = value, boom

  def get(self, key, return_default=False):
    assert key == sc.PARAM_KEY and return_default
    if self.boom:
      raise RuntimeError("params down")
    return self.value


def test_stock_until_refreshed_and_default_is_1_12():
  assert sc.get_scale() == 1.0  # the conftest fixture starts every test on the stock tables
  assert sc.DEFAULT_SCALE == pytest.approx(1.12)
  assert sc.refresh(_Params(1.12)) == pytest.approx(1.12)
  assert sc.get_scale() == pytest.approx(1.12)
  assert sc.lat_factor() == pytest.approx(1.2544)  # speed 1.12x = cornering force 1.254x


@pytest.mark.parametrize("raw,want", [(1.2, 1.2), (9.0, sc.MAX_SCALE), (0.1, sc.MIN_SCALE), (-3, sc.MIN_SCALE),
                                      (float("nan"), 1.0), (float("inf"), 1.0), ("x", 1.0), (None, 1.0)])
def test_scale_is_range_limited_and_junk_is_stock(raw, want):
  assert sc.read_scale(_Params(raw)) == pytest.approx(want)


def test_unreadable_param_is_stock():
  assert sc.read_scale(_Params(boom=True)) == 1.0


def test_param_key_default_is_in_the_key_header():
  txt = (ROOT / "openpilot/common/nap_params_keys.h").read_text()
  assert '{"NAPCurveSpeedScale", {PERSISTENT, FLOAT, "1.12"}}' in txt
  assert '"NAPMapSpeedAccel"' in txt  # untouched by this change


@pytest.mark.parametrize("r", RADII)
def test_corner_speed_scales_up_to_the_steering_ceiling(r):
  stock = mt.corner_speed(1.0 / r)
  sc.set_scale(1.12)
  fast = mt.corner_speed(1.0 / r)
  assert fast >= stock - 1e-9
  assert fast <= stock * 1.12 + 1e-9
  assert fast * fast / r <= mt.LAT_CAP_MS2 + 1e-9  # never more cornering force than the steering ceiling
  if stock * 1.12 <= mt.steering_cap_speed(r):
    assert fast == pytest.approx(stock * 1.12)


def test_corner_speed_gains_where_the_ceiling_leaves_room():
  for r in (48.0, 85.0, 184.0, 227.0, 300.0):
    sc.set_scale(1.0)
    stock = mt.corner_speed(1.0 / r)
    sc.set_scale(1.12)
    assert mt.corner_speed(1.0 / r) == pytest.approx(1.12 * stock)


def test_corner_speed_scale_one_is_bit_identical_to_stock():
  base = [mt.corner_speed(1.0 / r) for r in RADII]
  sc.set_scale(1.0)
  assert [mt.corner_speed(1.0 / r) for r in RADII] == base
  assert base[0] == pytest.approx(min(mt.median_speed_for_radius(20.0), mt.steering_cap_speed(20.0)))


@pytest.mark.parametrize("v", [8.0, 15.0, 22.0, 30.0])
def test_comfort_table_scales_by_lat_factor_with_a_ceiling(v):
  stock = cmh.curve_lat_target_ms2(v)  # the stock table itself is untouched
  sc.set_scale(1.12)
  assert cmh.curve_lat_target_ms2(v) == pytest.approx(stock)
  new = sc.scale_lat_target(stock)
  assert new == pytest.approx(max(stock, min(stock * 1.2544, sc.LAT_CEILING_MS2)))
  assert new <= max(stock, sc.LAT_CEILING_MS2) + 1e-9


@pytest.mark.parametrize("r", [40.0, 60.0, 90.0, 150.0, 300.0, 600.0])
def test_reactive_curve_speed_is_faster_but_bounded(r):
  stock = cmh.curve_speed_for_curvature(1.0 / r)
  sc.set_scale(1.12)
  fast = cmh.curve_speed_for_curvature(1.0 / r)
  assert stock <= fast <= stock * 1.12 + 1e-6
  assert fast * fast / r <= sc.LAT_CEILING_MS2 + 1e-6 or fast == cmh.CURVE_SPEED_FLOOR_MS


def test_turn_total_accel_rises_but_stays_under_the_ceiling():
  for v in (8.0, 20.0, 30.0, 40.0):
    stock = cp.turn_total_accel_ms2(v)
    sc.set_scale(1.12)
    new = cp.turn_total_accel_ms2(v)
    sc.set_scale(1.0)
    assert stock <= new <= max(stock, sc.TOTAL_CEILING_MS2) + 1e-9
  sc.set_scale(1.12)
  assert cp.turn_total_accel_ms2(8.0) > 2.4


def test_slower_than_stock_scale_scales_everything_down():
  sc.set_scale(0.9)
  assert sc.scale_lat_target(cmh.curve_lat_target_ms2(15.0)) == pytest.approx(2.25 * 0.81)
  assert mt.corner_speed(1.0 / 227.0) < 18.85


def test_steering_ceilings_are_not_scaled():
  from openpilot.selfdrive.nap.curve_speed import emergency as em
  sc.set_scale(1.25)
  assert mt.LAT_CAP_MS2 == 2.8 and em.STEER_LAT_MS2 == 3.0 and sc.LAT_CEILING_MS2 <= mt.LAT_CAP_MS2
  assert mt.steering_cap_speed(142.0) == pytest.approx(math.sqrt(2.8 * 142.0))


def _bend_ceiling(v, r):
  """Raw curve-follow accel ceiling for a constant-radius bend 60 m ahead of speed v."""
  ts = [i * 0.5 for i in range(1, 12)]
  ds = [v * t for t in ts]
  ks = [1.0 / r] * len(ts)
  return curve_follow_raw(v, ts, ds, ks, [1.0] * len(ts))[0]


def test_curve_follow_brakes_less_for_the_same_bend_and_still_brakes_for_a_tight_one():
  v = 22.0
  old = _bend_ceiling(v, 120.0)
  sc.set_scale(1.12)
  new = _bend_ceiling(v, 120.0)
  assert old < 0.0 and new >= old  # still a bend, braking no harder than before
  assert _bend_ceiling(v, 40.0) < -0.5  # a tight bend still brakes hard


def test_curve_follow_envelope_is_the_same_scale_as_the_other_sources():
  sc.set_scale(1.12)
  for r in (85.0, 184.0, 300.0):
    k = 1.0 / r
    assert cf_speed(k) == pytest.approx(mt.corner_speed(k))


def test_hooks_are_wired_in_the_planner_and_card():
  planner = (ROOT / "openpilot/selfdrive/controls/lib/longitudinal_planner.py").read_text()
  card = (ROOT / "openpilot/selfdrive/car/card.py").read_text()
  assert "refresh_curve_speed_scale(self._params)" in planner
  assert "refresh_curve_speed_scale(self.params)" in card
  assert "get_scale()" in (ROOT / "openpilot/selfdrive/nap/curve_speed/median_table.py").read_text()
  assert "scale_lat_target(curve_lat_target_ms2(v))" in (ROOT / "openpilot/selfdrive/controls/lib/curve_max_hold.py").read_text()
  assert "scale_total_accel(" in (ROOT / "openpilot/selfdrive/controls/lib/curve_preview.py").read_text()
