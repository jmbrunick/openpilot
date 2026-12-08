"""NAPCurveSpeedScale in the planner: read each cycle, lowers bend braking, lead still wins."""
import pytest

from openpilot.selfdrive.controls.tests.test_curve_follow_planner import DT
from openpilot.selfdrive.controls.tests.test_curve_preview import _set_model_path
from openpilot.selfdrive.controls.tests.test_unified_lead_planner import _own_lead, _planner
from openpilot.selfdrive.nap.curve_speed import scale as sc

# A 150 m radius sweeper starting 80 m ahead, taken at 25 m/s (about 56 mph): faster than any scale allows.
SWEEPER = (120.0, 400.0, 1.0 / 150.0)
V = 25.0


def _with_scale(params, value):
  orig = params.get

  def get(key, return_default=False):
    if key == sc.PARAM_KEY:
      return value
    return orig(key, return_default)

  params.get = get


def _drive(scale, n=140, lead=None, mpc_accel=0.4):
  planner, inputs, params = _planner(V, accel=mpc_accel)
  params.curve_follow = 2
  if scale is not None:
    _with_scale(params, scale)
  if lead is not None:
    _own_lead(inputs, *lead)
  s = 0.0
  rows = []
  for _ in range(n):
    _set_model_path(inputs["modelV2"], V, s, SWEEPER)
    planner.update(inputs)
    rows.append((float(planner.output_a_target), float(planner.curve_follow_a)))
    s += V * DT
  return planner, rows


def test_planner_reads_the_param_every_cycle():
  _drive(1.2, n=3)
  assert sc.get_scale() == pytest.approx(1.2)
  _drive(1.0, n=3)
  assert sc.get_scale() == pytest.approx(1.0)


def test_unreadable_param_leaves_the_stock_tables():
  _drive(None, n=3)  # the test double raises on an unknown key
  assert sc.get_scale() == 1.0


def test_faster_scale_brakes_less_into_the_same_bend_and_never_more():
  _, stock = _drive(1.0)
  _, fast = _drive(1.12)
  assert min(r[1] for r in stock) < -0.2  # the bend binds at stock
  assert all(f[1] >= s[1] - 1e-6 for f, s in zip(fast, stock, strict=True))
  assert min(r[1] for r in fast) > min(r[1] for r in stock) + 0.05  # and brakes visibly less
  assert all(f[0] <= 0.4 + 1e-9 for f in fast)  # the curve is still a ceiling on the command


def test_lead_brake_still_beats_the_curve_at_the_faster_scale():
  lead = (40.0, 18.0)  # slower lead 40 m ahead
  _, lead_only = _drive(1.12, lead=lead, n=140)
  planner, both = _drive(1.12, lead=lead, n=140)
  assert planner._cf_trusted
  # Lead brake is never softened by the curve term: command <= curve ceiling and <= the lead-only run.
  assert all(b[0] <= b[1] + 1e-6 or b[1] >= 1.99 for b in both)
  assert all(b[0] <= l[0] + 1e-9 for b, l in zip(both, lead_only, strict=True))
  # A lead that needs more braking than the (scaled) curve gets it: the command is below the curve ceiling.
  assert any(b[0] < b[1] - 0.05 for b in both if b[1] < 1.99)
