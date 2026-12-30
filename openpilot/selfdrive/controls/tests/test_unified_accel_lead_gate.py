"""Matching an accelerating lead outside the set gap must not pulse.

Dec 29 16:02 CST (and again 16:09 and 16:10): following an accelerating
lead about 30 m ahead, ~10 m outside the set gap. Each time ego became
~0.4-0.8 mph faster than the lead, the kinematic gate handed the positive
matching command to a near-zero bound, the command fell from ~+0.8 to ~0,
the car coasted and fell behind, and the command jumped back: gas, coast,
gas, coast about every 2 s.

The gate now only hands a positive command to the bound in proportion to
how much of a real brake the bound is, and only while the lead is
accelerating and ego is outside the set gap.
"""
import pytest

from openpilot.selfdrive.controls.lib.unified_lead import gap_set_m, unified_follow_desired

MPH = 0.44704
TF = 0.9
VL = 40.0 * MPH


def _cmd(gap, dv_mph, a_lead, vl=VL, tf=TF):
  return unified_follow_desired(gap, vl + dv_mph * MPH, vl, a_lead, tf, model_prob=1.0, radar=True)


def test_accelerating_lead_outside_gap_keeps_matching_accel_through_gate_edge():
  # 16:02:27: gap 29.8 m, set gap ~19 m, lead accelerating ~0.75 m/s^2.
  matched = _cmd(29.8, 0.0, 0.75)
  assert matched > 0.6
  for dv in (0.3, 0.5, 0.8, 1.0):
    assert _cmd(29.8, dv, 0.75) > matched - 0.10, dv


def test_command_is_continuous_across_the_old_gate_edge():
  prev = _cmd(29.8, -0.5, 0.75)
  dv = -0.5
  while dv < 1.5:
    dv += 0.05
    cur = _cmd(29.8, dv, 0.75)
    assert abs(cur - prev) < 0.05, (dv, prev, cur)
    prev = cur


def test_lead_not_accelerating_still_coasts_on_a_slow_close():
  # Unchanged: a slow close with a steady lead eases to ~0, not a push.
  for dv in (0.8, 1.0):
    assert _cmd(29.8, dv, 0.0) <= 0.02


def test_braking_lead_is_unchanged_shape():
  assert _cmd(29.8, 0.0, -0.5) < 0.0
  assert _cmd(29.8, 1.0, -0.5) < _cmd(29.8, 0.0, -0.5)


@pytest.mark.parametrize("dv", [1.0, 2.0, 4.0, 6.0])
def test_inside_set_gap_is_unchanged_by_design(dv):
  # Inside the set gap the old gate stays: closing there still eases off.
  gap = gap_set_m(VL, TF) - 3.0
  assert _cmd(gap, dv, 0.75) <= _cmd(gap, 0.0, 0.75)


def test_fast_close_still_brakes_outside_gap():
  assert _cmd(30.0, 6.0, 0.75) < -0.3
  assert _cmd(30.0, 10.0, 0.75) < -0.8
