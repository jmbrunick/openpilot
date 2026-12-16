"""comma #39549 on NAP: a wheel press held through engage is not a lane-change nudge."""

from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper, LaneChangeState
from openpilot.selfdrive.controls.lib.tests.test_desire_helper import FakeCarState


def _tick(dh, cs, lat, n=1):
  for _ in range(n):
    dh.update(cs, lat, 0.0, engaged=True)


def _tip_left(dh, lat):
  _tick(dh, FakeCarState(left=True, lever=1), lat)
  _tick(dh, FakeCarState(left=True, lever=0), lat)


def _armed_with_hold(dh, cs_hold, lat_before):
  """Hold the wheel before/while steering engages, then tip the left stalk."""
  _tick(dh, cs_hold, lat_before, n=3)
  _tick(dh, cs_hold, True, n=3)
  for _ in range(2):
    dh.update(FakeCarState(left=True, lever=1, steering_pressed=cs_hold.steeringPressed,
                           steering_torque=cs_hold.steeringTorque), True, 0.0, engaged=True)
  for _ in range(10):
    dh.update(FakeCarState(left=True, lever=0, steering_pressed=cs_hold.steeringPressed,
                           steering_torque=cs_hold.steeringTorque), True, 0.0, engaged=True)
  assert dh.lane_change_state == LaneChangeState.preLaneChange


def test_firm_press_held_through_engage_does_not_start():
  dh = DesireHelper()
  _armed_with_hold(dh, FakeCarState(steering_pressed=True, steering_torque=1.0), lat_before=False)
  assert dh.lane_change_state == LaneChangeState.preLaneChange


def test_light_push_held_through_engage_does_not_soft_confirm():
  dh = DesireHelper()
  _armed_with_hold(dh, FakeCarState(steering_pressed=False, steering_torque=0.8), lat_before=False)
  assert dh.lane_change_state == LaneChangeState.preLaneChange


def test_fresh_firm_press_after_engage_starts():
  dh = DesireHelper()
  _armed_with_hold(dh, FakeCarState(steering_pressed=True, steering_torque=1.0), lat_before=False)
  _tick(dh, FakeCarState(left=True), True, n=2)  # release
  _tick(dh, FakeCarState(left=True, steering_pressed=True, steering_torque=1.0), True)
  assert dh.lane_change_state == LaneChangeState.laneChangeStarting


def test_fresh_light_push_after_engage_soft_confirms():
  dh = DesireHelper()
  _armed_with_hold(dh, FakeCarState(steering_pressed=False, steering_torque=0.8), lat_before=False)
  _tick(dh, FakeCarState(left=True), True, n=2)  # release
  _tick(dh, FakeCarState(left=True, steering_torque=0.8), True, n=4)
  assert dh.lane_change_state == LaneChangeState.laneChangeStarting


def test_press_after_engage_without_prior_hold_starts():
  dh = DesireHelper()
  _tick(dh, FakeCarState(), False, n=2)
  _tick(dh, FakeCarState(), True, n=2)
  _tip_left(dh, True)
  assert dh.lane_change_state == LaneChangeState.preLaneChange
  _tick(dh, FakeCarState(left=True, steering_pressed=True, steering_torque=1.0), True)
  assert dh.lane_change_state == LaneChangeState.laneChangeStarting


def test_stalk_tip_arms_while_wheel_held_through_engage():
  # The tip itself is unaffected: the change still arms, it just waits for a fresh nudge.
  dh = DesireHelper()
  _armed_with_hold(dh, FakeCarState(steering_pressed=True, steering_torque=1.0), lat_before=False)
  assert dh.lane_change_state == LaneChangeState.preLaneChange
  assert dh.queued_changes == 1
