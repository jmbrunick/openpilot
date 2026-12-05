"""Same-direction ALC nudge must not trip the emergency-yank cancel (Dec 5 2026, 1:10:28 PM CT).

Replays the logged 10 Hz carState torque of route 0000004c and the 1:07:50 change that stayed engaged,
through the real card (CarEvents) + controlsd + DesireHelper chain used by test_lane_change_confirm_replay.

Reconstruction note: the qlog is 10 Hz. At 1:10:28 the wheel torque dropped to +0.08 Nm 0.1 s after the
cancel only because the cancel released lateral, so the replay holds the last logged torque (+2.24 Nm) for
0.4 s, which is what the driver's push would have done without the cancel. On the old code that held
torque is a fast rise (>= 2.2 Nm for 0.10 s) and steerDisengage fires.
"""
from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.desire_helper import LaneChangeState
from openpilot.selfdrive.controls.lib.lane_change_nudge import (
  EMERGENCY_RISE_NM,
  EMERGENCY_SUSTAIN_S,
  EmergencyYankTracker,
  is_emergency_yank,
)
from openpilot.selfdrive.controls.lib.tests.test_lane_change_confirm_replay import (
  _armed_left,
  _hold,
  _upsample,
)
from openpilot.selfdrive.nap.alc_nudge_yank import (
  OPP_DIR_YANK_NM,
  SAME_DIR_YANK_NM,
  opposite_direction_is_yank,
  same_direction_nudge_is_confirm,
)

EventName = log.OnroadEvent.EventName
MPH = 0.44704
V_1310 = 68.4 * MPH
V_1307 = 43.0 * MPH

# (torque Nm, steeringPressed, stalk, left lamp, right lamp, hands-on, vEgo) from the qlog, left change.
# 1:10:27.828 .. 1:10:28.026 at 68.4 mph. Hands-on level is not in the qlog: 1 while pressed on the way
# up, 3 at the 2.24 Nm sample (worst case; same-direction level 3 alone is not an emergency).
R1310_TORQUE = [(0.33, 0, 1), (1.68, 0, 1), (2.24, 1, 3)]
# 1:07:49.925 .. 1:07:50.526 at 43 mph; this one stayed engaged and changed lanes.
R1307_TORQUE = [(0.02, 0, 0), (0.45, 0, 1), (0.91, 0, 1), (1.32, 1, 1), (1.36, 1, 1), (0.56, 1, 1), (-0.08, 0, 0)]


def _rows(series, v, sign=1.0):
  return [(sign * tq, pressed, 0, 1, 0, hands, v) for tq, pressed, hands in series]


def _run_after_arm(series, v, sign=1.0, tail=None):
  r = _armed_left(v=v)
  for row in _upsample(_rows(series, v, sign)):
    r.step(row)
  if tail is not None:
    _hold(r, tail[0], sign * tail[1], pressed=1, hands=3, v=v)
    _hold(r, 0.3, 0.1, v=v)
  return r


def test_threshold_pins():
  assert SAME_DIR_YANK_NM == 4.0
  assert OPP_DIR_YANK_NM == 1.5
  assert EMERGENCY_RISE_NM == 2.2   # the general fast-rise line itself is unchanged
  assert SAME_DIR_YANK_NM > 2.24    # the 1:10:28 sample is below the same-direction line
  assert SAME_DIR_YANK_NM > 3.5     # the old 0->3.5 Nm reference yank is now a same-direction confirm


def test_1310_replay_same_direction_stays_engaged():
  r = _run_after_arm(R1310_TORQUE, V_1310, tail=(0.4, 2.24))
  assert r.disengage_t == [], "steerDisengage must not fire (cancels steering and speed)"
  assert r.emergency_t == []
  assert r.first_t(LaneChangeState.laneChangeStarting) is not None, "the lane change must start"
  assert not r.takeover_t   # 2.24 Nm is under the 2.5 Nm takeover line


def test_1307_change_still_stays_engaged():
  r = _run_after_arm(R1307_TORQUE, V_1307)
  assert r.disengage_t == []
  assert r.emergency_t == []
  assert r.first_t(LaneChangeState.laneChangeStarting) is not None


def test_opposite_direction_same_series_still_cancels():
  r = _run_after_arm(R1310_TORQUE, V_1310, sign=-1.0, tail=(0.4, 2.24))
  assert r.disengage_t, "an opposite-direction yank must still steerDisengage"
  assert r.emergency_t
  assert r.dh.lane_change_state == LaneChangeState.off


def test_same_direction_spike_above_the_line_still_cancels():
  spike = [(0.33, 0, 1), (1.68, 0, 1), (SAME_DIR_YANK_NM + 0.3, 1, 3)]
  r = _run_after_arm(spike, V_1310, tail=(0.4, SAME_DIR_YANK_NM + 0.3))
  assert r.disengage_t, "same-direction spike above the line must still steerDisengage"
  assert r.emergency_t
  # Same-direction cancel is now above 4.0 Nm (the old 0->3.5 Nm reference is under the line).
  r = _armed_left()
  for k in range(60):
    tq = min(4.5, 4.5 * (k + 1) * 0.01 / 0.05)
    r.step((tq, 1, 0, 1, 0, 3 if tq > 2.0 else 1, 20.0))
  assert r.disengage_t and r.emergency_t


def test_predicate_edges():
  kw = {"hands_on_level": 1, "fast_rise": True, "over_torque": False}
  # same direction (left = positive), tipped: at or below the line is a confirm
  assert not is_emergency_yank(torque_nm=2.24, alc_direction=1, **kw)
  assert not is_emergency_yank(torque_nm=SAME_DIR_YANK_NM, alc_direction=1, **kw)
  assert not is_emergency_yank(torque_nm=-SAME_DIR_YANK_NM, alc_direction=2, **kw)
  assert is_emergency_yank(torque_nm=SAME_DIR_YANK_NM + 0.05, alc_direction=1, **kw)
  assert is_emergency_yank(torque_nm=-(SAME_DIR_YANK_NM + 0.05), alc_direction=2, **kw)
  # a 3.5 Nm same-direction rise is now a confirm (was the old cancel reference)
  assert not is_emergency_yank(torque_nm=3.5, alc_direction=1, **kw)
  # opposite direction, original 2.2 Nm fast-rise still cancels
  assert is_emergency_yank(torque_nm=-2.24, alc_direction=1, **kw)
  assert is_emergency_yank(torque_nm=2.24, alc_direction=2, **kw)
  # opposite direction, lower 1.5 Nm fast-rise cancels only during a lane change
  assert is_emergency_yank(torque_nm=-OPP_DIR_YANK_NM, alc_direction=1, hands_on_level=1,
                           fast_rise=False, over_torque=False, opp_fast_rise=True)
  assert not is_emergency_yank(torque_nm=-1.0, alc_direction=1, hands_on_level=1,
                               fast_rise=False, over_torque=False, opp_fast_rise=False)
  # outside a lane change: the 1.5 Nm opposite line does not apply
  assert not is_emergency_yank(torque_nm=-OPP_DIR_YANK_NM, alc_direction=0, hands_on_level=1,
                               fast_rise=False, over_torque=False, opp_fast_rise=True)
  assert is_emergency_yank(torque_nm=2.24, alc_direction=0, **kw)
  assert is_emergency_yank(torque_nm=-2.24, alc_direction=0, **kw)
  assert opposite_direction_is_yank(same_direction=False, alc_direction=1, opp_fast_rise=True)
  assert not opposite_direction_is_yank(same_direction=False, alc_direction=0, opp_fast_rise=True)
  assert not opposite_direction_is_yank(same_direction=True, alc_direction=1, opp_fast_rise=True)
  # no fast rise: the predicate is as before
  assert not is_emergency_yank(torque_nm=2.24, alc_direction=1, hands_on_level=1, fast_rise=False, over_torque=False)
  # the other emergency lines are untouched by the hook
  assert is_emergency_yank(torque_nm=-1.0, alc_direction=1, hands_on_level=3, fast_rise=False, over_torque=False)
  assert is_emergency_yank(torque_nm=-2.8, alc_direction=1, hands_on_level=1, fast_rise=False, over_torque=True)
  assert not same_direction_nudge_is_confirm(torque_nm=2.0, same_direction=False, alc_direction=1)
  assert not same_direction_nudge_is_confirm(torque_nm=2.0, same_direction=True, alc_direction=0)


def test_outside_a_lane_change_the_same_series_is_still_a_fast_rise():
  tracker = EmergencyYankTracker()
  fast = False
  for tq, _p, _h in _upsample([(t, p, h) for t, p, h in R1310_TORQUE]):
    fast = tracker.update(tq, 0.01)
  for _ in range(int(round(EMERGENCY_SUSTAIN_S / 0.01)) + 2):
    fast = tracker.update(2.24, 0.01)
  assert fast
  assert is_emergency_yank(torque_nm=2.24, hands_on_level=1, fast_rise=fast, over_torque=False, alc_direction=0)


def test_opposite_bounce_does_not_cancel():
  """Documented wheel bounce (washboard +/-0.8 Nm, 100 ms 1.0 Nm bumps) against a left change."""
  r = _armed_left(v=V_1310)
  # Washboard at 0.8 Nm, including opposite (negative) samples, 2 seconds.
  for k in range(40):
    tq = 0.8 if k % 2 == 0 else -0.8
    _hold(r, 0.05, tq, v=V_1310)
  # Isolated 1.0 Nm opposite bumps, one 10 Hz sample each (100 ms interpolated).
  v = V_1310
  for _ in range(5):
    for row in _upsample([(0.1, 0, 0, 1, 0, 0, v), (-1.0, 0, 0, 1, 0, 0, v), (0.1, 0, 0, 1, 0, 0, v)]):
      r.step(row)
  assert r.disengage_t == []
  assert r.emergency_t == []
  assert r.dh.lane_change_state != LaneChangeState.off


def test_opposite_yank_cancels_immediately():
  """A deliberate opposite yank to ~1.6 Nm, held briefly, must cancel without a fight."""
  r = _armed_left(v=V_1310)
  onset = r.t
  # Fast rise 0.2 -> 1.6 Nm in 0.12 s, then hold 0.15 s (above 1.5 Nm for > 0.10 s).
  for k in range(12):
    tq = -(0.2 + 1.4 * (k + 1) / 12)
    r.step((tq, 1, 0, 1, 0, 1, V_1310))
  _hold(r, 0.15, -1.6, pressed=1, hands=1, v=V_1310)
  assert r.disengage_t, "an opposite-direction yank at 1.6 Nm must steerDisengage"
  assert r.emergency_t
  assert r.disengage_t[0] - onset <= 0.30
  assert r.dh.lane_change_state == LaneChangeState.off

