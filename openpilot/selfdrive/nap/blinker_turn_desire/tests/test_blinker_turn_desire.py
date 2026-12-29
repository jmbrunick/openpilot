"""Latched-blinker turn desire: tips stay lane changes, latched turns gate on turn entry."""
from types import SimpleNamespace

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper, DT_MDL
from openpilot.selfdrive.controls.lib.stalk_tip_turn import STALK_TIP_HOLD_S
from openpilot.selfdrive.nap.blinker_turn_desire.blinker_turn_desire import (
  BlinkerTurnDesire,
  TURN_REPULSE_S,
  stop_map_dist_m,
  turn_entry_blocked,
  turn_entry_ready,
)

D = log.Desire
LCS = log.LaneChangeState
MPH = 0.44704


def cs(lever=0, left=False, right=False, v=0.5, steer=0.0, pressed=False, torque=0.0, standstill=False):
  return SimpleNamespace(vEgo=v, leftBlinker=left, rightBlinker=right,
                         steeringPressed=pressed, steeringTorque=torque,
                         leftBlindspot=False, rightBlindspot=False,
                         turnSignalStalkState=lever, steeringAngleDeg=steer,
                         standstill=standstill)


def run(dh, c, n, lat=True, engaged=True, model=None, stop_dist_m=None):
  out = []
  for _ in range(n):
    dh.update(c, lat, 0.0, model=model, engaged=engaged, stop_dist_m=stop_dist_m)
    out.append(dh.desire)
  return out


def rising_edges(seq, value):
  prev = D.none
  n = 0
  for d in seq:
    if d == value and prev != value:
      n += 1
    prev = d
  return n


def latch(dh, lever, hold_s=0.8, v=0.5):
  """Hold the stalk past the tip window, then let it spring back with the lamp on."""
  left, right = lever == 1, lever == 2
  seq = run(dh, cs(lever=lever, left=left, right=right, v=v), int(round(hold_s / DT_MDL)))
  return seq


def _model_ll(left_p: float, right_p: float):
  return SimpleNamespace(laneLineProbs=[0.0, left_p, right_p, 0.0], meta=SimpleNamespace(desirePrediction=[0.0] * 32))


# ---------------- tips: no regression ----------------

def test_left_tip_still_arms_lane_change_and_never_turns():
  dh = DesireHelper()
  run(dh, cs(v=10.0), 2)
  seq = run(dh, cs(lever=1, left=True, v=10.0), 3)   # 0.15 s tap
  seq += run(dh, cs(left=True, v=10.0), 2)           # released -> tip
  assert dh.lane_change_state == LCS.preLaneChange
  # lamps keep flashing (with dark gaps) while armed
  for k in range(120):
    on = (k % 10) < 6
    seq += run(dh, cs(left=on, v=10.0), 1)
  assert dh.lane_change_state == LCS.preLaneChange
  assert D.turnLeft not in seq and D.turnRight not in seq


def test_right_tip_still_arms_lane_change_and_never_turns():
  dh = DesireHelper()
  run(dh, cs(v=10.0), 2)
  seq = run(dh, cs(lever=2, right=True, v=10.0), 3)
  seq += run(dh, cs(right=True, v=10.0), 2)
  assert dh.lane_change_state == LCS.preLaneChange
  for k in range(120):
    seq += run(dh, cs(right=(k % 10) < 6, v=10.0), 1)
  assert D.turnLeft not in seq and D.turnRight not in seq


def test_tip_then_nudge_emits_lane_change_desire():
  dh = DesireHelper()
  run(dh, cs(v=30), 2)
  run(dh, cs(lever=1, left=True, v=30), 3)
  run(dh, cs(left=True, v=30), 2)
  assert dh.lane_change_state == LCS.preLaneChange
  nudge = cs(left=True, v=30, pressed=True, torque=1.0)
  seq = run(dh, nudge, 10)
  assert D.laneChangeLeft in seq
  assert D.turnLeft not in seq


# ---------------- latched blinker ----------------

def test_latched_left_emits_turn_left_and_holds_through_flash_gaps():
  dh = DesireHelper()
  run(dh, cs(), 2)
  seq = latch(dh, 1)
  assert D.turnLeft in seq
  assert dh.lane_change_state == LCS.off
  # stalk back to idle, lamp flashing
  held = []
  for k in range(60):
    held += run(dh, cs(left=(k % 10) < 6), 1)
  assert all(d in (D.turnLeft, D.none) for d in held)
  assert held.count(D.turnLeft) > 0.85 * len(held)
  assert D.turnRight not in held


def test_latched_right_emits_turn_right():
  dh = DesireHelper()
  run(dh, cs(), 2)
  seq = latch(dh, 2)
  for k in range(40):
    seq += run(dh, cs(right=(k % 10) < 6), 1)
  assert D.turnRight in seq
  assert D.turnLeft not in seq


def test_turn_ends_when_blinker_off():
  dh = DesireHelper()
  run(dh, cs(), 2)
  latch(dh, 1)
  run(dh, cs(left=True), 10)
  seq = run(dh, cs(), int(1.2 / DT_MDL))
  assert seq[-1] == D.none
  assert not dh._blinker_turn.active


def test_hazards_end_turn():
  dh = DesireHelper()
  run(dh, cs(), 2)
  latch(dh, 1)
  seq = run(dh, cs(left=True, right=True), 3)
  assert all(d == D.none for d in seq)


def test_disengage_ends_turn():
  dh = DesireHelper()
  run(dh, cs(), 2)
  latch(dh, 1)
  seq = run(dh, cs(left=True), 3, lat=False, engaged=False)
  assert all(d == D.none for d in seq)


def test_turn_desire_survives_lateral_release_while_engaged():
  # Past-the-cap Release drops latActive; the model should still be asked to turn.
  dh = DesireHelper()
  run(dh, cs(), 2)
  latch(dh, 1)
  seq = run(dh, cs(left=True), 10, lat=False, engaged=True)
  assert D.turnLeft in seq


def test_rising_edge_and_repulse():
  dh = DesireHelper()
  run(dh, cs(), 2)
  seq = latch(dh, 1, hold_s=0.6)
  seq += run(dh, cs(left=True), int(3.2 / DT_MDL))
  edges = rising_edges(seq, D.turnLeft)
  # one at the start, then roughly one per TURN_REPULSE_S
  assert 3 <= edges <= 6
  gaps = seq[seq.index(D.turnLeft):].count(D.none)
  assert 2 <= gaps <= 6  # only brief one-frame gaps


def test_turn_needs_hold_past_tip_window():
  b = BlinkerTurnDesire()
  for _ in range(int((STALK_TIP_HOLD_S - 0.1) / DT_MDL)):
    assert b.update(cs(lever=1, left=True), engaged=True, lane_change_state=LCS.off, dt=DT_MDL) == D.none


def test_module_opposite_blinker_clears():
  b = BlinkerTurnDesire()
  for _ in range(16):
    b.update(cs(lever=2, right=True), engaged=True, lane_change_state=LCS.off, dt=DT_MDL)
  assert b.active
  out = b.update(cs(left=True), engaged=True, lane_change_state=LCS.off, dt=DT_MDL)
  assert out == D.none and not b.active


def test_repulse_constant():
  assert TURN_REPULSE_S == 1.0


# ---------------- turn-entry readiness gate ----------------

def test_approach_with_faint_lane_line_at_28mph_and_17mph_stays_blocked():
  # Dec 26 11:08 AM (28 mph, sideLL=0.17) and 11:11 AM (17 mph, sideLL=0.01):
  # faint/missing lane lines must NOT unlock turn desire during approach.
  for speed_mph, ll_l, ll_r in ((28.0, 0.17, 0.10), (17.0, 0.01, 0.01)):
    b = BlinkerTurnDesire()
    c = cs(lever=1, left=True, v=speed_mph * MPH, steer=1.5)
    m = _model_ll(ll_l, ll_r)
    desires = [b.update(c, engaged=True, lane_change_state=LCS.off, dt=DT_MDL, model=m) for _ in range(40)]
    assert b.active
    assert all(d == D.none for d in desires)


def test_slowing_below_12mph_during_approach_stays_blocked():
  # Slowing from 18 mph through 12 mph down to 4 mph must NOT unlock turn early,
  # and countersteering away from the turn must NOT unlock it either.
  b = BlinkerTurnDesire()
  m_faint = _model_ll(0.05, 0.05)
  for speed_mph in (18.0, 14.0, 12.0, 10.0, 8.0, 6.0, 4.0):
    c = cs(lever=1, left=True, v=speed_mph * MPH, steer=0.5)
    for _ in range(10):
      assert b.update(c, engaged=True, lane_change_state=LCS.off, dt=DT_MDL, model=m_faint) == D.none
  assert b.active

  # Driver countersteering right (-2.5 Nm) while left blinker is latched stays blocked.
  c_counter = cs(lever=1, left=True, v=9.0 * MPH, steer=-15.0, pressed=True, torque=-2.5)
  for _ in range(10):
    assert b.update(c_counter, engaged=True, lane_change_state=LCS.off, dt=DT_MDL, model=m_faint) == D.none


def test_left_turn_across_solid_line_opens_when_stopped_and_latches_through_launch():
  # Solid center line (0.90) at a driveway / T-intersection / stop bar:
  # stays blocked during approach, opens once stopped / nearly stopped, and stays
  # latched as the car accelerates across the line.
  b = BlinkerTurnDesire()
  m_solid = _model_ll(0.90, 0.90)
  for _ in range(20):
    assert b.update(cs(lever=1, left=True, v=15.0 * MPH), engaged=True,
                    lane_change_state=LCS.off, dt=DT_MDL, model=m_solid) == D.none
  assert b.active

  # Car slows to near-stop (2.0 mph) at the turn point -> immediate rising edge
  d_stop = b.update(cs(lever=1, left=True, v=2.0 * MPH), engaged=True,
                    lane_change_state=LCS.off, dt=DT_MDL, model=m_solid)
  assert d_stop == D.turnLeft

  # Launching across the solid line (v rises to 10 mph while steer is still 10 deg) stays ready
  d_launch = b.update(cs(left=True, v=10.0 * MPH, steer=10.0), engaged=True,
                      lane_change_state=LCS.off, dt=DT_MDL, model=m_solid)
  assert d_launch == D.turnLeft


def test_left_turn_across_solid_line_opens_on_driver_nudge_and_latches():
  # Turning left across a solid center line into a driveway at 8 mph when the
  # driver nudges the wheel left: opens immediately and stays latched.
  b = BlinkerTurnDesire()
  m_solid = _model_ll(0.90, 0.90)
  for _ in range(20):
    assert b.update(cs(lever=1, left=True, v=12.0 * MPH), engaged=True,
                    lane_change_state=LCS.off, dt=DT_MDL, model=m_solid) == D.none

  d_nudge = b.update(cs(left=True, v=8.0 * MPH, steer=3.0, pressed=True, torque=1.2),
                     engaged=True, lane_change_state=LCS.off, dt=DT_MDL, model=m_solid)
  assert d_nudge == D.turnLeft

  # Stays ready after the driver relaxes the nudge
  d_after = b.update(cs(left=True, v=9.0 * MPH, steer=12.0, pressed=False, torque=0.0),
                     engaged=True, lane_change_state=LCS.off, dt=DT_MDL, model=m_solid)
  assert d_after == D.turnLeft


def test_left_turn_across_solid_line_opens_at_confirmed_close_stop_line():
  b = BlinkerTurnDesire()
  m_solid = _model_ll(0.90, 0.90)
  # Latch and stay blocked while 25 m away or while still fast (18 mph) at 8 m
  for _ in range(20):
    assert b.update(cs(lever=1, left=True, v=18.0 * MPH), engaged=True,
                    lane_change_state=LCS.off, dt=DT_MDL, model=m_solid, stop_dist_m=25.0) == D.none
  assert b.update(cs(left=True, v=18.0 * MPH), engaged=True,
                  lane_change_state=LCS.off, dt=DT_MDL, model=m_solid, stop_dist_m=8.0) == D.none

  # Within 10 m of confirmed stop line at turn-entry speed (8 mph) -> opens cleanly
  assert b.update(cs(left=True, v=8.0 * MPH), engaged=True,
                  lane_change_state=LCS.off, dt=DT_MDL, model=m_solid, stop_dist_m=8.0) == D.turnLeft


def test_highway_speed_left_turn_stays_blocked_while_right_offramp_gore_fires():
  # Left blinker at 52 mph stays blocked even with faint line or wheel nudge
  b_left = BlinkerTurnDesire()
  m_open = _model_ll(0.10, 0.10)
  for _ in range(20):
    assert b_left.update(cs(lever=1, left=True, v=52.0 * MPH, pressed=True, torque=1.0),
                         engaged=True, lane_change_state=LCS.off, dt=DT_MDL, model=m_open) == D.none

  # Right blinker at 55 mph: blocked while both lines strong, fires when right gore opens
  b_right = BlinkerTurnDesire()
  for _ in range(15):
    assert b_right.update(cs(lever=2, right=True, v=55.0 * MPH), engaged=True,
                          lane_change_state=LCS.off, dt=DT_MDL, model=_model_ll(0.85, 0.85)) == D.none
  assert b_right.update(cs(right=True, v=55.0 * MPH), engaged=True,
                        lane_change_state=LCS.off, dt=DT_MDL, model=_model_ll(0.80, 0.25)) == D.turnRight

  # Right blinker at 55 mph with both lines faint stays blocked (not an open gore)
  b_right_faint = BlinkerTurnDesire()
  for _ in range(15):
    assert b_right_faint.update(cs(lever=2, right=True, v=55.0 * MPH), engaged=True,
                                lane_change_state=LCS.off, dt=DT_MDL, model=m_open) == D.none


def test_mid_turn_steer_angle_is_always_ready():
  assert turn_entry_ready(1, v_ego=18.0 * MPH, steering_angle_deg=35.0, model=_model_ll(0.90, 0.90))
  assert not turn_entry_blocked(1, v_ego=18.0 * MPH, steering_angle_deg=35.0, model=_model_ll(0.90, 0.90))
  assert turn_entry_ready(2, v_ego=18.0 * MPH, steering_angle_deg=-35.0, model=_model_ll(0.90, 0.90))


def test_stop_map_dist_m_helper():
  sm_ok = SimpleNamespace(
    seen={"stopMapNAP": True},
    logMonoTime={"stopMapNAP": int(10.0e9), "carState": int(10.2e9)},
  )
  # SubMaster supports subscript access
  class FakeSM:
    def __init__(self, active, dist, age_s=0.1, seen=True):
      self.seen = {"stopMapNAP": seen}
      self.logMonoTime = {"stopMapNAP": int(10.0e9), "carState": int((10.0 + age_s) * 1e9)}
      self._m = SimpleNamespace(active=active, distM=dist)
    def __getitem__(self, k):
      return self._m

  assert stop_map_dist_m(FakeSM(True, 7.5, age_s=0.2)) == 7.5
  assert stop_map_dist_m(FakeSM(False, 7.5)) is None
  assert stop_map_dist_m(FakeSM(True, -1.0)) is None
  assert stop_map_dist_m(FakeSM(True, 7.5, age_s=3.0)) is None
  assert stop_map_dist_m(FakeSM(True, 7.5, seen=False)) is None
  assert stop_map_dist_m(sm_ok) is None


def test_braking_approach_does_not_unlock_on_cars_own_steer_angle():
  """Dec 26 1:38 PM bug: model auto-steering wheel >= 25 deg while driver is braking must NOT unlock turn desire."""
  from openpilot.selfdrive.nap.blinker_turn_desire.blinker_turn_desire import TurnState
  dh = DesireHelper()
  # Latch left blinker while braking toward a T-intersection at 15 mph.
  for _ in range(15):
    c = SimpleNamespace(
      vEgo=6.7, leftBlinker=True, rightBlinker=False, turnSignalStalkState=1,
      steeringAngleDeg=0.0, steeringPressed=False, steeringTorque=0.0,
      standstill=False, driverBrakeApplied=True, brakePressed=False,
      leftBlindspot=False, rightBlindspot=False,
    )
    dh.update(c, True, 0.0, engaged=True)
  assert dh._blinker_turn.state == TurnState.APPROACHING
  assert dh.desire == log.Desire.none

  # Car's own auto-steer hits 25..60 deg while driver is still braking (hands not steering left).
  for deg in (26.0, 40.0, 60.0):
    c = SimpleNamespace(
      vEgo=3.0, leftBlinker=True, rightBlinker=False, turnSignalStalkState=0,
      steeringAngleDeg=deg, steeringPressed=False, steeringTorque=-0.5,
      standstill=False, driverBrakeApplied=True, brakePressed=False,
      leftBlindspot=False, rightBlindspot=False,
    )
    dh.update(c, True, 0.0, engaged=True)
    assert dh._blinker_turn.state == TurnState.APPROACHING
    assert dh.desire == log.Desire.none

  # Once driver reaches near-stop (<= 2.5 mph), gate opens cleanly -> TURNING.
  c_stop = SimpleNamespace(
    vEgo=0.8, leftBlinker=True, rightBlinker=False, turnSignalStalkState=0,
    steeringAngleDeg=30.0, steeringPressed=False, steeringTorque=0.0,
    standstill=False, driverBrakeApplied=True, brakePressed=False,
    leftBlindspot=False, rightBlindspot=False,
  )
  dh.update(c_stop, True, 0.0, engaged=True)
  assert dh._blinker_turn.state == TurnState.TURNING
  assert dh.desire == log.Desire.turnLeft


def test_driver_nudge_while_braking_still_unlocks_turn():
  """Genuine driver steering input into the turn while braking DOES unlock."""
  from openpilot.selfdrive.nap.blinker_turn_desire.blinker_turn_desire import TurnState, turn_entry_ready
  assert turn_entry_ready(
    1, v_ego=4.0, steering_angle_deg=30.0,
    steering_pressed=True, steering_torque=1.2, driver_brake=True,
  )
  assert not turn_entry_ready(
    1, v_ego=4.0, steering_angle_deg=30.0,
    steering_pressed=False, steering_torque=-0.5, driver_brake=True,
  )
  # Rolling turn without braking (e.g. 1:19 PM bridge turnaround) still unlocks at >= 25 deg.
  assert turn_entry_ready(
    1, v_ego=7.5, steering_angle_deg=30.0,
    steering_pressed=False, steering_torque=0.0, driver_brake=False,
  )
  assert TurnState.IDLE == "idle"
