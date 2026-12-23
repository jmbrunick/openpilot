"""Latched-blinker turn desire: tips stay lane changes, latched turns pulse turnLeft/turnRight."""
from types import SimpleNamespace

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper, DT_MDL
from openpilot.selfdrive.controls.lib.stalk_tip_turn import STALK_TIP_HOLD_S
from openpilot.selfdrive.nap.blinker_turn_desire.blinker_turn_desire import (
  BlinkerTurnDesire, TURN_REPULSE_S,
)

D = log.Desire
LCS = log.LaneChangeState


def cs(lever=0, left=False, right=False, v=10.0):
  return SimpleNamespace(vEgo=v, leftBlinker=left, rightBlinker=right,
                         steeringPressed=False, steeringTorque=0.0,
                         leftBlindspot=False, rightBlindspot=False,
                         turnSignalStalkState=lever, steeringAngleDeg=0.0)


def run(dh, c, n, lat=True, engaged=True):
  out = []
  for _ in range(n):
    dh.update(c, lat, 0.0, engaged=engaged)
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


def latch(dh, lever, hold_s=0.8):
  """Hold the stalk past the tip window, then let it spring back with the lamp on."""
  left, right = lever == 1, lever == 2
  seq = run(dh, cs(lever=lever, left=left, right=right), int(round(hold_s / DT_MDL)))
  return seq


# ---------------- tips: no regression ----------------

def test_left_tip_still_arms_lane_change_and_never_turns():
  dh = DesireHelper()
  run(dh, cs(), 2)
  seq = run(dh, cs(lever=1, left=True), 3)           # 0.15 s tap
  seq += run(dh, cs(left=True), 2)                   # released -> tip
  assert dh.lane_change_state == LCS.preLaneChange
  # lamps keep flashing (with dark gaps) while armed
  for k in range(120):
    on = (k % 10) < 6
    seq += run(dh, cs(left=on), 1)
  assert dh.lane_change_state == LCS.preLaneChange
  assert D.turnLeft not in seq and D.turnRight not in seq


def test_right_tip_still_arms_lane_change_and_never_turns():
  dh = DesireHelper()
  run(dh, cs(), 2)
  seq = run(dh, cs(lever=2, right=True), 3)
  seq += run(dh, cs(right=True), 2)
  assert dh.lane_change_state == LCS.preLaneChange
  for k in range(120):
    seq += run(dh, cs(right=(k % 10) < 6), 1)
  assert D.turnLeft not in seq and D.turnRight not in seq


def test_tip_then_nudge_emits_lane_change_desire():
  dh = DesireHelper()
  run(dh, cs(v=30), 2)
  run(dh, cs(lever=1, left=True, v=30), 3)
  run(dh, cs(left=True, v=30), 2)
  assert dh.lane_change_state == LCS.preLaneChange
  nudge = cs(left=True, v=30)
  nudge.steeringPressed = True
  nudge.steeringTorque = 1.0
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


def _model_ll(left_p: float, right_p: float):
  return SimpleNamespace(laneLineProbs=[0.0, left_p, right_p, 0.0], meta=SimpleNamespace(desirePrediction=[0.0] * 32))


def test_solid_side_lane_line_blocks_early_turn_desire_then_fires_cleanly():
  b = BlinkerTurnDesire()
  # Latch left blinker while approaching at 24 mph with strong left lane line (0.90)
  cs_approach = SimpleNamespace(leftBlinker=True, rightBlinker=False, turnSignalStalkState=1, vEgo=24.0 * 0.44704, steeringAngleDeg=0.5)
  m_solid = _model_ll(0.90, 0.90)
  desires = [b.update(cs_approach, engaged=True, lane_change_state=log.LaneChangeState.off, dt=0.05, model=m_solid) for _ in range(40)]
  assert b.active
  assert all(d == log.Desire.none for d in desires)
  # Intersection mouth opens: left lane line drops to 0.20 -> immediate rising edge on very next frame
  m_open = _model_ll(0.20, 0.20)
  d_open = b.update(cs_approach, engaged=True, lane_change_state=log.LaneChangeState.off, dt=0.05, model=m_open)
  assert d_open == log.Desire.turnLeft


def test_highway_speed_left_turn_bay_entry_stays_blocked_while_right_offramp_fires():
  # Left blinker at 52 mph crossing dashed line into a left-turn bay (sideLL=0.10): must stay blocked
  b_left = BlinkerTurnDesire()
  cs_left = SimpleNamespace(leftBlinker=True, rightBlinker=False, turnSignalStalkState=1, vEgo=52.0 * 0.44704, steeringAngleDeg=0.0)
  m_open = _model_ll(0.10, 0.10)
  for _ in range(20):
    assert b_left.update(cs_left, engaged=True, lane_change_state=log.LaneChangeState.off, dt=0.05, model=m_open) == log.Desire.none

  # Right blinker at 55 mph at an off-ramp gore (sideLL=0.25): allowed to fire
  b_right = BlinkerTurnDesire()
  cs_right = SimpleNamespace(leftBlinker=False, rightBlinker=True, turnSignalStalkState=2, vEgo=55.0 * 0.44704, steeringAngleDeg=0.0)
  out = [b_right.update(cs_right, engaged=True, lane_change_state=log.LaneChangeState.off, dt=0.05, model=_model_ll(0.80, 0.25)) for _ in range(15)]
  assert log.Desire.turnRight in out


def test_low_speed_crawl_and_mid_turn_not_blocked_by_lane_line():
  # Crawling <= 12 mph at stop bar: allowed even if laneLineProbs is still high
  b = BlinkerTurnDesire()
  cs_slow = SimpleNamespace(leftBlinker=True, rightBlinker=False, turnSignalStalkState=1, vEgo=8.0 * 0.44704, steeringAngleDeg=0.0)
  out = [b.update(cs_slow, engaged=True, lane_change_state=log.LaneChangeState.off, dt=0.05, model=_model_ll(0.85, 0.85)) for _ in range(15)]
  assert log.Desire.turnLeft in out

  # Already mid-turn (>= 25 deg into turn): lane-line flicker never re-blocks
  cs_mid = SimpleNamespace(leftBlinker=True, rightBlinker=False, turnSignalStalkState=1, vEgo=18.0 * 0.44704, steeringAngleDeg=35.0)
  assert b.update(cs_mid, engaged=True, lane_change_state=log.LaneChangeState.off, dt=0.05, model=_model_ll(0.90, 0.90)) == log.Desire.turnLeft
