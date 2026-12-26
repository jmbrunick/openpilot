"""Wiping the driving model's turn-command memory (state_desire_q) via unified BlinkerTurnDesire."""
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.nap.blinker_turn_desire.blinker_turn_desire import (
  BlinkerTurnDesire, TURN_RESIDUAL_THRESHOLD, TurnState, wipe_state_desire_q,
)
from openpilot.selfdrive.nap.blinker_turn_desire.tests.test_blinker_turn_autocancel import (
  DT_MDL, Sim, offramp, turn90,
)

D = log.Desire
LCS = log.LaneChangeState


def cs(left=False, right=False, lever=0, v=10.0, steer=0.0):
  return SimpleNamespace(
    leftBlinker=left, rightBlinker=right, turnSignalStalkState=lever,
    vEgo=v, steeringAngleDeg=steer, steeringPressed=False, steeringTorque=0.0,
    leftBlindspot=False, rightBlindspot=False,
  )


def mod(turn_left=0.0, turn_right=0.0):
  ds = [0.0] * 8
  ds[int(D.turnLeft)] = turn_left
  ds[int(D.turnRight)] = turn_right
  return SimpleNamespace(meta=SimpleNamespace(desireState=ds, laneChangeState=LCS.off))


# ---------------- decision logic (unified in BlinkerTurnDesire) ----------------

@pytest.mark.parametrize("side", [1, 2])
def test_wipes_when_latched_turn_blinker_turns_off(side):
  s = Sim()
  wipes = []
  orig = s.dh.update

  def hooked(*a, **k):
    orig(*a, **k)
    wipes.append(s.turn.consume_wipe())
  s.dh.update = hooked

  s.latch(side)
  s.step(3.0, lamp=side)
  assert s.turn.active
  assert not any(wipes)
  s.step(2.0, lamp=0, flash=False)
  assert not s.turn.active
  assert s.turn.state == TurnState.IDLE
  assert sum(wipes) == 1
  assert s.turn.wipe_reason == "blinker_off"


def test_flash_gaps_while_latched_do_not_wipe():
  s = Sim()
  s.latch(1)
  wipes = []
  for i in range(200):
    on = (i % 10) < 6
    s.dh.update(cs(left=on, v=7.0), True, 0.0, model=mod(), engaged=True)
    wipes.append(s.turn.consume_wipe())
  assert s.turn.active
  assert not any(wipes)


@pytest.mark.parametrize("lever", [1, 2])
def test_wipes_once_when_turn_completion_finishes_turn_with_blinker_still_latched(lever):
  s = Sim()
  reasons = []
  orig = s.dh.update

  def hooked(*a, **k):
    orig(*a, **k)
    if s.turn.consume_wipe():
      reasons.append((s.turn.wipe_reason, s.turn.active))
  s.dh.update = hooked

  turn90(s, lever)
  assert s.turn.completed and s.turn.active and s.turn.state == TurnState.FINISHED
  assert reasons == [("turn_complete", True)]
  s.step(5.0, lamp=lever)
  assert reasons == [("turn_complete", True)]
  assert s.dh.desire == D.none


def test_offramp_completion_wipes():
  s = Sim()
  hits = []
  orig = s.dh.update

  def hooked(*a, **k):
    orig(*a, **k)
    if s.turn.consume_wipe():
      hits.append(s.turn.wipe_reason)
  s.dh.update = hooked

  offramp(s)
  assert s.turn.completed
  assert hits == ["turn_complete"]


def test_repulse_unchanged_while_searching_for_turn():
  s = Sim()
  s.latch(1)
  s.step(6.0, lamp=1, v=0.5)
  pulses = sum(1 for a, b in zip(s.desires, s.desires[1:], strict=False) if a == D.none and b == D.turnLeft)
  assert pulses >= 3
  assert not s.turn.completed


@pytest.mark.parametrize("idx", ["left", "right"])
def test_residual_turn_with_blinker_off_wipes_once(idx):
  turn = BlinkerTurnDesire()
  m_on = mod(turn_left=0.8) if idx == "left" else mod(turn_right=0.8)
  wipes = []
  for _ in range(20):
    turn.update(cs(), engaged=True, lane_change_state=LCS.off, dt=DT_MDL, model=mod())
    wipes.append(turn.consume_wipe())
  assert not any(wipes)
  wipes = []
  for _ in range(60):
    turn.update(cs(), engaged=True, lane_change_state=LCS.off, dt=DT_MDL, model=m_on)
    wipes.append(turn.consume_wipe())
  assert sum(wipes) == 1
  assert turn.wipe_reason == "residual_turn"
  # settles, then a new leftover later is wiped again
  for _ in range(5):
    turn.update(cs(), engaged=True, lane_change_state=LCS.off, dt=DT_MDL, model=mod())
    assert not turn.consume_wipe()
  turn.update(cs(), engaged=True, lane_change_state=LCS.off, dt=DT_MDL, model=m_on)
  assert turn.consume_wipe() and turn.wipe_reason == "residual_turn"


def test_residual_below_threshold_or_blinker_on_does_not_wipe():
  turn = BlinkerTurnDesire()
  m_low = mod(turn_left=TURN_RESIDUAL_THRESHOLD - 0.01)
  for _ in range(30):
    turn.update(cs(), engaged=True, lane_change_state=LCS.off, dt=DT_MDL, model=m_low)
    assert not turn.consume_wipe()
  for _ in range(30):
    turn.update(cs(left=True), engaged=True, lane_change_state=LCS.off, dt=DT_MDL, model=mod(turn_left=0.9))
    assert not turn.consume_wipe()


def test_residual_needs_blinker_off_past_debounce():
  turn = BlinkerTurnDesire()
  for _ in range(5):
    turn.update(cs(left=True), engaged=True, lane_change_state=LCS.off, dt=DT_MDL, model=mod(turn_left=0.9))
    assert not turn.consume_wipe()
  for _ in range(10):  # 0.5 s < 1.2 s debounce
    turn.update(cs(), engaged=True, lane_change_state=LCS.off, dt=DT_MDL, model=mod(turn_left=0.9))
    assert not turn.consume_wipe()
  wipes = []
  for _ in range(25):
    turn.update(cs(), engaged=True, lane_change_state=LCS.off, dt=DT_MDL, model=mod(turn_left=0.9))
    wipes.append(turn.consume_wipe())
  assert sum(wipes) == 1


@pytest.mark.parametrize("lc", [LCS.preLaneChange, LCS.laneChangeStarting, LCS.laneChangeFinishing])
def test_never_wipes_during_active_lane_change(lc):
  turn = BlinkerTurnDesire()
  for _ in range(40):
    turn.update(cs(), engaged=True, lane_change_state=lc, dt=DT_MDL, model=mod(turn_left=0.9))
    assert not turn.consume_wipe()


def test_latch_ended_by_disengage_with_blinker_still_on_does_not_wipe():
  turn = BlinkerTurnDesire()
  for _ in range(12):
    turn.update(cs(left=True, lever=1), engaged=True, lane_change_state=LCS.off, dt=DT_MDL, model=mod())
    assert not turn.consume_wipe()
  assert turn.active
  turn.update(cs(left=True), engaged=False, lane_change_state=LCS.off, dt=DT_MDL, model=mod())
  assert not turn.active and not turn.consume_wipe()


def test_normal_straight_driving_never_wipes():
  turn = BlinkerTurnDesire()
  for _ in range(200):
    turn.update(cs(), engaged=True, lane_change_state=LCS.off, dt=DT_MDL, model=mod())
    assert not turn.consume_wipe()


def test_short_tip_lane_change_does_not_wipe_mid_change():
  dh = DesireHelper()
  for _ in range(4):
    dh.update(cs(left=True, lever=1, v=25.0), True, 0.0, model=mod(), engaged=True)
    assert not dh._blinker_turn.consume_wipe()
  for _ in range(20):
    dh.update(cs(left=True, lever=0, v=25.0), True, 0.0, model=mod(), engaged=True)
    assert not dh._blinker_turn.consume_wipe()


class FakeBuf:
  def __init__(self, arr):
    self.mv = memoryview(arr.view(np.uint8).reshape(-1))

  def _host_mv(self):
    return self.mv


class FakeTensor:
  def __init__(self, arr):
    self.arr = arr
    self.buf = FakeBuf(arr)

  def _buffer(self):
    return self.buf


def fake_model_state(with_desire=True):
  q = {
    'state_img_q': FakeTensor(np.ones((4, 3), dtype=np.float32)),
    'state_feat_q': FakeTensor(np.ones((4, 5), dtype=np.float32)),
  }
  if with_desire:
    q['state_desire_q'] = FakeTensor(np.ones((132, 1, 8), dtype=np.float32))
  prev = np.zeros(ModelConstants.DESIRE_LEN, dtype=np.float32)
  prev[int(D.turnLeft)] = 1.0
  prev[int(D.laneChangeRight)] = 1.0
  return SimpleNamespace(input_queues=q, prev_desire=prev)


def test_wipe_zeroes_state_desire_q_in_place_only():
  ms = fake_model_state()
  dq = ms.input_queues['state_desire_q']
  assert wipe_state_desire_q(ms)
  assert ms.input_queues['state_desire_q'] is dq          # same Tensor object
  assert not dq.arr.any()
  assert ms.input_queues['state_img_q'].arr.all()
  assert ms.input_queues['state_feat_q'].arr.all()
  assert ms.prev_desire[int(D.turnLeft)] == 0.0
  assert ms.prev_desire[int(D.laneChangeRight)] == 1.0    # lane-change edge tracking untouched


def test_wipe_noop_without_state_desire_q():
  ms = fake_model_state(with_desire=False)
  assert not wipe_state_desire_q(ms)
  assert ms.input_queues['state_img_q'].arr.all()
  assert not wipe_state_desire_q(SimpleNamespace())


def test_wipe_real_tinygrad_tensor_keeps_buffer_identity():
  tensor_mod = pytest.importorskip("tinygrad.tensor")
  shape = (132, 1, 8)
  t = tensor_mod.Tensor(np.ones(shape, dtype=np.float32), device='CPU').realize()
  img = tensor_mod.Tensor(np.ones((4, 3), dtype=np.float32), device='CPU').realize()
  before = t._buffer()
  before_ptr = before._base if hasattr(before, "_base") else None
  ms = SimpleNamespace(input_queues={'state_desire_q': t, 'state_img_q': img},
                       prev_desire=np.zeros(ModelConstants.DESIRE_LEN, dtype=np.float32))
  assert wipe_state_desire_q(ms)
  assert ms.input_queues['state_desire_q'] is t
  after = t._buffer()
  assert after.nbytes == before.nbytes
  if before_ptr is not None:
    assert after._base is before_ptr
  assert not t.numpy().any()
  assert img.numpy().all()
