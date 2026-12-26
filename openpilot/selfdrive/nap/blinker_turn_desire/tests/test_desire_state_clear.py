"""Wiping the driving model's turn-command memory (state_desire_q) when a turn is over."""
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.nap.blinker_turn_desire.blinker_turn_desire import BlinkerTurnDesire
from openpilot.selfdrive.nap.blinker_turn_desire.desire_state_clear import (
  TURN_RESIDUAL_THRESHOLD, TurnDesireClear, wipe_state_desire_q,
)
from openpilot.selfdrive.nap.blinker_turn_desire.tests.test_blinker_turn_autocancel import (
  DT_MDL, Sim, offramp, turn90,
)

D = log.Desire
LCS = log.LaneChangeState


def cs(left=False, right=False):
  return SimpleNamespace(leftBlinker=left, rightBlinker=right)


def ds(turn_left=0.0, turn_right=0.0):
  out = [0.0] * 8
  out[int(D.turnLeft)] = turn_left
  out[int(D.turnRight)] = turn_right
  return out


class FakeTurn:
  def __init__(self, active=False, completed=False):
    self.active = active
    self.completed = completed


def run_frames(clear, n, turn, *, left=False, right=False, lc=LCS.off, desire_state=None):
  """Feed n frames; return list of wipe decisions."""
  desire_state = ds() if desire_state is None else desire_state
  return [clear.update(turn, cs(left, right), lane_change_state=lc, desire_state=desire_state, dt=DT_MDL)
          for _ in range(n)]


# ---------------- decision logic ----------------

@pytest.mark.parametrize("side", [1, 2])
def test_wipes_when_latched_turn_blinker_turns_off(side):
  s = Sim()
  clear = TurnDesireClear()
  wipes = []

  orig = s.dh.update

  def hooked(*a, **k):
    orig(*a, **k)
    c = a[0]
    wipes.append(clear.update(s.turn, c, lane_change_state=s.dh.lane_change_state,
                              desire_state=ds(), dt=DT_MDL))
  s.dh.update = hooked

  s.latch(side)
  s.step(3.0, lamp=side)
  assert s.turn.active
  assert not any(wipes)
  s.step(2.0, lamp=0, flash=False)
  assert not s.turn.active
  assert sum(wipes) == 1
  assert clear.reason == "blinker_off"


def test_flash_gaps_while_latched_do_not_wipe():
  clear = TurnDesireClear()
  turn = FakeTurn(active=True)
  wipes = []
  for i in range(200):
    on = (i % 10) < 6          # 0.3 s on / 0.2 s off at 20 Hz
    wipes += run_frames(clear, 1, turn, left=on)
  assert not any(wipes)


@pytest.mark.parametrize("lever", [1, 2])
def test_wipes_once_when_turn_completion_finishes_turn_with_blinker_still_latched(lever):
  s = Sim()
  clear = TurnDesireClear()
  reasons = []
  orig = s.dh.update

  def hooked(*a, **k):
    orig(*a, **k)
    if clear.update(s.turn, a[0], lane_change_state=s.dh.lane_change_state, desire_state=ds(), dt=DT_MDL):
      reasons.append((clear.reason, s.turn.active))
  s.dh.update = hooked

  turn90(s, lever)
  assert s.turn.completed and s.turn.active
  assert reasons == [("turn_complete", True)]
  s.step(5.0, lamp=lever)                  # still latched, straight after the turn
  assert reasons == [("turn_complete", True)]
  # re-pulses already stopped by TurnCompletion (unchanged behavior)
  assert s.dh.desire == D.none


def test_offramp_completion_wipes():
  s = Sim()
  clear = TurnDesireClear()
  hits = []
  orig = s.dh.update

  def hooked(*a, **k):
    orig(*a, **k)
    if clear.update(s.turn, a[0], lane_change_state=s.dh.lane_change_state, desire_state=ds(), dt=DT_MDL):
      hits.append(clear.reason)
  s.dh.update = hooked
  offramp(s)
  assert s.turn.completed
  assert hits == ["turn_complete"]


def test_repulse_unchanged_while_searching_for_turn():
  s = Sim()
  s.latch(1)
  s.step(6.0, lamp=1, v=0.5)
  pulses = sum(1 for a, b in zip(s.desires, s.desires[1:], strict=False) if a == D.none and b == D.turnLeft)
  assert pulses >= 3          # held + re-pulsed about once a second while waiting at the turn
  assert not s.turn.completed


@pytest.mark.parametrize("idx", ["left", "right"])
def test_residual_turn_with_blinker_off_wipes_once(idx):
  clear = TurnDesireClear()
  turn = FakeTurn(active=False)
  state = ds(turn_left=0.8) if idx == "left" else ds(turn_right=0.8)
  wipes = run_frames(clear, 20, turn)                       # blinker off, model straight: nothing
  assert not any(wipes)
  wipes = run_frames(clear, 60, turn, desire_state=state)   # leftover turn stays reported
  assert sum(wipes) == 1
  assert clear.reason == "residual_turn"
  # settles, then a new leftover later is wiped again
  assert not any(run_frames(clear, 10, turn))
  assert sum(run_frames(clear, 10, turn, desire_state=state)) == 1


def test_residual_below_threshold_or_blinker_on_does_not_wipe():
  clear = TurnDesireClear()
  turn = FakeTurn(active=False)
  noise = ds(turn_left=TURN_RESIDUAL_THRESHOLD - 0.02, turn_right=0.05)
  assert not any(run_frames(clear, 100, turn, desire_state=noise))
  assert not any(run_frames(clear, 100, turn, left=True, desire_state=ds(turn_left=0.9)))
  assert not any(run_frames(clear, 100, FakeTurn(active=True), desire_state=ds(turn_left=0.9)))


def test_residual_needs_blinker_off_past_debounce():
  clear = TurnDesireClear()
  turn = FakeTurn(active=False)
  run_frames(clear, 5, turn, left=True)
  # short dark gap (under the 1.0 s lamp-off debounce) is not "blinker off"
  assert not any(run_frames(clear, 10, turn, desire_state=ds(turn_left=0.9)))


@pytest.mark.parametrize("lc", [LCS.preLaneChange, LCS.laneChangeStarting, LCS.laneChangeFinishing])
def test_never_wipes_during_active_lane_change(lc):
  clear = TurnDesireClear()
  # leftover turn reported, blinker off, lane change running
  assert not any(run_frames(clear, 60, FakeTurn(), lc=lc, desire_state=ds(turn_left=0.9, turn_right=0.9)))
  # latched turn ending while a lane change is active
  run_frames(clear, 5, FakeTurn(active=True), left=True, lc=lc)
  assert not any(run_frames(clear, 40, FakeTurn(active=False), lc=lc))
  # completion while a lane change is active
  assert not any(run_frames(clear, 5, FakeTurn(active=True, completed=True), left=True, lc=lc))


def test_latch_ended_by_disengage_with_blinker_still_on_does_not_wipe():
  clear = TurnDesireClear()
  run_frames(clear, 5, FakeTurn(active=True), left=True)
  assert not any(run_frames(clear, 40, FakeTurn(active=False), left=True))


def test_normal_straight_driving_never_wipes():
  clear = TurnDesireClear()
  assert not any(run_frames(clear, 400, FakeTurn(), desire_state=ds(0.01, 0.02)))
  assert clear.wipe_count == 0


def test_short_tip_lane_change_does_not_wipe_mid_change():
  dh = DesireHelper()
  clear = TurnDesireClear()
  wipes = []
  # not a detailed ALC sim: lane change state reported active throughout
  for _ in range(40):
    wipes.append(clear.update(dh._blinker_turn, cs(left=True), lane_change_state=LCS.laneChangeStarting,
                              desire_state=ds(), dt=DT_MDL))
  assert not any(wipes)
  assert isinstance(dh._blinker_turn, BlinkerTurnDesire)


# ---------------- in-place buffer wipe ----------------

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
