"""Wipe the driving model's turn-command memory (state_desire_q) when a turn is over.

openpilot 1.0's driving model keeps its desire history in its own recurrent
state, state_desire_q (132 frames = 6.6 s at 20 Hz), separate from the camera
memory (state_img_q) and the vision / lane-feature memory (state_feat_q).
modeld only feeds the model the rising edge of the desire input, and
Desire.none is masked to 0, so there is no "cancel turn" input: after a
latched-blinker turn ends, a turnLeft / turnRight command can stay latched in
state_desire_q for several seconds and the model keeps looking for that turn.

This module decides, once per modeld frame (after DesireHelper.update), when
that memory must be erased, and erases it in place before the next forward
pass. The memory is wiped when, with no lane change active:

  * a latched-blinker turn ends because the blinker turned off (both lamps
    dark past BlinkerTurnDesire's lamp-off debounce; flash gaps keep the
    latch active, and a latch ended by disengage, hazards, the opposite
    blinker or a lane change does not count), or
  * TurnCompletion marks the latched turn finished (entering / straightening
    into the new lane), even while the blinker is still latched, or
  * the blinker is off (both lamps dark past the same debounce, no latched
    turn active) and modelV2.meta.desireState still reports turnLeft or
    turnRight above TURN_RESIDUAL_THRESHOLD.

Nothing here touches steering: openpilot lateral control is never paused.
state_img_q and state_feat_q are never touched, and nothing is wiped while a
lane change is active (LaneChangeState != off).

Runs inside modeld only. BlinkerTurnDesire itself is unchanged, so the
selfdrived "Cancel Turn Signal" reminder (its own instance) is unaffected.
"""
from __future__ import annotations

import numpy as np

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.blinker_lateral_pause import LAMP_OFF_DEBOUNCE_S

STATE_DESIRE_Q = "state_desire_q"
# desireState turnLeft / turnRight above this while the blinker is off = leftover turn command.
TURN_RESIDUAL_THRESHOLD = 0.10


def _turn_probs(desire_state) -> tuple[float, float]:
  try:
    left = float(desire_state[int(log.Desire.turnLeft)])
    right = float(desire_state[int(log.Desire.turnRight)])
  except Exception:
    return 0.0, 0.0
  return left, right


class TurnDesireClear:
  """Decides when modeld must wipe state_desire_q. Call update() after DesireHelper.update()."""

  def __init__(self):
    self.reset()

  def reset(self) -> None:
    self._dark_s = 0.0
    self._prev_active = False
    self._prev_completed = False
    self._residual_wiped = False
    self.reason = ""          # why the last wipe was requested (logging / tests)
    self.wipe_count = 0

  def update(self, blinker_turn, carstate, *, lane_change_state, desire_state, dt: float) -> bool:
    """Returns True when state_desire_q should be wiped before the next model run."""
    dt = max(float(dt), 0.0)
    left = bool(getattr(carstate, "leftBlinker", False))
    right = bool(getattr(carstate, "rightBlinker", False))
    if left or right:
      self._dark_s = 0.0
    else:
      self._dark_s += dt
    lamps_off = (not left) and (not right) and self._dark_s >= LAMP_OFF_DEBOUNCE_S - 1e-9

    lc_on = lane_change_state != log.LaneChangeState.off
    active = bool(blinker_turn.active)
    completed = bool(blinker_turn.completed)

    wipe = False
    reason = ""
    if not lc_on:
      # 1) latched turn ended because the blinker turned off
      if self._prev_active and not active and lamps_off:
        wipe, reason = True, "blinker_off"
      # 2) turn finished (entering the new lane) while the blinker is still latched
      if completed and not self._prev_completed:
        wipe, reason = True, "turn_complete"
      # 3) blinker off and the model still reports a turn
      #    Once wiped, don't wipe again every frame while it settles; re-arm
      #    when the blinker comes on, a latched turn is active, or the
      #    model's turn probability is back under the threshold.
      if lamps_off and not active:
        p_left, p_right = _turn_probs(desire_state)
        leftover = max(p_left, p_right) > TURN_RESIDUAL_THRESHOLD
        if leftover and not self._residual_wiped:
          wipe, reason = True, "residual_turn"
          self._residual_wiped = True
        elif not leftover:
          self._residual_wiped = False
      else:
        self._residual_wiped = False

    self._prev_active = active
    self._prev_completed = completed
    if wipe:
      self.reason = reason
      self.wipe_count += 1
    return wipe


def _zero_tensor_inplace(tensor) -> bool:
  """Zero an existing tinygrad Tensor's device buffer without replacing the Tensor.

  The compiled model reads whatever buffer the Tensor passed in owns at call
  time, so the write must land in that same buffer. QCOM (comma 3X), CPU and
  Metal buffers are CPU-mapped, so write zeros straight into the mapping.
  Fall back to Tensor.assign (an in-place store into the same buffer).
  """
  try:
    buf = tensor._buffer()
    mv = buf._host_mv() if hasattr(buf, "_host_mv") else None
    if mv is not None:
      mv = mv.cast("B")
      if not mv.readonly:
        mv[:] = bytes(mv.nbytes)
        return True
  except Exception:
    pass
  try:
    tensor.assign(0).realize()
    return True
  except Exception:
    return False


def wipe_state_desire_q(model_state) -> bool:
  """Erase state_desire_q and prev_desire on a modeld ModelState, in place.

  Call before the model's forward pass so that pass sees an all-zero desire
  history. Safe no-op (returns False) when the model has no state_desire_q.
  """
  queues = getattr(model_state, "input_queues", None)
  if not isinstance(queues, dict) or STATE_DESIRE_Q not in queues:
    return False
  ok = _zero_tensor_inplace(queues[STATE_DESIRE_Q])
  prev = getattr(model_state, "prev_desire", None)
  if ok and isinstance(prev, np.ndarray):
    # Keep the rising-edge tracker consistent with "no desire seen".
    prev[int(log.Desire.turnLeft)] = 0.0
    prev[int(log.Desire.turnRight)] = 0.0
  return ok
