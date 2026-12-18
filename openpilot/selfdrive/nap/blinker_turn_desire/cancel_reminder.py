"""Staged "Cancel Turn Signal" reminder after a finished turn / off-ramp.

Runs in selfdrived (100 Hz) on its own BlinkerTurnDesire instance, fed the
same carState / modelV2 inputs modeld uses, so it sees the same latched turn
and the same TurnCompletion result without any new cereal field.

Once the latched-blinker turn or off-ramp is complete and the car's blinker
is still on, `alert` is True right away (stage 1): selfdrived shows
"Cancel Turn Signal" silently. If the blinker is still on REMINDER_GRACE_S
(3.5 s) later, `chime` becomes True (stage 2) and the same alert plays one
gentle ding. Both clear as soon as the blinker is really off (both lamps
dark for LAMP_OFF_S, longer than a flash gap), the latch ends, hazards come
on, or openpilot disengages.
"""
from __future__ import annotations

from openpilot.cereal import log
from openpilot.selfdrive.nap.blinker_turn_desire.blinker_turn_desire import BlinkerTurnDesire

REMINDER_GRACE_S = 3.5
# Longer than one Tesla indicator dark gap (~0.3 s), short enough to clear promptly.
LAMP_OFF_S = 0.6


class BlinkerCancelReminder:
  def __init__(self):
    self._turn = BlinkerTurnDesire()
    self.reset()

  def reset(self) -> None:
    self._turn.reset()
    self._since_done_s = 0.0
    self._dark_s = 0.0
    self._done = False
    self.alert = False
    self.chime = False

  def update(self, carstate, *, engaged: bool, lane_change_state, dt: float, model=None) -> bool:
    dt = max(float(dt), 0.0)
    if not engaged:
      self.reset()
      return False
    self._turn.update(carstate, engaged=engaged, lane_change_state=lane_change_state, dt=dt, model=model)

    left = bool(getattr(carstate, "leftBlinker", False))
    right = bool(getattr(carstate, "rightBlinker", False))
    if left or right:
      self._dark_s = 0.0
    else:
      self._dark_s += dt
    lamps_off = self._dark_s >= LAMP_OFF_S - 1e-9

    if not self._turn.active or (left and right):
      self._done = False
      self._since_done_s = 0.0
      self.alert = False
      self.chime = False
      return False

    if self._turn.completed and not self._done:
      self._done = True
      self._since_done_s = 0.0
    if not self._done:
      self.alert = False
      self.chime = False
      return False

    if lamps_off:
      # Blinker cancelled: drop the reminder (and this finished turn) right away.
      self._done = False
      self._since_done_s = 0.0
      self.alert = False
      self.chime = False
      return False

    # Stage 1: show "Cancel Turn Signal" silently as soon as the turn is done.
    # Stage 2: still latched REMINDER_GRACE_S later, add one gentle ding.
    self._since_done_s += dt
    self.alert = True
    self.chime = self._since_done_s >= REMINDER_GRACE_S - 1e-9
    return self.alert


# Stage flag shared with the events.py alert callback (same selfdrived process).
_chime_stage = False


def set_chime_stage(chime: bool) -> None:
  global _chime_stage
  _chime_stage = bool(chime)


def blinker_cancel_chime_stage() -> bool:
  """True while the reminder is in stage 2 (gentle ding)."""
  return _chime_stage


def lane_change_state_from_model(model):
  try:
    return model.meta.laneChangeState
  except Exception:
    return log.LaneChangeState.off
