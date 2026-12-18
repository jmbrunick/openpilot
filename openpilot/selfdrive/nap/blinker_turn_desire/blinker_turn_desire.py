"""Latched-blinker turn desire for the openpilot 1.0 driving model (Pre-AP).

Short blinker *tips* (StalkTipTurn: LEFT/RIGHT then IDLE within 0.40 s) keep
arming automatic lane changes exactly as before. A blinker *latched* for a
turn (held past 0.40 s; 1.0 s same-direction while ALC is armed) instead asks
the driving model to look for a turn in that direction by sending
Desire.turnLeft / Desire.turnRight.

Tesla lamps stay on after the stalk springs back and flash on/off, so once a
latched turn is classified the turn follows the lamps: it stays latched
through flash gaps and ends when both lamps have been dark for
LAMP_OFF_DEBOUNCE_S, hazards come on, or openpilot disengages.

modeld feeds the model only the rising edge of the desire input, so the turn
desire is held steady while latched (one clean rising edge at the start) and
re-pulsed with a one-frame Desire.none gap every TURN_REPULSE_S while the
blinker stays latched, the same way DesireHelper re-pulses a stalled lane
change.

Turn / off-ramp auto-cancel: TurnCompletion watches the latched turn and,
once the turn or off-ramp is finished, the turn desire stops (no more
pulses) for the rest of this blinker latch, so the model is not asked to
take a second turn while the stalk is still latched. The latch itself stays
active until the blinker turns off, as before.

Runs inside DesireHelper.update (modeld, 20 Hz). Reads its own StalkTipTurn
so DesireHelper's tip / ALC classification is untouched.
"""
from __future__ import annotations

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.blinker_lateral_pause import LAMP_OFF_DEBOUNCE_S
from openpilot.selfdrive.controls.lib.stalk_tip_turn import StalkTipTurn
from openpilot.selfdrive.nap.blinker_turn_desire.turn_completion import TurnCompletion, model_turn_prob

TURN_REPULSE_S = 1.0


def _lamp_dir(left, right) -> int:
  if bool(left) and not bool(right):
    return 1
  if bool(right) and not bool(left):
    return 2
  return 0


class BlinkerTurnDesire:
  def __init__(self):
    self._tip_turn = StalkTipTurn()
    self.completion = TurnCompletion()
    self.reset()

  def reset(self) -> None:
    self.direction = 0          # 1 left, 2 right, 0 no latched turn
    self._dark_s = 0.0
    self._on_s = 0.0
    self._gap = False
    self._alc_dir = 0
    self._tip_turn.reset()
    self.completion.reset()

  @property
  def completed(self) -> bool:
    """Turn / off-ramp finished while this blinker latch is still on."""
    return self.active and self.completion.complete

  @property
  def active(self) -> bool:
    return self.direction in (1, 2)

  def update(self, carstate, *, engaged: bool, lane_change_state, dt: float, model=None) -> int:
    """Returns the Desire to send (turnLeft / turnRight / none)."""
    left = bool(getattr(carstate, "leftBlinker", False))
    right = bool(getattr(carstate, "rightBlinker", False))
    hazards = left and right
    stalk = getattr(carstate, "turnSignalStalkState", 0)
    self._tip_turn.update(stalk, dt)

    lc_on = lane_change_state != log.LaneChangeState.off
    lamp = _lamp_dir(left, right)

    if not engaged or hazards:
      self.direction = 0
      self._dark_s = 0.0
      self._on_s = 0.0
      self._gap = False
      self._alc_dir = 0
      self.completion.reset()
      return log.Desire.none

    # Same tip-vs-turn rule BlinkerLateralHold uses: 0.40 s from idle, but a
    # same-direction stalk during ALC must be held 1.0 s to become a turn.
    if lc_on and lamp in (1, 2) and self._alc_dir == 0:
      self._alc_dir = lamp
    if not lc_on and not self.active:
      self._alc_dir = 0
    stalk_turn = self._tip_turn.is_driver_turn(
      alc_latched=lc_on or self._alc_dir in (1, 2), alc_direction=self._alc_dir)

    if stalk_turn and not lc_on:
      d = self._tip_turn.direction
      if self.direction != d:
        self.direction = d
        self._on_s = 0.0
        self._gap = False
      self._dark_s = 0.0
    elif lc_on:
      # A lane change is armed / running and the stalk is not a turn: ALC owns the lamps.
      self.direction = 0
      self._dark_s = 0.0
    elif self.active:
      if lamp == self.direction or self._tip_turn.direction == self.direction:
        self._dark_s = 0.0
      elif lamp == 0 and self._tip_turn.direction == 0:
        self._dark_s += dt
        if self._dark_s >= LAMP_OFF_DEBOUNCE_S - 1e-9:
          self.direction = 0
          self._dark_s = 0.0
      else:
        # Opposite lamp / opposite stalk: not this turn any more.
        self.direction = 0
        self._dark_s = 0.0

    if not self.active or lc_on:
      self._on_s = 0.0
      self._gap = False
      self.completion.reset()
      return log.Desire.none

    done = self.completion.update(
      direction=self.direction,
      steering_angle_deg=getattr(carstate, "steeringAngleDeg", 0.0),
      v_ego=getattr(carstate, "vEgo", 0.0),
      model_prob=model_turn_prob(model, self.direction),
      dt=dt)
    if done:
      # Turn / off-ramp finished: stop asking for the turn until the blinker is off.
      self._on_s = 0.0
      self._gap = False
      return log.Desire.none

    # Steady hold (rising edge at start) + one-frame gap every TURN_REPULSE_S.
    if self._gap:
      self._gap = False
      self._on_s = 0.0
      return log.Desire.none
    self._on_s += dt
    if self._on_s >= TURN_REPULSE_S - 1e-9:
      self._gap = True
    return log.Desire.turnLeft if self.direction == 1 else log.Desire.turnRight
