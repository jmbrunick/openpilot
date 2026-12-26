"""Latched-blinker turn desire for the openpilot 1.0 driving model (Pre-AP).

Short blinker *tips* (StalkTipTurn: LEFT/RIGHT then IDLE within 0.40 s) keep
arming automatic lane changes exactly as before. A blinker *latched* for a
turn (held past 0.40 s; 1.0 s same-direction while ALC is armed) instead asks
the driving model to look for a turn in that direction by sending
Desire.turnLeft / Desire.turnRight once the car has reached the turn.

Tesla lamps stay on after the stalk springs back and flash on/off, so once a
latched turn is classified the turn follows the lamps: it stays latched
through flash gaps and ends when both lamps have been dark for
LAMP_OFF_DEBOUNCE_S, hazards come on, or openpilot disengages.

Turn-entry readiness gate: while the car is still approaching in its lane,
desire stays Desire.none so the car stays centered instead of pulling across
the center line early. Neither a faint/missing lane line nor slowing to
<= 12 mph unlocks a turn on its own. The gate opens (and latches for this
blinker turn so launch/acceleration never re-blocks it) when:
  * the car is stopped or nearly stopped at the turn point / stop line, OR
  * the driver is steering or nudging the wheel into the turn direction, OR
  * a confirmed mapped stop line is right ahead at turn-entry speed, OR
  * on a highway right-hand off-ramp, the right lane line opens while the
    left lane line remains confident.
Because readiness does not depend on the absence of a center line, turning
left or right across a solid or dashed line (driveways, side roads,
T-intersections) works cleanly as soon as the car reaches the turn.

modeld feeds the model only the rising edge of the desire input, so the turn
desire is held steady while ready (one clean rising edge at the start) and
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

import math

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.blinker_lateral_pause import LAMP_OFF_DEBOUNCE_S
from openpilot.selfdrive.controls.lib.lane_change_nudge import SOFT_YIELD_TRIGGER_NM
from openpilot.selfdrive.controls.lib.stalk_tip_turn import StalkTipTurn
from openpilot.selfdrive.nap.blinker_turn_desire.turn_completion import TurnCompletion, model_turn_prob

TURN_REPULSE_S = 1.0

# Turn-entry readiness gate thresholds.
NEAR_STOP_SPEED_MS = 2.5 * 0.44704             # <= 2.5 mph: stopped / nearly stopped at turn point
LEFT_TURN_MAX_SPEED_MS = 30.0 * 0.44704        # > 30 mph: never pulse 90-deg turnLeft
MID_TURN_STEER_DEG = 25.0                      # >= 25 deg into turn: already turning
DRIVER_TURN_NUDGE_NM = SOFT_YIELD_TRIGGER_NM   # 0.55 Nm same-direction driver nudge opens turn
CONFIRMED_STOP_ENTRY_DIST_M = 10.0             # <= 10 m to a confirmed mapped stop line
CONFIRMED_STOP_MAX_SPEED_MS = 10.0 * 0.44704   # <= 10 mph when unlocking via confirmed stop line
HIGHWAY_OFFRAMP_MIN_SPEED_MS = 35.0 * 0.44704  # >= 35 mph: highway right off-ramp gore check
SIDE_LL_CONFIDENT_PROB = 0.40                  # lane line confidence threshold for highway gore
STOP_MAP_STALE_S = 1.5


def _lane_line_prob(model, direction: int) -> float | None:
  if model is None or direction not in (1, 2):
    return None
  probs = getattr(model, "laneLineProbs", None)
  if probs is None or len(probs) < 3:
    return None
  idx = 1 if direction == 1 else 2
  try:
    p = float(probs[idx])
  except (TypeError, ValueError, IndexError):
    return None
  return p if math.isfinite(p) else None


def stop_map_dist_m(sm) -> float | None:
  """Fresh mapped stop-line distance (m) from SubMaster['stopMapNAP'], or None."""
  try:
    if not sm.seen.get("stopMapNAP", False):
      return None
    m = sm["stopMapNAP"]
    if not bool(m.active):
      return None
    dist = float(m.distM)
    if not math.isfinite(dist) or dist < 0.0:
      return None
    t_map = float(sm.logMonoTime.get("stopMapNAP", 0))
    t_ref = float(sm.logMonoTime.get("carState", 0) or sm.logMonoTime.get("modelV2", 0))
    if t_ref > 0.0 and t_map > 0.0 and abs(t_ref - t_map) * 1e-9 > STOP_MAP_STALE_S:
      return None
    return dist
  except Exception:
    return None


def turn_entry_ready(
  direction: int,
  *,
  v_ego: float,
  steering_angle_deg: float,
  steering_pressed: bool = False,
  steering_torque: float = 0.0,
  standstill: bool = False,
  model=None,
  stop_dist_m: float | None = None,
) -> bool:
  """True once the car has actually reached the turn / intersection."""
  if direction not in (1, 2):
    return False
  sign = 1.0 if direction == 1 else -1.0

  try:
    steer = float(steering_angle_deg or 0.0)
  except (TypeError, ValueError):
    steer = 0.0
  if not math.isfinite(steer):
    steer = 0.0

  # Already turned >= 25 deg into the turn direction.
  if steer * sign >= MID_TURN_STEER_DEG:
    return True

  try:
    v = float(v_ego or 0.0)
  except (TypeError, ValueError):
    v = 0.0
  if not math.isfinite(v):
    v = 0.0

  # Never pulse a 90-deg left turn at highway speed.
  if direction == 1 and v > LEFT_TURN_MAX_SPEED_MS:
    return False

  # 1. Stopped or nearly stopped at the turn point / stop line.
  if bool(standstill) or v <= NEAR_STOP_SPEED_MS:
    return True

  # 2. Driver is actively steering / nudging the wheel into the turn direction.
  try:
    torque = float(steering_torque or 0.0)
  except (TypeError, ValueError):
    torque = 0.0
  if bool(steering_pressed) and math.isfinite(torque) and torque * sign >= DRIVER_TURN_NUDGE_NM:
    return True

  # 3. Confirmed mapped stop line right ahead at turn-entry speed.
  if stop_dist_m is not None:
    try:
      d = float(stop_dist_m)
    except (TypeError, ValueError):
      d = -1.0
    if math.isfinite(d) and 0.0 <= d <= CONFIRMED_STOP_ENTRY_DIST_M and v <= CONFIRMED_STOP_MAX_SPEED_MS:
      return True

  # 4. Highway right-hand off-ramp: right lane line opened at the gore while
  #    the opposite (left) lane line is still clearly painted.
  if direction == 2 and v >= HIGHWAY_OFFRAMP_MIN_SPEED_MS:
    right_ll = _lane_line_prob(model, 2)
    left_ll = _lane_line_prob(model, 1)
    if (right_ll is not None and left_ll is not None
        and left_ll >= SIDE_LL_CONFIDENT_PROB and right_ll < SIDE_LL_CONFIDENT_PROB):
      return True

  return False


def turn_entry_blocked(
  direction: int,
  *,
  v_ego: float,
  steering_angle_deg: float,
  model=None,
  steering_pressed: bool = False,
  steering_torque: float = 0.0,
  standstill: bool = False,
  stop_dist_m: float | None = None,
) -> bool:
  """True while the car is still approaching before the turn / exit opens."""
  if direction not in (1, 2):
    return False
  return not turn_entry_ready(
    direction,
    v_ego=v_ego,
    steering_angle_deg=steering_angle_deg,
    steering_pressed=steering_pressed,
    steering_torque=steering_torque,
    standstill=standstill,
    model=model,
    stop_dist_m=stop_dist_m,
  )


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
    self._entry_ready = False
    self._tip_turn.reset()
    self.completion.reset()

  @property
  def completed(self) -> bool:
    """Turn / off-ramp finished while this blinker latch is still on."""
    return self.active and self.completion.complete

  @property
  def active(self) -> bool:
    return self.direction in (1, 2)

  def update(
    self,
    carstate,
    *,
    engaged: bool,
    lane_change_state,
    dt: float,
    model=None,
    stop_dist_m: float | None = None,
  ) -> int:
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
      self._entry_ready = False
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
        self._entry_ready = False
      self._dark_s = 0.0
    elif lc_on:
      # A lane change is armed / running and the stalk is not a turn: ALC owns the lamps.
      self.direction = 0
      self._dark_s = 0.0
      self._entry_ready = False
    elif self.active:
      if lamp == self.direction or self._tip_turn.direction == self.direction:
        self._dark_s = 0.0
      elif lamp == 0 and self._tip_turn.direction == 0:
        self._dark_s += dt
        if self._dark_s >= LAMP_OFF_DEBOUNCE_S - 1e-9:
          self.direction = 0
          self._dark_s = 0.0
          self._entry_ready = False
      else:
        # Opposite lamp / opposite stalk: not this turn any more.
        self.direction = 0
        self._dark_s = 0.0
        self._entry_ready = False

    if not self.active or lc_on:
      self._on_s = 0.0
      self._gap = False
      self._entry_ready = False
      self.completion.reset()
      return log.Desire.none

    v_ego = getattr(carstate, "vEgo", 0.0)
    steer_deg = getattr(carstate, "steeringAngleDeg", 0.0)

    done = self.completion.update(
      direction=self.direction,
      steering_angle_deg=steer_deg,
      v_ego=v_ego,
      model_prob=model_turn_prob(model, self.direction),
      dt=dt)
    if done:
      # Turn / off-ramp finished: stop asking for the turn until the blinker is off.
      self._on_s = 0.0
      self._gap = False
      return log.Desire.none

    if not self._entry_ready:
      if turn_entry_ready(
        self.direction,
        v_ego=v_ego,
        steering_angle_deg=steer_deg,
        steering_pressed=bool(getattr(carstate, "steeringPressed", False)),
        steering_torque=getattr(carstate, "steeringTorque", 0.0),
        standstill=bool(getattr(carstate, "standstill", False)),
        model=model,
        stop_dist_m=stop_dist_m,
      ):
        self._entry_ready = True
      else:
        # Still approaching in lane: hold Desire.none with _on_s reset so the
        # turn fires with a clean rising edge as soon as the car reaches it.
        self._on_s = 0.0
        self._gap = False
        return log.Desire.none

    # Even once latched, never pulse a 90-deg left turn above LEFT_TURN_MAX_SPEED_MS
    # unless already mid-turn.
    if self.direction == 1:
      try:
        v_f = float(v_ego or 0.0)
        s_f = float(steer_deg or 0.0)
      except (TypeError, ValueError):
        v_f, s_f = 0.0, 0.0
      if math.isfinite(v_f) and v_f > LEFT_TURN_MAX_SPEED_MS and (not math.isfinite(s_f) or s_f < MID_TURN_STEER_DEG):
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
