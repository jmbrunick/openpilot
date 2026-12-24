"""Turn / off-ramp completion for a latched-blinker turn (Pre-AP).

BlinkerTurnDesire (PR #457) classifies a latched blinker as a driver turn and
asks the driving model for Desire.turnLeft / turnRight. This tracker follows
that same latched turn and decides when the maneuver is finished, for both

  * highway off-ramps (a gentle peel-off, ~15-25 deg of heading change), and
  * 90 deg turns at intersections.

Signals (all already on carState / modelV2 in modeld and selfdrived):
  * heading change since the turn latched, from a kinematic yaw-rate estimate
    (vEgo * steering angle / steer ratio / wheelbase; carState.yawRate is not
    filled on Pre-AP). Positive in the blinker direction.
  * how far the wheel turned in the blinker direction (peak steering angle).
  * the wheel and the estimated yaw rate settling back near straight.
  * modelV2.meta.desireState[turnLeft / turnRight]: the model's own turn
    probability rising during the maneuver and falling back afterwards.

The turn counts as *started* only once the wheel has turned clearly in the
blinker direction or the heading has changed clearly, so a blinker latched
early on a straight road never completes. It counts as *complete* once it
started, the heading changed by at least MIN_HEADING_DEG in the blinker
direction, and the car has been straight (wheel and yaw rate near zero) for
SETTLE_S, with the model no longer asking for the turn (or the settle held
longer when the model never showed the turn / still shows it). Short tips
(ALC lane changes) never latch a turn, so they are never tracked.

Sharp-turn exit without a straight wheel: over a railroad crossing the lane
lines can vanish while the blinker is still latched, so the model keeps
following turnLeft / turnRight and holds the wheel turned. Waiting for a
straight wheel then deadlocks (Dec 24, 11:10 AM). A sharp turn (wheel peak
>= SHARP_PEAK_DEG) that has already swung the heading by SHARP_HEADING_DEG
and whose wheel has unwound to UNWIND_FRAC of its peak and kept unwinding
for UNWIND_HOLD_S counts as finished too. Mid-turn the wheel stays near its
peak, and roundabouts / gentle curves keep the wheel turned, so they are not
cut short.

Runs at whatever rate the caller uses (modeld 20 Hz, selfdrived 100 Hz);
everything is timed in seconds.
"""
from __future__ import annotations

import math

from openpilot.cereal import log

# 2014 Pre-AP Model S (opendbc tesla preap interface).
STEER_RATIO = 15.0
WHEELBASE_M = 2.960

# "Started": wheel clearly turned, or heading clearly changed, in the blinker direction.
START_STEER_DEG = 20.0
START_HEADING_DEG = 6.0
# Heading change in the blinker direction needed before completion (off-ramps ~15-25 deg, turns ~90 deg).
MIN_HEADING_DEG = 12.0
# Straight: wheel and estimated yaw rate near zero.
STRAIGHT_STEER_DEG = 10.0
STRAIGHT_YAW_DPS = 2.5
SETTLE_S = 0.7
# Longer straight hold when the model never showed the turn, or still shows it.
SETTLE_NO_MODEL_S = 1.2
# Model desireState probability for the blinker-direction turn.
MODEL_RISE = 0.30
MODEL_FALL = 0.15
# Below this speed the kinematic estimate is meaningless; hold the timers.
MIN_SPEED_MS = 0.5
# Sharp-turn exit while the wheel is still held off straight.
SHARP_PEAK_DEG = 50.0       # wheel peak in the blinker direction: a real sharp turn, not a ramp / curve
SHARP_HEADING_DEG = 40.0   # heading already swung this far in the blinker direction
UNWIND_FRAC = 0.65         # wheel back to this fraction of its peak...
UNWIND_HOLD_S = 0.30       # ...and still unwinding (lower than UNWIND_LOOKBACK_S ago), held this long
UNWIND_LOOKBACK_S = 0.30


def _f(value, default=0.0) -> float:
  try:
    return float(value)
  except (TypeError, ValueError):
    return default


def model_turn_prob(model, direction: int) -> float | None:
  """desireState probability of turnLeft (direction 1) / turnRight (2), or None."""
  if model is None or direction not in (1, 2):
    return None
  try:
    ds = model.meta.desireState
    idx = int(log.Desire.turnLeft if direction == 1 else log.Desire.turnRight)
    if len(ds) <= idx:
      return None
    return float(ds[idx])
  except Exception:
    return None


def yaw_rate_estimate_dps(steering_angle_deg: float, v_ego: float) -> float:
  """Kinematic yaw rate in deg/s, positive = left."""
  road_wheel = math.radians(_f(steering_angle_deg)) / STEER_RATIO
  return math.degrees(max(_f(v_ego), 0.0) * math.tan(road_wheel) / WHEELBASE_M)


class TurnCompletion:
  """Tracks one latched-blinker turn and latches `complete` when it finishes."""

  def __init__(self):
    self.reset()

  def reset(self) -> None:
    self.direction = 0
    self.heading_deg = 0.0      # signed, + in the blinker direction
    self.peak_steer_deg = 0.0   # max wheel angle in the blinker direction
    self.started = False
    self.model_rose = False
    self.model_fell = False
    self.straight_s = 0.0
    self.complete = False
    self.unwind_s = 0.0
    self.exit_unwound = False   # completed by the sharp-turn unwind exit
    self._hist: list[tuple[float, float]] = []   # (time, signed wheel angle)
    self._t = 0.0

  def update(self, *, direction: int, steering_angle_deg: float, v_ego: float,
             model_prob: float | None, dt: float) -> bool:
    """direction: BlinkerTurnDesire.direction (1 left, 2 right, 0 none).

    Returns True once the turn is complete (stays True until the latched
    turn ends, i.e. direction goes to 0 or flips).
    """
    dt = max(_f(dt), 0.0)
    if direction not in (1, 2):
      if self.direction != 0:
        self.reset()
      return False
    if direction != self.direction:
      self.reset()
      self.direction = direction
    if self.complete:
      return True

    sign = 1.0 if direction == 1 else -1.0
    steer = sign * _f(steering_angle_deg)
    v = _f(v_ego)
    yaw_left = yaw_rate_estimate_dps(steering_angle_deg, v)
    if v >= MIN_SPEED_MS:
      self.heading_deg += sign * yaw_left * dt
    self.peak_steer_deg = max(self.peak_steer_deg, steer)

    self._t += dt
    self._hist.append((self._t, steer))
    while self._hist and self._hist[0][0] < self._t - UNWIND_LOOKBACK_S - 0.2:
      self._hist.pop(0)

    if model_prob is not None:
      if model_prob >= MODEL_RISE:
        self.model_rose = True
      elif self.model_rose and model_prob <= MODEL_FALL:
        self.model_fell = True

    if not self.started and (self.peak_steer_deg >= START_STEER_DEG or self.heading_deg >= START_HEADING_DEG):
      self.started = True

    straight = abs(_f(steering_angle_deg)) < STRAIGHT_STEER_DEG and abs(yaw_left) < STRAIGHT_YAW_DPS
    if straight and v >= MIN_SPEED_MS:
      self.straight_s += dt
    elif not straight:
      self.straight_s = 0.0

    if not self.started or self.heading_deg < MIN_HEADING_DEG:
      return False

    if self.model_rose and self.model_fell:
      need_s = SETTLE_S
    else:
      need_s = SETTLE_NO_MODEL_S
    if self.straight_s >= need_s - 1e-9:
      self.complete = True
      return True

    # Sharp-turn exit: heading swung well into the turn, wheel unwound from a
    # large peak and still unwinding, even though it is not straight yet.
    past = None
    for ht, hs in self._hist:
      if ht <= self._t - UNWIND_LOOKBACK_S + 1e-9:
        past = hs
      else:
        break
    unwinding = (
      self.peak_steer_deg >= SHARP_PEAK_DEG
      and self.heading_deg >= SHARP_HEADING_DEG
      and steer <= UNWIND_FRAC * self.peak_steer_deg
      and past is not None and steer < past - 1.0
      and v >= MIN_SPEED_MS
    )
    if unwinding:
      self.unwind_s += dt
    else:
      self.unwind_s = 0.0
    if self.unwind_s >= UNWIND_HOLD_S - 1e-9:
      self.complete = True
      self.exit_unwound = True
    return self.complete
