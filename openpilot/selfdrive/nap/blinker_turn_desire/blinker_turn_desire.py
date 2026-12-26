"""Unified latched-blinker turn state machine for openpilot 1.0 (Pre-AP).

Replaces the separate turn-entry gate, turn-completion tracker, and model
desire-memory clearer with one self-contained state machine:

  IDLE -> APPROACHING -> TURNING -> FINISHED -> IDLE

- Short blinker *tips* (StalkTipTurn <= 0.40 s) keep arming ALC untouched.
- A *latched* blinker (held > 0.40 s; 1.0 s same-direction during ALC) enters
  APPROACHING and holds Desire.none until the car reaches the turn:
    * stopped / near-stopped (<= 2.5 mph), OR
    * genuine driver steering nudge into the turn direction, OR
    * confirmed mapped stop line <= 10 m ahead at <= 10 mph, OR
    * highway right off-ramp gore (left line confident, right line open), OR
    * already mid-turn (>= 25 deg into turn) when NOT braking toward a stop
      (prevents model auto-steer while braking from self-unlocking the gate).
- Once ready, state enters TURNING and holds/re-pulses Desire.turnLeft/Right.
- When the turn finishes (straight settle, or PR #474 sharp-turn unwind when
  the model is no longer predicting a sharp U-turn curvature), state enters
  FINISHED, stops turn desire pulses, and flags state_desire_q for a single
  in-place wipe before modeld's next forward pass.
- State transitions and memory wipes are logged via cloudlog.event.
"""
from __future__ import annotations

import math

import numpy as np

from openpilot.cereal import log
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.blinker_lateral_pause import LAMP_OFF_DEBOUNCE_S
from openpilot.selfdrive.controls.lib.lane_change_nudge import SOFT_YIELD_TRIGGER_NM
from openpilot.selfdrive.controls.lib.preap_driver_brake import driver_brake_applied
from openpilot.selfdrive.controls.lib.stalk_tip_turn import StalkTipTurn

TURN_REPULSE_S = 1.0
STATE_DESIRE_Q = "state_desire_q"
TURN_RESIDUAL_THRESHOLD = 0.10

# Turn-entry readiness thresholds.
NEAR_STOP_SPEED_MS = 2.5 * 0.44704             # <= 2.5 mph: stopped / nearly stopped
LEFT_TURN_MAX_SPEED_MS = 30.0 * 0.44704        # > 30 mph: never pulse 90-deg turnLeft
MID_TURN_STEER_DEG = 25.0                      # >= 25 deg into turn (rolling, not braking)
DRIVER_TURN_NUDGE_NM = SOFT_YIELD_TRIGGER_NM   # 0.55 Nm same-direction driver nudge
CONFIRMED_STOP_ENTRY_DIST_M = 10.0             # <= 10 m to confirmed mapped stop line
CONFIRMED_STOP_MAX_SPEED_MS = 10.0 * 0.44704   # <= 10 mph at confirmed stop line
HIGHWAY_OFFRAMP_MIN_SPEED_MS = 35.0 * 0.44704  # >= 35 mph: highway right off-ramp gore
SIDE_LL_CONFIDENT_PROB = 0.40
STOP_MAP_STALE_S = 1.5

# Turn completion kinematics (2014 Pre-AP Model S).
STEER_RATIO = 15.0
WHEELBASE_M = 2.960
START_STEER_DEG = 20.0
START_HEADING_DEG = 6.0
MIN_HEADING_DEG = 12.0
STRAIGHT_STEER_DEG = 10.0
STRAIGHT_YAW_DPS = 2.5
SETTLE_S = 0.7
SETTLE_NO_MODEL_S = 1.2
MODEL_RISE = 0.30
MODEL_FALL = 0.15
MIN_SPEED_MS = 0.5
SHARP_PEAK_DEG = 50.0
SHARP_HEADING_DEG = 40.0
UNWIND_FRAC = 0.65
UNWIND_HOLD_S = 0.30
UNWIND_LOOKBACK_S = 0.30
# Predicted curvature >= 0.025 rad/m (~63 deg wheel on Model S) still in the
# blinker direction indicates an ongoing U-turn rather than a 90-deg exit.
UTURN_HOLD_CURV_RAD_M = 0.025


class TurnState:
  IDLE = "idle"
  APPROACHING = "approaching"
  TURNING = "turning"
  FINISHED = "finished"


def _f(value, default: float = 0.0) -> float:
  try:
    v = float(value)
    return v if math.isfinite(v) else default
  except (TypeError, ValueError):
    return default


def _lamp_dir(left, right) -> int:
  if bool(left) and not bool(right):
    return 1
  if bool(right) and not bool(left):
    return 2
  return 0


def _lane_line_prob(model, direction: int) -> float | None:
  if model is None or direction not in (1, 2):
    return None
  probs = getattr(model, "laneLineProbs", None)
  if probs is None or len(probs) < 3:
    return None
  try:
    p = float(probs[1 if direction == 1 else 2])
    return p if math.isfinite(p) else None
  except (TypeError, ValueError, IndexError):
    return None


def model_turn_prob(model, direction: int) -> float | None:
  """desireState probability of turnLeft (1) / turnRight (2), or None."""
  if model is None or direction not in (1, 2):
    return None
  try:
    ds = model.meta.desireState
    idx = int(log.Desire.turnLeft if direction == 1 else log.Desire.turnRight)
    return float(ds[idx]) if len(ds) > idx else None
  except Exception:
    return None


def _turn_probs(model) -> tuple[float, float]:
  try:
    ds = model.meta.desireState
    return float(ds[int(log.Desire.turnLeft)]), float(ds[int(log.Desire.turnRight)])
  except Exception:
    return 0.0, 0.0


def _model_sharp_turn_predicted(model, direction: int) -> bool:
  """True when modelV2.action.desiredCurvature still commands a sharp turn in direction."""
  if model is None or direction not in (1, 2):
    return False
  try:
    curv = float(model.action.desiredCurvature)
  except Exception:
    return False
  if not math.isfinite(curv):
    return False
  # openpilot desiredCurvature: negative = left, positive = right.
  signed_curv = -curv if direction == 1 else curv
  return signed_curv >= UTURN_HOLD_CURV_RAD_M


def yaw_rate_estimate_dps(steering_angle_deg: float, v_ego: float) -> float:
  """Kinematic yaw rate in deg/s, positive = left."""
  road_wheel = math.radians(_f(steering_angle_deg)) / STEER_RATIO
  return math.degrees(max(_f(v_ego), 0.0) * math.tan(road_wheel) / WHEELBASE_M)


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
  driver_brake: bool = False,
  model=None,
  stop_dist_m: float | None = None,
) -> bool:
  """True once the car has actually reached the turn / intersection."""
  if direction not in (1, 2):
    return False
  sign = 1.0 if direction == 1 else -1.0
  steer = _f(steering_angle_deg)
  v = _f(v_ego)

  # Rolling mid-turn unlock (>= 25 deg into turn), but NEVER from the car's
  # own auto-steer while the driver is braking toward a stop (Dec 26 1:38 PM).
  if not bool(driver_brake) and steer * sign >= MID_TURN_STEER_DEG:
    return True

  if direction == 1 and v > LEFT_TURN_MAX_SPEED_MS:
    return False

  # 1. Stopped or nearly stopped at the turn point / stop line.
  if bool(standstill) or v <= NEAR_STOP_SPEED_MS:
    return True

  # 2. Driver actively steering / nudging the wheel into the turn direction.
  torque = _f(steering_torque)
  if bool(steering_pressed) and torque * sign >= DRIVER_TURN_NUDGE_NM:
    return True

  # 3. Confirmed mapped stop line right ahead at turn-entry speed.
  if stop_dist_m is not None:
    d = _f(stop_dist_m, -1.0)
    if 0.0 <= d <= CONFIRMED_STOP_ENTRY_DIST_M and v <= CONFIRMED_STOP_MAX_SPEED_MS:
      return True

  # 4. Highway right-hand off-ramp gore: right line opened while left stays painted.
  if direction == 2 and v >= HIGHWAY_OFFRAMP_MIN_SPEED_MS:
    right_ll = _lane_line_prob(model, 2)
    left_ll = _lane_line_prob(model, 1)
    if (right_ll is not None and left_ll is not None
        and left_ll >= SIDE_LL_CONFIDENT_PROB and right_ll < SIDE_LL_CONFIDENT_PROB):
      return True

  return False


def turn_entry_blocked(direction: int, **kwargs) -> bool:
  """True while still approaching before the turn / exit opens."""
  return direction in (1, 2) and not turn_entry_ready(direction, **kwargs)


class BlinkerTurnDesire:
  """Unified latched-blinker turn state machine (entry, completion, desire wipe)."""

  def __init__(self):
    self._tip_turn = StalkTipTurn()
    self.reset()

  def reset(self) -> None:
    self.direction = 0
    self.state = TurnState.IDLE
    self._dark_s = 0.0
    self._lamps_dark_s = 0.0
    self._on_s = 0.0
    self._gap = False
    self._alc_dir = 0
    self._wipe_pending = False
    self._residual_wiped = False
    self.wipe_reason = ""
    self.wipe_count = 0
    self._tip_turn.reset()
    self._reset_kinematics()

  def _reset_kinematics(self) -> None:
    self.heading_deg = 0.0
    self.peak_steer_deg = 0.0
    self.started = False
    self.model_rose = False
    self.model_fell = False
    self.straight_s = 0.0
    self.unwind_s = 0.0
    self.exit_unwound = False
    self._hist: list[tuple[float, float]] = []
    self._t = 0.0

  @property
  def active(self) -> bool:
    return self.direction in (1, 2)

  @property
  def completed(self) -> bool:
    return self.state == TurnState.FINISHED

  def consume_wipe(self) -> bool:
    """Return True once when modeld should wipe state_desire_q before its next pass."""
    hit = self._wipe_pending
    self._wipe_pending = False
    return hit

  def _request_wipe(self, reason: str) -> None:
    self._wipe_pending = True
    self.wipe_reason = reason
    self.wipe_count += 1

  def _step_completion(self, *, steer_deg: float, v_ego: float, model, dt: float) -> bool:
    """Advance turn kinematics; returns True when the turn is finished."""
    sign = 1.0 if self.direction == 1 else -1.0
    steer = sign * _f(steer_deg)
    v = _f(v_ego)
    yaw_left = yaw_rate_estimate_dps(steer_deg, v)
    if v >= MIN_SPEED_MS:
      self.heading_deg += sign * yaw_left * dt
    self.peak_steer_deg = max(self.peak_steer_deg, steer)

    self._t += dt
    self._hist.append((self._t, steer))
    while self._hist and self._hist[0][0] < self._t - UNWIND_LOOKBACK_S - 0.2:
      self._hist.pop(0)

    mp = model_turn_prob(model, self.direction)
    if mp is not None:
      if mp >= MODEL_RISE:
        self.model_rose = True
      elif self.model_rose and mp <= MODEL_FALL:
        self.model_fell = True

    if not self.started and (self.peak_steer_deg >= START_STEER_DEG or self.heading_deg >= START_HEADING_DEG):
      self.started = True

    straight = abs(_f(steer_deg)) < STRAIGHT_STEER_DEG and abs(yaw_left) < STRAIGHT_YAW_DPS
    if straight and v >= MIN_SPEED_MS:
      self.straight_s += dt
    elif not straight:
      self.straight_s = 0.0

    if not self.started or self.heading_deg < MIN_HEADING_DEG:
      return False

    need_s = SETTLE_S if (self.model_rose and self.model_fell) else SETTLE_NO_MODEL_S
    if self.straight_s >= need_s - 1e-9:
      return True

    # PR #474 sharp-turn unwind exit (railroad-crossing deadlock fix), guarded
    # so an ongoing U-turn with high predicted curvature does not end halfway.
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
      and not _model_sharp_turn_predicted(model, self.direction)
    )
    self.unwind_s = (self.unwind_s + dt) if unwinding else 0.0
    if self.unwind_s >= UNWIND_HOLD_S - 1e-9:
      self.exit_unwound = True
      return True
    return False

  def _clear_turn(self) -> None:
    self.direction = 0
    self.state = TurnState.IDLE
    self._dark_s = 0.0
    self._on_s = 0.0
    self._gap = False
    self._reset_kinematics()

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
    """Advance unified turn state machine; return Desire (turnLeft / turnRight / none)."""
    dt = max(_f(dt), 0.0)
    prev_state = self.state
    prev_active = self.active
    prev_completed = self.completed

    left = bool(getattr(carstate, "leftBlinker", False))
    right = bool(getattr(carstate, "rightBlinker", False))
    hazards = left and right
    stalk = getattr(carstate, "turnSignalStalkState", 0)
    self._tip_turn.update(stalk, dt)

    if left or right:
      self._lamps_dark_s = 0.0
    else:
      self._lamps_dark_s += dt
    lamps_off = (not left) and (not right) and self._lamps_dark_s >= LAMP_OFF_DEBOUNCE_S - 1e-9

    lc_on = lane_change_state != log.LaneChangeState.off
    lamp = _lamp_dir(left, right)

    if not engaged or hazards:
      self._clear_turn()
      self._alc_dir = 0
      self._residual_wiped = False
      return log.Desire.none

    if lc_on and lamp in (1, 2) and self._alc_dir == 0:
      self._alc_dir = lamp
    if not lc_on and not self.active:
      self._alc_dir = 0
    stalk_turn = self._tip_turn.is_driver_turn(
      alc_latched=lc_on or self._alc_dir in (1, 2), alc_direction=self._alc_dir)

    if stalk_turn and not lc_on:
      d = self._tip_turn.direction
      if self.direction != d:
        self._clear_turn()
        self.direction = d
        self.state = TurnState.APPROACHING
      self._dark_s = 0.0
    elif lc_on:
      self._clear_turn()
    elif self.active:
      if lamp == self.direction or self._tip_turn.direction == self.direction:
        self._dark_s = 0.0
      elif lamp == 0 and self._tip_turn.direction == 0:
        self._dark_s += dt
        if self._dark_s >= LAMP_OFF_DEBOUNCE_S - 1e-9:
          self._clear_turn()
      else:
        self._clear_turn()

    desire = log.Desire.none
    if self.active and not lc_on:
      v_ego = _f(getattr(carstate, "vEgo", 0.0))
      steer_deg = _f(getattr(carstate, "steeringAngleDeg", 0.0))

      if self.state != TurnState.FINISHED and self._step_completion(
        steer_deg=steer_deg, v_ego=v_ego, model=model, dt=dt,
      ):
        self.state = TurnState.FINISHED
        self._on_s = 0.0
        self._gap = False

      if self.state == TurnState.APPROACHING:
        brk = driver_brake_applied(carstate) or bool(getattr(carstate, "brakePressed", False))
        if turn_entry_ready(
          self.direction,
          v_ego=v_ego,
          steering_angle_deg=steer_deg,
          steering_pressed=bool(getattr(carstate, "steeringPressed", False)),
          steering_torque=_f(getattr(carstate, "steeringTorque", 0.0)),
          standstill=bool(getattr(carstate, "standstill", False)),
          driver_brake=brk,
          model=model,
          stop_dist_m=stop_dist_m,
        ):
          self.state = TurnState.TURNING
        else:
          self._on_s = 0.0
          self._gap = False

      if self.state == TurnState.TURNING:
        if self.direction == 1 and v_ego > LEFT_TURN_MAX_SPEED_MS and steer_deg < MID_TURN_STEER_DEG:
          self._on_s = 0.0
          self._gap = False
        elif self._gap:
          self._gap = False
          self._on_s = 0.0
        else:
          self._on_s += dt
          if self._on_s >= TURN_REPULSE_S - 1e-9:
            self._gap = True
          desire = log.Desire.turnLeft if self.direction == 1 else log.Desire.turnRight

    # Unified model desire-memory wipe triggers (replaces TurnDesireClear).
    wiped = False
    if not lc_on:
      if prev_active and not self.active and lamps_off:
        self._request_wipe("blinker_off")
        wiped = True
      if self.completed and not prev_completed:
        self._request_wipe("turn_complete")
        wiped = True
      if lamps_off and not self.active:
        p_left, p_right = _turn_probs(model)
        leftover = max(p_left, p_right) > TURN_RESIDUAL_THRESHOLD
        if leftover and not self._residual_wiped:
          self._request_wipe("residual_turn")
          self._residual_wiped = True
          wiped = True
        elif not leftover:
          self._residual_wiped = False
      else:
        self._residual_wiped = False

    if self.state != prev_state or wiped:
      try:
        cloudlog.event(
          "ev_turn_state",
          state=self.state,
          prev=prev_state,
          direction=self.direction,
          desire=int(desire),
          wipe=self.wipe_reason if wiped else "",
          heading=round(self.heading_deg, 1),
          peak_steer=round(self.peak_steer_deg, 1),
        )
      except Exception:
        pass

    return desire


def _zero_tensor_inplace(tensor) -> bool:
  """Zero an existing tinygrad Tensor's device buffer without replacing it."""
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
  """Erase state_desire_q and prev_desire on a modeld ModelState, in place."""
  queues = getattr(model_state, "input_queues", None)
  if not isinstance(queues, dict) or STATE_DESIRE_Q not in queues:
    return False
  ok = _zero_tensor_inplace(queues[STATE_DESIRE_Q])
  prev = getattr(model_state, "prev_desire", None)
  if ok and isinstance(prev, np.ndarray):
    prev[int(log.Desire.turnLeft)] = 0.0
    prev[int(log.Desire.turnRight)] = 0.0
  return ok
