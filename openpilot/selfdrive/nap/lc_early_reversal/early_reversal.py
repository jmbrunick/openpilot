"""End a lane change the model has refused right after it started. See package docstring."""
from __future__ import annotations

from collections import deque

from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.selfdrive.controls.lib.lane_change_nudge import SOFT_YIELD_TRIGGER_NM
from openpilot.selfdrive.controls.lib.lane_change_target import LEFT, LINE_MATCH_GATE_M

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection

PARAM_ENABLED = "NAPLaneChangeEarlyReversal"  # BOOL, default On
DT = 0.05  # DesireHelper / modeld frame

# Planned curvature turned away from the change by more than this (1/m) vs the road's own curvature.
# Logged reversals: 6:14 PM 13.9e-4, 8:16 AM 3.7e-4; every other change stays >= +1.4e-4 toward.
REVERSAL_K = 1.5e-4
REVERSAL_SUSTAIN_S = 0.3
MIN_LC_S = 0.5
MAX_PROGRESS_M = 0.5
BASE_WINDOW_S = 1.0
NOTICE_S = 2.0
RETRY_DELAY_S = 1.5
RETRY_WINDOW_S = 1.0          # retry may start 1.5 - 2.5 s after the abort, else dropped
RETRY_MIN_SPEED = 20 * CV.MPH_TO_MS
OPPOSE_NM = SOFT_YIELD_TRIGGER_NM
# modelV2.meta.laneChangeSignalsRemaining while off: "lane change cancelled" (no capnp change).
# 255 is "lane lines unclear" (preLaneChange only); off normally publishes 7.
CANCEL_NOTICE_SIGNAL = 254


def read_enabled() -> bool:
  try:
    from openpilot.common.params import Params
    return bool(Params().get_bool(PARAM_ENABLED))
  except Exception:
    # Key not built into this params lib (tests / old build): default On.
    return True


def _curvature(model) -> float | None:
  try:
    return float(model.action.desiredCurvature)
  except Exception:
    return None


def _dist(direction: int, line_y: float) -> float:
  return -line_y if direction == LEFT else line_y


class EarlyReversal:
  def __init__(self, enabled: bool | None = None):
    self._forced = enabled
    self.enabled = True if enabled is None else bool(enabled)
    self._k_hist: deque[float] = deque(maxlen=int(round(BASE_WINDOW_S / DT)))
    self._target = None
    self._base_k = 0.0
    self._start_dist = 0.0
    self._soft_y = 0.0
    self._age = 0.0
    self._run = 0.0
    self._is_retry = False
    self.notice_s = 0.0
    self._retry_dir = 0
    self._retry_s = -1.0
    self.aborts = 0
    self.retries = 0

  @property
  def moved_m(self) -> float:
    if self._target is None:
      return 0.0
    return self._start_dist - _dist(self._target.direction, self._soft_y)

  def _new_lock(self, target) -> None:
    self._target = target
    if not self._is_retry:
      self.enabled = read_enabled() if self._forced is None else self._forced
    if not self._is_retry:
      # Road curvature just before the change (a retry keeps the original change's).
      self._base_k = sum(self._k_hist) / len(self._k_hist) if self._k_hist else 0.0
    self._start_dist = target.dist_to_line_m
    self._soft_y = target.line_y
    self._age = 0.0
    self._run = 0.0

  def _follow_line(self, target, offsets) -> None:
    if target.low_conf_s == 0.0:
      self._soft_y = target.line_y
    elif offsets is not None:
      near = min(offsets[0], key=lambda y: abs(y - self._soft_y))
      if abs(near - self._soft_y) <= LINE_MATCH_GATE_M:
        self._soft_y = near

  def step(self, dh, carstate, lateral_active: bool, engaged: bool, model, offsets, torque_nm: float) -> None:
    """Once per DesireHelper frame, after its state machine and before desire is set."""
    k = _curvature(model)
    target = dh.target
    starting = target is not None and dh.lane_change_state == LaneChangeState.laneChangeStarting

    if target is None:
      self._target = None
      if self._retry_s < 0.0:
        self._is_retry = False
    elif target is not self._target:
      self._new_lock(target)

    if starting and self.enabled:
      self._age += DT
      self._follow_line(target, offsets)
      toward = None if k is None else (-k if target.direction == LEFT else k)
      base = -self._base_k if target.direction == LEFT else self._base_k
      away = (toward is not None and lateral_active and self._age >= MIN_LC_S - 1e-9
              and self.moved_m < MAX_PROGRESS_M and toward - base < -REVERSAL_K)
      self._run = self._run + DT if away else 0.0
      if self._run >= REVERSAL_SUSTAIN_S - 1e-9:
        self._abort(dh, target.direction)
    elif dh.lane_change_state != LaneChangeState.off:
      # Some other change flow took over (new tip, queued change): no pending retry.
      self._retry_s = -1.0

    if dh.lane_change_state == LaneChangeState.off:
      self._maybe_retry(dh, carstate, lateral_active, engaged, offsets, torque_nm)

    if k is not None and dh.lane_change_state in (LaneChangeState.off, LaneChangeState.preLaneChange):
      self._k_hist.append(k)

    if self.notice_s > 0.0:
      self.notice_s = max(self.notice_s - DT, 0.0)
      if dh.lane_change_state == LaneChangeState.off:
        dh.signals_remaining = CANCEL_NOTICE_SIGNAL

  def _abort(self, dh, direction: int) -> None:
    self.aborts += 1
    dh._reset()
    self._target = None
    self._run = 0.0
    self.notice_s = NOTICE_S
    if self._is_retry:
      self._retry_s = -1.0
      self._is_retry = False
    else:
      self._retry_dir = direction
      self._retry_s = 0.0
    try:
      from openpilot.common.swaglog import cloudlog
      cloudlog.event("nap_lc_early_reversal", retry=bool(self._retry_s >= 0.0))
    except Exception:
      pass

  def _maybe_retry(self, dh, carstate, lateral_active, engaged, offsets, torque_nm) -> None:
    if self._retry_s < 0.0:
      return
    self._retry_s += DT
    if self._retry_s < RETRY_DELAY_S - 1e-9:
      return
    if self._retry_s > RETRY_DELAY_S + RETRY_WINDOW_S + 1e-9:
      self._retry_s = -1.0
      return
    left = self._retry_dir == LEFT
    lamp = bool(carstate.leftBlinker) if left else bool(carstate.rightBlinker)
    other = bool(carstate.rightBlinker) if left else bool(carstate.leftBlinker)
    against = -torque_nm if left else torque_nm
    blindspot = bool(getattr(carstate, "leftBlindspot" if left else "rightBlindspot", False))
    if not (lamp and not other and engaged and lateral_active and int(carstate.turnSignalStalkState) == 0
            and float(carstate.vEgo) >= RETRY_MIN_SPEED and against < OPPOSE_NM and not blindspot):
      return
    self._retry_s = -1.0
    dh.lane_change_direction = LaneChangeDirection.left if left else LaneChangeDirection.right
    dh.queued_changes = 1
    dh.arm_timer = 0.0
    dh.lane_change_ll_prob = 1.0
    dh.lane_change_state = LaneChangeState.preLaneChange
    self._is_retry = True
    dh._try_lock(offsets)
    if dh.target is None:
      # Crossing line not confidently seen: no retry.
      dh._reset()
      self._is_retry = False
      return
    self.retries += 1
    self.notice_s = 0.0
