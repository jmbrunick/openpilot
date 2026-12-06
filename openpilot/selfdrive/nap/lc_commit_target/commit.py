"""NAP lane-change commit-to-target (steering only, removable).

Problem (Dec 5 2026, 6:30:40 PM CT, route 0000004e, ev-alpha 02661ac0e, ~60 mph): Justin tipped left and
nudged. The target lock started the change, but while the car straddled the dashed line the camera's
lane-line probabilities fell under 0.4 (0.56 -> 0.36 -> 0.18) and stayed there for 1.0 s, so
lane_change_target's LOW_CONFIDENCE_CANCEL_S cancelled the change at 6:30:43.5, still ~1.2 m short of
the line. With the desire gone the model steered back toward the old lane (wheel +1.8 -> -3.1 deg) and
Justin had to push it over (steerOverride at 6:30:45.1, lateral yielded 6:30:45.3 to 6:30:47.6). The
same fade-cancel shows at 6:12:46, 6:14:22 and 6:32:45 CT.

Fix: once a lane change is *committed*, a lane-line fade no longer cancels it. The tracked line is
carried forward (dead reckoning) and the change keeps its desire and finishes into the target lane.

Committed = target locked and the car is really moving into the target lane, judged only on frames
where the tracked line is confidently seen:
  * lateral active COMMIT_ACTIVE_S since the lock AND (moved COMMIT_MIN_MOVE_LANES toward the target
    OR the line is coming toward the car at COMMIT_MIN_RATE_MS), or
  * moved COMMIT_PROGRESS_LANES toward the target.
Before that, the old 1.0 s low-confidence cancel still applies, so a change whose lines vanish the
moment it starts (or that never moves) still cancels cleanly. At 6:30:40 the line was seen ~1.9 s
after the start and the car had moved ~0.25 m (0.07 lane) at ~0.4 m/s, so it would have been
committed.

Dead reckoning while the tracked line is not confidently seen:
  * line rate: the tracked line's lateral speed (m/s, +right) is smoothed (RATE_TAU_S) while the line is
    seen. During the fade it starts from that value and is corrected by the car's own heading change
    since the fade began: heading rate = v * (steer angle - angle at fade start) / (steer ratio *
    wheelbase * (1 + K_US v^2)). Using the change in steer angle cancels the angle offset and road
    curvature that was already in place. carState.yawRate is 0 on the Pre-AP Model S, so steering
    angle is the yaw source.
  * soft lines: a model line with prob >= SOFT_LINE_MIN_PROB within SOFT_LINE_GATE_M of the estimate
    is blended in (SOFT_LINE_WEIGHT). Low-probability lines are still roughly in the right place when
    the car straddles a dashed line; this keeps the estimate from drifting.
  * reacquire: when lines are confident again, the nearest confident line within the normal gate is
    used; if none is in the gate but both ego lines are confident, the ego line closest to the
    estimate is taken.
  * bound: DEAD_RECKON_MAX_S of continuous fade. Then, if the estimate says the car is across the
    line, the change completes normally (the model centers it in the new lane). If not, it ends as an
    abort: desire goes to none and the model eases to the nearest lane center. latActive is never
    dropped by this module (DesireHelper does not own latActive).

Real driver cancels are unchanged: emergency yank (alc_nudge_yank lines, 4.0 Nm same / 1.5 Nm opposite),
opposite pull, opposite stalk, same-direction stalk held as a turn, wheel turn, under 20 mph,
blindspot before the start, brake / disengage, and the 12 s lock timeout.

Param NAPLaneChangeCommit (BOOL, default On). Off restores the old 1.0 s fade cancel exactly.
"""
from __future__ import annotations

import math

PARAM_ENABLED = "NAPLaneChangeCommit"  # BOOL, default On
PARAM_PERIOD_S = 1.0

COMMIT_ACTIVE_S = 0.5          # lateral active (line seen) this long after the lock, and...
COMMIT_MIN_MOVE_LANES = 0.05   # ...already moved this much of a lane toward the target,
COMMIT_MIN_RATE_MS = 0.20      # ...or the line is moving toward us at least this fast.
COMMIT_PROGRESS_LANES = 0.25   # Or simply moved this much of a lane toward the target.
DEAD_RECKON_MAX_S = 4.0        # longest continuous fade carried by dead reckoning
SOFT_LINE_MIN_PROB = 0.10
SOFT_LINE_GATE_M = 0.8
SOFT_LINE_WEIGHT = 0.5
RATE_TAU_S = 0.5
MAX_LINE_RATE_MS = 2.0         # a lane change is ~0.5-1.2 m/s lateral
STEER_RATIO = 15.0             # Pre-AP Model S CarSpecs
WHEELBASE_M = 2.96
# Understeer: curvature = angle / (SR * L * (1 + K_US * v^2)). openpilot's
# VehicleModel slip factor is about -0.0025 s^2/m^2 for this car class; at
# 60 mph the car turns ~1/2.8 of the static-geometry curvature. Without it
# the 6:30:40 replay over-predicts the heading change ~3x.
K_US = 0.0025
MIN_SPEED_MS = 1.0

# LC end reasons (debug / cloudlog "nap_lc_end").
END_REASONS = (
  "reached", "dr_expired_crossed", "dr_expired_abort", "low_conf_precommit", "lock_timeout",
  "emergency_yank", "driver_turn", "below_speed", "opposite_pull", "opposite_stalk", "stalk_turn",
  "disengaged", "lat_off_unlocked", "legacy_timeout", "arm_expired", "legacy_done", "queue_done",
)


class EnabledParam:
  """Reads PARAM_ENABLED at most once per PARAM_PERIOD_S; default On if Params is unavailable."""

  def __init__(self, params=None, period_s: float = PARAM_PERIOD_S):
    self._params = params
    self._period_s = period_s
    self._enabled = True
    self._last_read = None

  def get(self, now: float | None = None) -> bool:
    if now is None:
      import time
      now = time.monotonic()
    if self._last_read is None or (now - self._last_read) >= self._period_s:
      self._last_read = now
      try:
        params = self._params
        if params is None:
          from openpilot.common.params import Params
          params = self._params = Params()
        self._enabled = bool(params.get_bool(PARAM_ENABLED))
      except Exception:
        pass  # keep the last value (default On)
    return self._enabled


class CommitTracker:
  """Per-lock commitment + dead-reckoning state, owned by LaneChangeTarget."""

  def __init__(self, start_progress: float, enabled: bool = True, direction: int = 1):
    self.enabled = bool(enabled)
    self.toward_sign = 1.0 if int(direction) == 1 else -1.0   # LEFT: line y rising is toward
    self.start_progress = float(start_progress)
    self.committed = False
    self.active_s = 0.0
    self.line_rate = 0.0
    self.dr_s = 0.0
    self.dr_total_s = 0.0
    self.dr_frames = 0
    self.reacquired = 0
    self.mode = "seen"   # seen | dead_reckon | soft
    self._prev_line_y: float | None = None
    self._ref_angle: float | None = None
    self._dpsi = 0.0
    self._rate0 = 0.0

  def note(self, progress: float, lat_active: bool, dt: float) -> None:
    if not self.enabled or self.committed:
      return
    if lat_active:
      self.active_s += dt
    gain = progress - self.start_progress
    moving = gain >= COMMIT_MIN_MOVE_LANES or self.toward_sign * self.line_rate >= COMMIT_MIN_RATE_MS
    if (self.active_s + 1e-9 >= COMMIT_ACTIVE_S and moving) or gain >= COMMIT_PROGRESS_LANES:
      self.committed = True

  @property
  def carrying(self) -> bool:
    """True when a fade should be dead-reckoned instead of counted toward the cancel."""
    return self.enabled and self.committed

  @property
  def expired(self) -> bool:
    return self.carrying and self.dr_s + 1e-9 >= DEAD_RECKON_MAX_S

  def on_seen(self, line_y: float, dt: float) -> None:
    if self.mode != "seen":
      # Back from a fade: count it, and do not read the estimate-to-line jump as line speed.
      self.reacquired += 1
    elif self._prev_line_y is not None and dt > 0.0:
      inst = (line_y - self._prev_line_y) / dt
      a = min(dt / RATE_TAU_S, 1.0)
      self.line_rate = _clip(self.line_rate + a * (inst - self.line_rate), MAX_LINE_RATE_MS)
    self._prev_line_y = line_y
    self.mode = "seen"
    self.dr_s = 0.0
    self._ref_angle = None
    self._dpsi = 0.0

  def dead_reckon(self, line_y: float, offsets, v_ego: float, steer_angle_deg: float, dt: float) -> float:
    """Next estimate of the tracked line's y (m, +right) with no confident line in the gate."""
    if self._ref_angle is None:
      self._ref_angle = float(steer_angle_deg)
      self._rate0 = self.line_rate
      self._dpsi = 0.0
    v = max(float(v_ego), 0.0)
    if v > MIN_SPEED_MS:
      # Left heading change (+angle is left) moves fixed lines right (+y) at v * dpsi.
      dk = math.radians(float(steer_angle_deg) - self._ref_angle) / (STEER_RATIO * WHEELBASE_M * (1.0 + K_US * v * v))
      self._dpsi += v * dk * dt
    rate = _clip(self._rate0 + v * self._dpsi, MAX_LINE_RATE_MS)
    est = line_y + rate * dt
    self.mode = "dead_reckon"
    soft = _soft_match(est, offsets)
    if soft is not None:
      est = est + SOFT_LINE_WEIGHT * (soft - est)
      self.mode = "soft"
    self.line_rate = rate
    self._prev_line_y = est
    self.dr_s += dt
    self.dr_total_s += dt
    self.dr_frames += 1
    return est

  def debug(self) -> dict:
    return {"committed": self.committed, "mode": self.mode, "dr_s": round(self.dr_s, 2),
            "dr_total_s": round(self.dr_total_s, 2), "line_rate": round(self.line_rate, 3),
            "reacquired": self.reacquired}


def _clip(x: float, lim: float) -> float:
  return max(-lim, min(lim, x))


def _soft_match(est: float, offsets):
  if offsets is None:
    return None
  ys, probs = offsets
  best = None
  for y, p in zip(ys, probs, strict=True):
    if p < SOFT_LINE_MIN_PROB:
      continue
    err = abs(y - est)
    if err <= SOFT_LINE_GATE_M and (best is None or err < best[0]):
      best = (err, y)
  return None if best is None else best[1]


def reanchor(est: float, offsets, min_prob: float):
  """Both ego lines confident but none near the estimate: the ego line closest to it, else None."""
  if offsets is None:
    return None
  ys, probs = offsets
  if probs[1] < min_prob or probs[2] < min_prob or not (ys[1] < 0.0 < ys[2]):
    return None
  return ys[1] if abs(ys[1] - est) <= abs(ys[2] - est) else ys[2]


def log_lc_end(reason: str, **fields) -> None:
  """One cloudlog event per lane-change end. Never raises (unit tests have no swaglog setup)."""
  try:
    from openpilot.common.swaglog import cloudlog
    cloudlog.event("nap_lc_end", reason=reason, **fields)
  except Exception:
    pass
