"""Hold a well-under-way lane change through a lane-line fade. See package docstring."""
from __future__ import annotations

from openpilot.selfdrive.controls.lib.lane_change_nudge import SOFT_YIELD_TRIGGER_NM
from openpilot.selfdrive.controls.lib.lane_change_target import LEFT, LINE_MATCH_GATE_M

PARAM_ENABLED = "NAPLaneChangeFadeHold"  # BOOL, default On

# Moved this far toward the target (m) since the lock before a fade is held.
# Dec 5 6:30 PM: 1.14 m at +3 s; Dec 8 6:45 AM: 1.15 m at +3 s.
HOLD_MIN_MOVE_M = 1.0
# Hold allowed only this long after the lock (the change start).
HOLD_CEILING_S = 6.0
# Driver torque against the change at or past this (Nm) ever since the lock: no hold.
OPPOSE_NM = SOFT_YIELD_TRIGGER_NM
# Faint-line continuity gate (m); adjacent lines are ~3.3 m apart.
SOFT_GATE_M = LINE_MATCH_GATE_M
# Inside a hold the stall re-pulse may fire only while the faint line was matched this recently (s)
# and the car has not crossed it, so a held change can never re-pulse a car that is already in
# (or may already be in) the target lane into a second change.
SOFT_FRESH_S = 0.5


def read_enabled() -> bool:
  try:
    from openpilot.common.params import Params
    return bool(Params().get_bool(PARAM_ENABLED))
  except Exception:
    # Key not built into this params lib (tests / old build): default On.
    return True


def _dist(direction: int, line_y: float) -> float:
  return -line_y if direction == LEFT else line_y


class FadeHold:
  """Per-lock state. ``update`` once per DesireHelper frame, after target.update()."""

  def __init__(self, enabled: bool | None = None):
    self._forced = enabled
    self.enabled = True if enabled is None else bool(enabled)
    self.holding = False
    self.held_ever = False
    self._target = None
    self._start_dist = 0.0
    self._soft_y = 0.0
    self._lat_ok = True
    self._opposed = False
    self._soft_stale_s = 0.0

  @property
  def blocks_repulse(self) -> bool:
    """True while held and the crossing is behind the car or not freshly seen."""
    if not self.holding or self._target is None:
      return False
    return self._target.crossed or self._soft_stale_s > SOFT_FRESH_S + 1e-9

  @property
  def moved_m(self) -> float:
    if self._target is None:
      return 0.0
    return self._start_dist - _dist(self._target.direction, self._soft_y)

  def _new_lock(self, target) -> None:
    self._target = target
    self.enabled = read_enabled() if self._forced is None else self._forced
    self._start_dist = target.dist_to_line_m
    self._soft_y = target.line_y
    self._lat_ok = True
    self._opposed = False
    self._soft_stale_s = 0.0
    self.holding = False
    self.held_ever = False

  def update(self, target, offsets, lateral_active: bool, torque_nm: float) -> bool:
    """True while a low-confidence cancel must be held off for this lock."""
    if target is None:
      self._target = None
      self.holding = False
      return False
    if target is not self._target:
      self._new_lock(target)

    # Follow the crossing line through a fade by continuity (any probability).
    self._soft_stale_s += 0.05
    if target.low_conf_s == 0.0:
      self._soft_y = target.line_y
      self._soft_stale_s = 0.0
    elif offsets is not None:
      ys = offsets[0]
      near = min(ys, key=lambda y: abs(y - self._soft_y))
      if abs(near - self._soft_y) <= SOFT_GATE_M:
        self._soft_y = near
        self._soft_stale_s = 0.0

    if not lateral_active:
      self._lat_ok = False
    against = -torque_nm if target.direction == LEFT else torque_nm
    if against >= OPPOSE_NM:
      self._opposed = True

    self.holding = bool(self.enabled and target.low_confidence and self._lat_ok and not self._opposed
                        and self.moved_m >= HOLD_MIN_MOVE_M - 1e-9 and target.age_s < HOLD_CEILING_S)
    if self.holding:
      # Geometry (crossed / finishing / progress) follows the faint line while held.
      target.line_y = self._soft_y
      if not self.held_ever:
        self.held_ever = True
        try:
          from openpilot.common.swaglog import cloudlog
          cloudlog.event("nap_lc_fade_hold", moved_m=round(self.moved_m, 2), age_s=round(target.age_s, 2))
        except Exception:
          pass
    return self.holding
