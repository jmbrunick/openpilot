"""Target lock for a tipped lane change.

When a tipped lane change starts (preLaneChange -> laneChangeStarting on
the confirm nudge), DesireHelper locks a target: the direction and the
lane line the car must cross. The line is taken from modelV2 laneLines:
the ego left line (laneLines[1]) for a left change, the ego right line
(laneLines[2]) for a right change.

Frame: modelV2 laneLines y is in the device frame, +y to the right, so
the ego left line is negative and the ego right line positive. y[0]
(the closest point ahead) is the lateral offset from the car.

The locked line is followed by continuity. The four laneLines slots
re-index as the car crosses a line, so each model frame the tracked line
is the confident line closest to where it was last frame (within
LINE_MATCH_GATE_M). From it:

* ``dist_to_line_m``: signed distance still to travel to the line, in
  the change direction. Positive before the crossing, negative after.
* lane width: ego right - ego left when both are confident and sane,
  otherwise the last good width.
* ``progress`` in lane widths from the original lane center, measured
  toward the target: 0.0 = centered in the original lane, 0.5 = on the
  line, 1.0 = centered in the target lane.

The change is complete when the line has been crossed and the car is
within CENTERED_TOL_M of the target lane center for CENTERED_HOLD_S.
Completion is geometry, not a timer.

If the tracked line is not confidently seen for LOW_CONFIDENCE_CANCEL_S
*before the change is committed*, the lock reports low confidence and the
caller cancels rather than guessing which lane the car is in. Once the
change is committed (NAP lc_commit_target, param NAPLaneChangeCommit,
default On) a fade is carried by dead reckoning for up to
DEAD_RECKON_MAX_S and the change finishes into the target lane.

Lock needs confidence only on the line being crossed (left line for a
left change, right line for a right change). A weak far line does not
matter: the lane width falls back to the last good width, else 3.7 m.
When the crossing line is weak, lock returns None and DesireHelper keeps
the change armed and retries (LOCK_RETRY_S), instead of cancelling.
"""

from openpilot.selfdrive.nap.lc_commit_target.commit import CommitTracker, reanchor  # NAP lc_commit_target (removable)


# Min laneLineProbs for a line to count as seen.
LANE_LINE_MIN_PROB = 0.4
# Tracked line unseen this long -> cancel. Short dropouts are tolerated.
LOW_CONFIDENCE_CANCEL_S = 1.0
# Total time from lock (including released / suspended time).
TARGET_LOCK_TIMEOUT_S = 12.0
# Within this of the target lane center counts as centered.
CENTERED_TOL_M = 0.30
CENTERED_HOLD_S = 0.5
# Past the line by this much after a crossing before drifting back
# re-enters laneChangeStarting.
RECROSS_MARGIN_M = 0.20
# Continuity gate for the tracked line between model frames.
LINE_MATCH_GATE_M = 1.2

# Lat up with no gain in progress for this long -> re-pulse the desire.
STALL_REPULSE_S = 3.0
STALL_PROGRESS_LANES = 0.05

# A confirmed change whose crossing line is not seen keeps retrying the
# lock this long (a brief probability dip is not a refusal). After that the
# change stays armed (7 s window) and "Lane lines unclear" is shown.
LOCK_RETRY_S = 1.0
# modelV2.meta.laneChangeSignalsRemaining is otherwise a countdown that
# nothing reads. This value flags "lock refused, lane lines unclear" to
# selfdrived without a capnp change.
LANE_LINES_UNCLEAR_SIGNAL = 255

DEFAULT_LANE_WIDTH_M = 3.7
MIN_LANE_WIDTH_M = 2.4
MAX_LANE_WIDTH_M = 5.0

LEFT = 1
RIGHT = 2


def lane_line_offsets(model):
  """(ys, probs) from a modelV2-like object, or None if unusable.

  ys[i] is laneLines[i].y[0] (m, +right); probs[i] is laneLineProbs[i].
  """
  if model is None:
    return None
  try:
    lines = list(model.laneLines)
    probs = [float(p) for p in model.laneLineProbs]
    ys = [float(line.y[0]) if len(line.y) else 0.0 for line in lines]
  except Exception:
    return None
  if len(ys) < 4 or len(probs) < 4:
    return None
  return ys[:4], probs[:4]


def _sane_width(w: float) -> bool:
  return MIN_LANE_WIDTH_M <= w <= MAX_LANE_WIDTH_M


class LaneChangeTarget:
  def __init__(self, direction: int, line_y: float, lane_width: float):
    self.direction = int(direction)
    self.line_y = float(line_y)
    self.lane_width = float(lane_width)
    self.low_conf_s = 0.0
    self.centered_s = 0.0
    self.age_s = 0.0
    # NAP lc_commit_target: commitment + dead reckoning through a fade.
    self.commit = CommitTracker(self.progress, direction=self.direction)

  @classmethod
  def lock(cls, direction: int, offsets, last_width: float | None = None):
    """Lock the ego line in ``direction``; None if the crossing line is not confident.

    Only the line being crossed needs LANE_LINE_MIN_PROB. With a weak far
    line the width is ``last_width`` (if sane) or DEFAULT_LANE_WIDTH_M.
    """
    if offsets is None or direction not in (LEFT, RIGHT):
      return None
    ys, probs = offsets
    left_y, right_y = ys[1], ys[2]
    if probs[1] < LANE_LINE_MIN_PROB or probs[2] < LANE_LINE_MIN_PROB:
      # An ego line is weak. Only the line being crossed has to be seen.
      if probs[1 if direction == LEFT else 2] < LANE_LINE_MIN_PROB:
        return None
      if direction == LEFT and not left_y < 0.0:
        return None
      if direction == RIGHT and not right_y > 0.0:
        return None
      if abs(left_y if direction == LEFT else right_y) > MAX_LANE_WIDTH_M:
        return None
      width = last_width if last_width is not None and _sane_width(last_width) else DEFAULT_LANE_WIDTH_M
    else:
      if not (left_y < 0.0 < right_y):
        return None
      width = right_y - left_y
      if not _sane_width(width):
        width = DEFAULT_LANE_WIDTH_M
    line_y = left_y if direction == LEFT else right_y
    return cls(direction, line_y, width)

  @staticmethod
  def good_width(offsets):
    """Ego lane width when both ego lines are confident and sane, else None."""
    if offsets is None:
      return None
    ys, probs = offsets
    if min(probs[1], probs[2]) < LANE_LINE_MIN_PROB:
      return None
    if not (ys[1] < 0.0 < ys[2]):
      return None
    width = ys[2] - ys[1]
    return width if _sane_width(width) else None

  @property
  def dist_to_line_m(self) -> float:
    return -self.line_y if self.direction == LEFT else self.line_y

  @property
  def crossed(self) -> bool:
    return self.dist_to_line_m < 0.0

  @property
  def progress(self) -> float:
    return 0.5 - self.dist_to_line_m / self.lane_width

  @property
  def center_error_m(self) -> float:
    """Distance from the target lane center (0 when centered in it)."""
    return abs(self.dist_to_line_m + 0.5 * self.lane_width)

  @property
  def low_confidence(self) -> bool:
    """Fade cancel. Only before the change is committed (see lc_commit_target)."""
    if self.commit.carrying:
      return False
    return self.low_conf_s + 1e-9 >= LOW_CONFIDENCE_CANCEL_S

  @property
  def committed(self) -> bool:
    return self.commit.carrying

  @property
  def dead_reckon_expired(self) -> bool:
    """Committed change faded longer than DEAD_RECKON_MAX_S: finish or abort."""
    return self.commit.expired

  @property
  def timed_out(self) -> bool:
    return self.age_s > TARGET_LOCK_TIMEOUT_S

  @property
  def reached(self) -> bool:
    return self.crossed and self.centered_s + 1e-9 >= CENTERED_HOLD_S

  def update(self, offsets, dt: float, v_ego: float = 0.0, steer_angle_deg: float = 0.0,
             lat_active: bool = True) -> None:
    self.age_s += dt
    best = None
    if offsets is not None:
      ys, probs = offsets
      for y, p in zip(ys, probs, strict=True):
        if p < LANE_LINE_MIN_PROB:
          continue
        err = abs(y - self.line_y)
        if err <= LINE_MATCH_GATE_M and (best is None or err < best[0]):
          best = (err, y)
      if best is None and self.commit.carrying and self.commit.mode != "seen":
        # Lines are back after a dead-reckoned fade but none is near the estimate.
        anchor = reanchor(self.line_y, offsets, LANE_LINE_MIN_PROB)
        if anchor is not None:
          best = (abs(anchor - self.line_y), anchor)
    if best is None:
      self.low_conf_s += dt
      if self.commit.carrying:
        # Committed: keep the target by dead reckoning instead of cancelling.
        self.line_y = self.commit.dead_reckon(self.line_y, offsets, v_ego, steer_angle_deg, dt)
        self._update_centered(dt)
      else:
        self.centered_s = 0.0
      return
    self.low_conf_s = 0.0
    self.line_y = best[1]
    self.commit.on_seen(self.line_y, dt)
    # Commitment only accrues on frames where the line is really seen.
    self.commit.note(self.progress, lat_active, dt)
    ys, probs = offsets
    if probs[1] >= LANE_LINE_MIN_PROB and probs[2] >= LANE_LINE_MIN_PROB:
      width = ys[2] - ys[1]
      if _sane_width(width):
        self.lane_width = width
    self._update_centered(dt)

  def _update_centered(self, dt: float) -> None:
    if self.crossed and self.center_error_m <= CENTERED_TOL_M:
      self.centered_s += dt
    else:
      self.centered_s = 0.0
