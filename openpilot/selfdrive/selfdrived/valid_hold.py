"""Short "valid" blips must not raise the Communication Issue / locationd alerts.

Dec 5 2026 5:05:06 and 5:10:04 AM CT (route 00000044): modeld skipped one camera frame (vipc dropped = 1), so
that one cameraOdometry message was published valid=False. The invalid flag then rippled through
locationd -> calibrationd -> paramsd/lagd/torqued/dmonitoringd and cleared on its own within 0.2-0.5 s, but
selfdrived raised commIssue / locationdTemporaryError (a TAKE CONTROL IMMEDIATELY soft disable) on the first
invalid cycle. Control never stopped; only the alarm did.

A service that is not alive, or is below its frequency, is still flagged immediately. Only the `valid` flag has
to stay false for VALID_HOLD_S in a row before it counts.
"""

VALID_HOLD_S = 1.0


class InvalidHold:
  """True only after the condition has been true continuously for hold_s."""

  def __init__(self, hold_s: float = VALID_HOLD_S):
    self.hold_s = float(hold_s)
    self._since: float | None = None

  def update(self, bad: bool, t: float) -> bool:
    if not bad:
      self._since = None
      return False
    if self._since is None:
      self._since = t
    return (t - self._since) >= self.hold_s

  def reset(self) -> None:
    self._since = None
