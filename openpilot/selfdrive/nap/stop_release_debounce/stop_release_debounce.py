"""Confirm the final planner release before starting from a stop (Pre-AP).

Runs on the published decision, after the existing radar, lead-departure,
stop-gap and traffic-hold logic. A stop request always takes effect immediately.
The planner's internal state is not changed.
"""

from __future__ import annotations

from openpilot.common.realtime import DT_MDL

RELEASE_HOLD_S = 0.1
LAUNCH_SPEED_MS = 1.0


class StopReleaseDebounce:
  def __init__(self):
    self.should_stop = False
    self.release_s: float | None = None

  def update(self, should_stop: bool, *, stopped_or_creeping: bool = True, dt: float = DT_MDL) -> bool:
    should_stop = bool(should_stop)
    if should_stop or not self.should_stop or not stopped_or_creeping:
      self.should_stop = should_stop
      self.release_s = None
      return self.should_stop

    # The first release frame starts the timer. At 20 Hz the decision is
    # released on the third frame, 0.1 s after the first.
    if self.release_s is None:
      self.release_s = 0.0
    else:
      self.release_s += float(dt)
    if self.release_s + 1e-6 >= RELEASE_HOLD_S:
      self.should_stop = False
      self.release_s = None
    return self.should_stop


def published_should_stop(planner, sm) -> bool:
  decision = bool(planner.output_should_stop)
  if not getattr(planner, "_is_preap", False):
    return decision
  debounce = getattr(planner, "_stop_release_debounce", None)
  if debounce is None:
    debounce = StopReleaseDebounce()
    planner._stop_release_debounce = debounce
  cs = sm["carState"]
  return debounce.update(
    decision,
    stopped_or_creeping=abs(float(cs.vEgo)) <= LAUNCH_SPEED_MS,
    dt=float(getattr(planner, "dt", DT_MDL)),
  )
