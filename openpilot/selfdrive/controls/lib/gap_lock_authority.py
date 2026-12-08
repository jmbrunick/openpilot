"""Gap Lock authority (Pre-AP, NAPGapLockAuthority, default On).

While Gap Lock holds a solid radar target, the locked meters own
longitudinal. The unified lead law still computes the command, but the
planner stops feeding it the terms that let the camera model or the road
shape overrule the lock:

* curve ceilings: the turn accel cap (limit_accel_in_turns), the curve
  preview / curve-follow accel ceiling and its post-hoc min, and the
  reactive curve speed cap;
* the model-confidence blend, the model-path off-path / leaving fade, the
  model-path trust and path credit (the radar reading is used instead);
* MAX in the pulling-away branch (MAX is already skipped in the law).

Safety still wins: FCW, should-stop and force-decel keep the deeper
lead-free command, the longcontrol actuator guards are downstream and
unchanged, the hard-decel floor stays (radar-only trust), and a different
(cut-in) lead is not the locked target, so it is never owned.

Target lost (the locked car changes lanes, a cut-in takes leadOne, radar
drops it): the lock holds the current speed (0 m/s², no climb back to MAX
and no curve braking) for AUTHORITY_ABSENT_S. Any lead in front is still
followed on the locked meters and may only brake that hold. A solid
return of the target inside the window resumes the lock; after it the
latch clears and the normal law takes over. Brake, gas, cancel or a
disengage clear the latch at once (gap_lock.py, unchanged).

Off (NAPGapLockAuthority = 0) is the previous behavior exactly, including
the 2 s absent window.
"""
from __future__ import annotations

from dataclasses import dataclass

PARAM_KEY = "NAPGapLockAuthority"
AUTHORITY_ABSENT_S = 4.0
LEGACY_ABSENT_S = 2.0

MODE_OFF = 0   # no lock, or authority switched off: the existing path
MODE_OWN = 1   # locked and the target is solid: the lock owns longitudinal
MODE_HOLD = 2  # locked, target not solid: hold current speed


def authority_param_enabled(params) -> bool:
  """Default On. Only an explicit False (param 0) turns it off.

  A missing key or a params double that raises keeps the default.
  """
  try:
    return params.get_bool(PARAM_KEY) is not False
  except Exception:
    return True


def _solid(live: bool, lead, track_id) -> bool:
  if not live or track_id is None:
    return False
  try:
    return lead.radar is True and int(lead.radarTrackId) == int(track_id)
  except (TypeError, ValueError, AttributeError):
    return False


@dataclass
class AuthorityFrame:
  """What the lead-follow step uses this frame."""
  mode: int = MODE_OFF
  gap_m: float | None = None

  @property
  def owns(self) -> bool:
    return self.mode == MODE_OWN

  @property
  def holding(self) -> bool:
    return self.mode == MODE_HOLD

  @property
  def active(self) -> bool:
    return self.mode != MODE_OFF


class GapLockAuthority:
  """Decides OFF / OWN / HOLD each frame and sizes the latch's absent window."""

  def __init__(self) -> None:
    self.enabled = True
    self.frame = AuthorityFrame()

  def update(self, *, enabled: bool, latch, lead, live: bool) -> AuthorityFrame:
    self.enabled = bool(enabled)
    # The latch reads this on its next update (lead-loss window).
    try:
      latch.absent_s = AUTHORITY_ABSENT_S if self.enabled else LEGACY_ABSENT_S
    except AttributeError:
      pass
    gap_m = getattr(latch, "gap_m", None)
    if not self.enabled or gap_m is None:
      self.frame = AuthorityFrame()
    elif _solid(live, lead, getattr(latch, "track_id", None)):
      self.frame = AuthorityFrame(MODE_OWN, float(gap_m))
    else:
      self.frame = AuthorityFrame(MODE_HOLD, float(gap_m))
    return self.frame


def hold_command(lead_command: float | None) -> float:
  """Hold current speed; a lead in front may only brake it."""
  if lead_command is None:
    return 0.0
  return min(0.0, float(lead_command))
