"""NAP Quiet Chimes (Tesla-style Joe Mode).

When enabled, everyday chimes and prompts play at 30% of the volume soundd
already chose (including ambient-noise scaling). A small floor keeps them
audible in a quiet cabin. Take-control, soft-disable, and forward-collision
warnings stay at full volume.

soundd calls QuietChimes.scale(...) once per 20 Hz loop, not from the audio
callback. The settings param is reread at most once a second.
"""
from __future__ import annotations

import math

PARAM_ENABLED = "NAPQuietChimes"  # BOOL, default On
QUIET_SCALE = 0.30
# After the 30% scale, do not drop below this while a sound is actually
# playing. ~0.05 of full scale is still audible; a true zero stays zero.
QUIET_FLOOR = 0.05
PARAM_PERIOD_S = 1.0

# cereal log.SelfdriveState.AudibleAlert plus soundd's escalated max sounds.
# Kept as numbers so tests do not need cereal.
# warningSoft=4, warningImmediateSystem=5, warningImmediateUser=11
# CRITICAL_MAX=-1, DM_CRITICAL_MAX=-2 (internal ids in soundd.py)
WARNING_SOFT = 4
WARNING_IMMEDIATE_SYSTEM = 5
WARNING_IMMEDIATE_USER = 11
CRITICAL_MAX = -1
DM_CRITICAL_MAX = -2

CRITICAL_ALERT_IDS = frozenset({
  WARNING_SOFT,
  WARNING_IMMEDIATE_SYSTEM,
  WARNING_IMMEDIATE_USER,
  CRITICAL_MAX,
  DM_CRITICAL_MAX,
})


def is_critical(alert_id) -> bool:
  """True for take-control / soft-disable / FCW warning sounds."""
  try:
    return int(alert_id) in CRITICAL_ALERT_IDS
  except (TypeError, ValueError):
    return False


def scale_volume(volume, alert_id, enabled: bool) -> float:
  """Return the volume soundd should play for this alert.

  When Quiet Chimes is on, non-critical sounds are scaled to 30% of the
  already ambient-adjusted volume, then floored so they stay audible.
  Critical alerts and the off path are left unchanged.
  """
  try:
    level = float(volume)
  except (TypeError, ValueError):
    level = 0.0
  if not math.isfinite(level):
    level = 0.0
  if level <= 0.0 or (not enabled) or is_critical(alert_id):
    return level
  return max(level * QUIET_SCALE, QUIET_FLOOR)


class QuietChimes:
  """Periodic param reader + volume hook for soundd."""

  def __init__(self, params=None, period_s: float = PARAM_PERIOD_S):
    self._params = params
    self._period_s = period_s
    self._enabled = True  # matches the param default
    self._last_read = None  # first scale() always reads

  @property
  def enabled(self) -> bool:
    return self._enabled

  def refresh(self, now: float) -> None:
    if self._last_read is not None and (now - self._last_read) < self._period_s:
      return
    self._last_read = now
    try:
      params = self._params
      if params is None:
        from openpilot.common.params import Params
        params = self._params = Params()
      self._enabled = bool(params.get_bool(PARAM_ENABLED))
    except Exception:
      # Keep the last known value (default On if a read has never succeeded).
      pass

  def scale(self, alert_id, volume, now: float | None = None) -> float:
    if now is None:
      import time
      now = time.monotonic()
    self.refresh(now)
    return scale_volume(volume, alert_id, self._enabled)
