"""NAP Quiet Chimes (Tesla-style Joe Mode).

When enabled, everyday chimes and prompts play at a chosen preset of the
volume soundd already chose (including ambient-noise scaling):
Ninja 15%, Whisper 35% (default), Polite 55%, Nag 75%. A small floor keeps
them audible in a quiet cabin. Take Control Immediately and collision warnings
(FCW / AEB / Brake, Risk of Collision) stay at full volume. Other alerts,
including soft-disable (which also uses the warningSoft sound), are quieted
when soundd can tell them apart from FCW by alert type.

soundd calls QuietChimes.scale(...) once per 20 Hz loop, not from the audio
callback. The settings params (on/off and preset) are reread at most once a second.
"""
from __future__ import annotations

import math

PARAM_ENABLED = "NAPQuietChimes"  # BOOL, default On
# Volume presets for NAPQuietChimesLevel (INT 0..3):
#   0 Ninja 15%, 1 Whisper 35% (default), 2 Polite 55%, 3 Nag 75%.
PARAM_LEVEL = "NAPQuietChimesLevel"
PRESET_SCALES = (0.15, 0.35, 0.55, 0.75)
PRESET_LABELS = ("Ninja", "Whisper", "Polite", "Nag")
DEFAULT_LEVEL = 1  # Whisper
QUIET_SCALE = PRESET_SCALES[DEFAULT_LEVEL]
# After the preset scale, do not drop below this while a sound is actually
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

# Take Control Immediately sounds. warningSoft is NOT in this set: it is
# shared by FCW and soft-disable, so those are classified by alert type.
IMMEDIATE_ALERT_IDS = frozenset({
  WARNING_IMMEDIATE_SYSTEM,
  WARNING_IMMEDIATE_USER,
})

# selfdriveState.alertType is "{eventName}/{eventType}", e.g. "fcw/permanent".
# stockFcw currently has no sound; aeb/stockAeb use VisualAlert.fcw with
# AudibleAlert.none. They are still classified so a later sound stays loud.
COLLISION_EVENT_NAMES = frozenset({"fcw", "aeb", "stockAeb", "stockFcw"})


def _as_int(value):
  try:
    return int(value)
  except (TypeError, ValueError):
    return None


def level_scale(level) -> float:
  """Scale for a stored preset level. Unset, unreadable, or out-of-range -> Whisper."""
  if isinstance(level, bool):
    return QUIET_SCALE
  idx = _as_int(level)
  if idx is None or not 0 <= idx < len(PRESET_SCALES):
    return QUIET_SCALE
  return PRESET_SCALES[idx]


def collision_alert(alert_type: str = "") -> bool:
  """True when alertType names an FCW / AEB / collision event."""
  text = "" if alert_type is None else str(alert_type).strip()
  if not text:
    return False
  name = text.split("/", 1)[0]
  return name in COLLISION_EVENT_NAMES


def is_critical(alert_id, sound_id=None, alert_type: str = "") -> bool:
  """True when Quiet Chimes must leave this sound at full volume.

  Take Control Immediately (and its escalated max sounds) always stay loud.
  Collision warnings stay loud, identified by alert type (fcw, aeb, …),
  not by the warningSoft sound alone. warningSoft without a type is treated
  as loud — that sound is shared with FCW, so we fail safe when we cannot tell.
  A known non-collision type (e.g. commIssue/softDisable) is not critical.
  """
  if collision_alert(alert_type):
    return True
  alert = _as_int(alert_id)
  sound = _as_int(sound_id)
  if alert in IMMEDIATE_ALERT_IDS or sound in IMMEDIATE_ALERT_IDS:
    return True
  if alert == DM_CRITICAL_MAX or sound == DM_CRITICAL_MAX:
    return True
  # CRITICAL_MAX is also the escalated warningSoft (FCW or soft-disable).
  # Immediate-system escalation stays loud. Escalated warningSoft follows
  # the type rule below (or fails safe if the type is missing).
  if sound == CRITICAL_MAX and alert == WARNING_IMMEDIATE_SYSTEM:
    return True
  if alert == WARNING_SOFT or sound == CRITICAL_MAX or alert == CRITICAL_MAX:
    if (alert_type or "").strip():
      return False
    return True
  return False


def scale_volume(volume, alert_id, enabled: bool, sound_id=None, alert_type: str = "",
                 quiet_scale: float = QUIET_SCALE) -> float:
  """Return the volume soundd should play for this alert.

  When Quiet Chimes is on, non-critical sounds are scaled to quiet_scale
  (the chosen preset, default Whisper 35%) of the already ambient-adjusted
  volume, then floored so they stay audible.
  Critical alerts and the off path are left unchanged.
  """
  try:
    level = float(volume)
  except (TypeError, ValueError):
    level = 0.0
  if not math.isfinite(level):
    level = 0.0
  if level <= 0.0 or (not enabled) or is_critical(alert_id, sound_id=sound_id, alert_type=alert_type):
    return level
  try:
    scale = float(quiet_scale)
  except (TypeError, ValueError):
    scale = QUIET_SCALE
  if not math.isfinite(scale) or not 0.0 < scale <= 1.0:
    scale = QUIET_SCALE
  return max(level * scale, QUIET_FLOOR)


class QuietChimes:
  """Periodic param reader + volume hook for soundd."""

  def __init__(self, params=None, period_s: float = PARAM_PERIOD_S):
    self._params = params
    self._period_s = period_s
    self._enabled = True  # matches the param default
    self._scale = QUIET_SCALE  # Whisper until a preset is read
    self._last_read = None  # first scale() always reads

  @property
  def enabled(self) -> bool:
    return self._enabled

  @property
  def scale_factor(self) -> float:
    return self._scale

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
      try:
        self._scale = level_scale(params.get(PARAM_LEVEL, return_default=True))
      except Exception:
        self._scale = QUIET_SCALE
    except Exception:
      # Keep the last known value (default On if a read has never succeeded).
      pass

  def scale(self, alert_id, volume, now: float | None = None, sound_id=None, alert_type: str = "") -> float:
    if now is None:
      import time
      now = time.monotonic()
    self.refresh(now)
    return scale_volume(volume, alert_id, self._enabled, sound_id=sound_id, alert_type=alert_type,
                        quiet_scale=self._scale)
