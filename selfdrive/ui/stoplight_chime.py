"""Sound id for the stoplight ding (light_green.wav).

Kept out of soundd so tests can import it without cereal. Two sources can
ask for the same ding; both reuse this one wav and this one sound id. There
is no second sound file.

  stoplightd  sets stoplightNAP.chime on the one message where a red signal
              turned green while the car sat stopped in Drive.
  redlightpathd  the first time redInPath latches for a light (streak == 1),
              with a 10 s cooldown or until redInPath has been false for
              CLEAR_TICKS ticks. Never while stoplightd is in its own
              stopped-at-red or green-flash state, and only when
              NAPRedLightPathExp is On (redLightPathNAP.enabled).

soundd plays the ding once. It never interrupts a selfdrived alert sound
that is still playing, and it never changes engagement or control.
"""
from __future__ import annotations

import math

STOPLIGHT_CHIME_ID = -201
STOPLIGHT_CHIME_FILE = "light_green.wav"
# Quiet-cabin scaling cannot drop the ding below this level.
STOPLIGHT_CHIME_MIN_VOLUME = 0.7
PATH_COOLDOWN_S = 10.0
PATH_CLEAR_TICKS = 3
STALE_S = 2.5


def should_ding(msg) -> bool:
  """True for a stoplightNAP message that carries the ding."""
  try:
    return bool(msg.enabled) and bool(msg.chime)
  except Exception:
    return False


def path_blocked_by_stoplight(msg, age_s: float) -> bool:
  """True when stoplightd owns the HUD (stopped at red, or the green flash)."""
  try:
    return (msg is not None and age_s <= STALE_S and bool(msg.enabled) and
            bool(msg.gated) and (bool(msg.redLight) or bool(msg.green)))
  except Exception:
    return False


class PathDing:
  """One ding when redInPath first latches, with a cooldown and a clear-gap."""

  def __init__(self):
    self._last: float = -1e9
    self._clear: int = PATH_CLEAR_TICKS

  def reset(self) -> None:
    self._last = -1e9
    self._clear = PATH_CLEAR_TICKS

  def update(self, path_msg, now: float, stop_msg=None, stop_age_s: float = 1e9) -> bool:
    """True on the one tick the path experiment should ding."""
    try:
      on = (path_msg is not None and bool(path_msg.enabled) and bool(path_msg.redInPath))
      streak = int(path_msg.streak) if on else 0
    except Exception:
      on, streak = False, 0
    if not on:
      self._clear += 1
      return False
    first = streak == 1 or self._clear >= PATH_CLEAR_TICKS
    self._clear = 0
    if not first:
      return False
    if path_blocked_by_stoplight(stop_msg, stop_age_s):
      return False
    if now - self._last < PATH_COOLDOWN_S:
      return False
    self._last = now
    return True


def floor_volume(alert_id, volume: float) -> float:
  if alert_id != STOPLIGHT_CHIME_ID:
    return volume
  try:
    level = float(volume)
  except (TypeError, ValueError):
    level = 0.0
  if not math.isfinite(level):
    level = 0.0
  return max(level, STOPLIGHT_CHIME_MIN_VOLUME)
