"""HUD chip for stoplightd and the red-light-in-path experiment. No raylib here.

The same RED LIGHT / GREEN - GO badge is used in both cases. There is no
separate icon file: the HUD draws this text and a colored dot.

  RED LIGHT   while stoplightd sees a confirmed red ahead and the car is
              stopped in Drive, or (when NAPRedLightPathExp is On) while
              redlightpathd has a red head in our path. The path flag
              holds PATH_HOLD_S after the last redInPath so a 1 Hz log
              does not flicker.
  GREEN - GO  for GREEN_FLASH_S after stoplightd's red turned green (the
              ding). The experiment never shows green.

Stoplightd wins when both are active: a live stopped-at-red or green-flash
state is shown as-is, and the path flag is ignored until that state ends.
Nothing shows with both toggles Off, or when both messages have gone quiet
for STALE_S.
"""
from __future__ import annotations

RED_TEXT = "RED LIGHT"
GREEN_TEXT = "GREEN - GO"
RED_RGBA = (255, 72, 60, 255)
GREEN_RGBA = (70, 225, 120, 255)
GREEN_FLASH_S = 3.0
STALE_S = 2.5
PATH_HOLD_S = 1.8


class StoplightChip:
  def __init__(self):
    self._green_since: float | None = None
    self._path_until: float = -1e9

  def update(self, msg, age_s: float, now: float,
             path_msg=None, path_age_s: float = 1e9) -> tuple[str, tuple[int, int, int, int]] | None:
    """(text, rgba) to draw, or None.

    age_s / path_age_s: seconds since the last stoplightNAP / redLightPathNAP.
    """
    try:
      live = msg is not None and age_s <= STALE_S and bool(msg.enabled) and bool(msg.gated)
      green = live and bool(msg.green)
      red = live and bool(msg.redLight)
    except Exception:
      live = green = red = False

    path_on = False
    try:
      path_on = (path_msg is not None and path_age_s <= STALE_S and
                 bool(path_msg.enabled) and bool(path_msg.redInPath))
    except Exception:
      path_on = False
    if path_on:
      self._path_until = now + PATH_HOLD_S
    path_held = now <= self._path_until

    if green:
      if self._green_since is None:
        self._green_since = now
      if now - self._green_since <= GREEN_FLASH_S:
        return GREEN_TEXT, GREEN_RGBA
      # Flash over: if the path experiment still has a red, show that.
      if path_held:
        return RED_TEXT, RED_RGBA
      return None
    if live:
      self._green_since = None
      if red:
        return RED_TEXT, RED_RGBA
      # Stopped in Drive with no confirmed red: do not show a path flag over
      # stoplightd's "no light" state.
      return None
    self._green_since = None
    if path_held:
      return RED_TEXT, RED_RGBA
    return None


def _age(sm, name: str, now: float) -> tuple[object | None, float]:
  try:
    if not sm.seen.get(name, False):
      return None, 1e9
    return sm[name], now - float(sm.recv_time[name])
  except Exception:
    return None, 1e9


def chip_from_sm(chip: StoplightChip, sm, now: float):
  """Read stoplightNAP and redLightPathNAP from a SubMaster.

  now is time.monotonic() (SubMaster recv_time clock).
  """
  try:
    msg, age = _age(sm, "stoplightNAP", now)
    path_msg, path_age = _age(sm, "redLightPathNAP", now)
    return chip.update(msg, age, now, path_msg, path_age)
  except Exception:
    return None
