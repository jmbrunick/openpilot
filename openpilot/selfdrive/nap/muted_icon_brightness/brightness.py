"""NAP Muted Icon Auto Brightness: the muted screen's silver letters follow the ambient light.

The muted onroad screen (nap/screen_muting) draws MAX, LIMIT, the gap lock tile and the
current speed in a fixed dim silver, and lowers the backlight to 60 % of what auto-brightness
chose (never below the display floor). That is right at night, but in daylight the letters are
hard to read.

This module brightens only those letters. It reuses the main screen's own auto-brightness curve
(the CIE 1931 lightness of the wide road camera's exposure, ui_state.Device._update_brightness)
and asks: how much brighter is that curve than the backlight the muted screen actually runs at?
The letters are scaled by that ratio. So the letters' perceived brightness (letter shade x
backlight) follows exactly the same gradient as the main screen's brightness:

  * low light: the muted backlight is already at the floor and equals auto-brightness, ratio 1,
    so the letters are exactly today's dim silver;
  * daylight: auto-brightness climbs to 100 while the muted backlight only reaches 60, so the
    ratio climbs smoothly to 100 / 60 = 1.667 (silver 120 -> 200, label 88 -> 147);
  * an alert on the muted screen puts the backlight back to full auto-brightness, so the ratio
    is 1 again and the letters stay today's silver (alerts themselves are never touched);
  * no light reading (wide road camera not alive): ratio 1, today's silver.

The ratio is never above 255 / 130, so no channel clips and the silver tint is kept.
The auto-brightness value is smoothed with the same 10 s first-order filter and the same
60 fps step the backlight uses, so the letters never flicker or jump.
Smooth by construction across alert changes: backlight x ratio = auto-brightness either way.

Param NAPMutedIconAutoBrightness (BOOL, default On). Off = exactly today's fixed silver.

Hooks into comma's / screen muting's code (kept tiny on purpose):
  * nap/screen_muting/muted_view.py: one update() call per muted frame and the letter colors
    pass through brighten_color().
"""
from __future__ import annotations

import math
import time

from openpilot.selfdrive.nap.screen_muting.screen_muting import MUTED_BRIGHTNESS_SCALE

PARAM_ENABLED = "NAPMutedIconAutoBrightness"  # BOOL, default On
PARAM_PERIOD_S = 1.0  # the toggle is reread at most this often

# Same curve constants as selfdrive/ui/ui_state.py (comma 3X: floor 30).
AUTO_BRIGHTNESS_MIN = 30.0
AUTO_BRIGHTNESS_MAX = 100.0
# Backlight while muted = 60 % of auto-brightness: screen_muting.MUTED_BRIGHTNESS_SCALE
# (imported at the top so the two can never drift apart).
# Same filter as Device._brightness_filter: 10 s time constant, stepped once per 60 fps frame.
FILTER_RC_S = 10.0
FRAME_DT_S = 1.0 / 60.0
# Brightest channel of the muted silver colors, screen_muting.MUTED_SILVER = (120, 124, 130, 255).
MAX_MUTED_CHANNEL = 130
MAX_GAIN = 255.0 / MAX_MUTED_CHANNEL


def cie_lightness(light_sensor: float) -> float:
  """CIE 1931 lightness (0..1) of the light reading, as ui_state._update_brightness computes it."""
  if light_sensor <= 8.0:
    return light_sensor / 903.3
  return ((light_sensor + 16.0) / 116.0) ** 3.0


def auto_brightness(light_sensor: float, brightness_min: float = AUTO_BRIGHTNESS_MIN) -> float:
  """The main screen's auto-brightness target (before its filter), brightness_min..100."""
  cie = min(max(cie_lightness(light_sensor), 0.0), 1.0)
  return brightness_min + cie * (AUTO_BRIGHTNESS_MAX - brightness_min)


def muted_backlight(auto: float, brightness_min: float = AUTO_BRIGHTNESS_MIN) -> float:
  """Backlight while muted with no alert: screen_muting.ScreenMuting.dim_brightness."""
  return min(auto, max(brightness_min, auto * MUTED_BRIGHTNESS_SCALE))


def letter_gain(auto: float, alert_visible: bool = False,
                brightness_min: float = AUTO_BRIGHTNESS_MIN) -> float:
  """How much brighter to draw the muted letters so they follow the auto-brightness curve."""
  if alert_visible:
    return 1.0  # backlight is back at full auto-brightness while an alert shows
  shown = muted_backlight(auto, brightness_min)
  if shown <= 0.0:
    return 1.0
  return min(MAX_GAIN, max(1.0, auto / shown))


def brighten_color(color: tuple[int, int, int, int], gain: float) -> tuple[int, int, int, int]:
  """Scale an (r, g, b, a) color by gain, keeping alpha. gain 1.0 returns the color unchanged."""
  if gain == 1.0:
    return tuple(color)
  r, g, b, a = color
  scaled = [min(255, max(0, int(round(c * gain)))) for c in (r, g, b)]
  return (scaled[0], scaled[1], scaled[2], a)


class MutedIconBrightness:
  """Smoothed letter gain plus the cached on/off toggle."""

  def __init__(self, params=None, clock=time.monotonic, period_s: float = PARAM_PERIOD_S):
    self._params = params
    self._clock = clock
    self._period_s = period_s
    self._enabled = True  # matches the param default
    self._last_read: float | None = None
    self._filtered_auto: float | None = None
    self._gain = 1.0

  # --- toggle -------------------------------------------------------------
  @property
  def enabled(self) -> bool:
    self.refresh()
    return self._enabled

  def refresh(self, now: float | None = None) -> None:
    now = self._clock() if now is None else now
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
      # keep the last known value (default On if a read never succeeded)
      pass

  # --- per frame ----------------------------------------------------------
  @property
  def gain(self) -> float:
    return self._gain

  def update(self, light_sensor: float, alert_visible: bool = False, now: float | None = None) -> float:
    """Call once per muted frame. Returns the letter gain to use this frame (1.0 = today)."""
    now = self._clock() if now is None else now
    self.refresh(now)
    if not self._enabled:
      self._gain = 1.0
      return self._gain

    try:
      light = float(light_sensor)
    except (TypeError, ValueError):
      light = -1.0
    if not math.isfinite(light) or light < 0.0:
      # no ambient reading: today's letters
      self._gain = 1.0
      return self._gain

    target = auto_brightness(light)
    if self._filtered_auto is None:
      self._filtered_auto = target  # first reading: start there, no ramp from a guess
    else:
      # one step per UI frame, same fixed 60 fps step as Device._brightness_filter
      alpha = FRAME_DT_S / (FILTER_RC_S + FRAME_DT_S)
      self._filtered_auto += (target - self._filtered_auto) * alpha
    self._gain = letter_gain(self._filtered_auto, alert_visible)
    return self._gain

  def brighten_color(self, color):
    return brighten_color(color, self._gain)


muted_icon_brightness = MutedIconBrightness()
