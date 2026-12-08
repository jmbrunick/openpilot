"""NAP Screen Muting: a dark, low-light onroad screen.

When enabled and the car is onroad, the onroad screen goes black except for the
MAX (set) speed and the speed limit, drawn small in a dim silver. Alerts of every
size and status (Take Control Immediately, collision warnings, soft-disable,
driver monitoring) still draw exactly as they do today. A tap anywhere on the
onroad screen brings the normal UI back for WAKE_SECONDS; every tap while awake
restarts that timer. The tap that wakes the screen is swallowed so it does not
also open the sidebar or press a HUD button.

This file is pure logic (no raylib, no cereal) so it can be unit tested. The
drawing lives in muted_view.py. The state is one process-wide object,
`screen_muting`, shared by the onroad view and the brightness code.

Hooks into comma's code (kept tiny on purpose):
  * onroad/augmented_road_view.py (3X) and mici/onroad/augmented_road_view.py
    (comma four): draw the muted view instead of the normal one, and route taps.
  * ui_state.Device._update_brightness: one call to dim_brightness().
"""
from __future__ import annotations

import math
import time

PARAM_ENABLED = "NAPScreenMuting"  # BOOL, default On
WAKE_SECONDS = 40.0  # a tap shows the normal UI for this long
PARAM_PERIOD_S = 1.0  # the toggle is reread at most this often

# Backlight while muted: this fraction of whatever auto-brightness chose, never
# below the display's own floor, and never while an alert is on screen.
MUTED_BRIGHTNESS_SCALE = 0.6

# Colors (r, g, b, a). Dim silver: no white fills, nothing bright.
MUTED_SILVER = (120, 124, 130, 255)
MUTED_SILVER_LABEL = (88, 92, 98, 255)

# What the muted screen is allowed to show. The tests pin this list.
MUTED_VISIBLE = ("max_speed", "speed_limit", "gap_lock_tile", "current_speed_bottom_left", "alerts")
MUTED_HIDDEN = (
  "camera", "path_and_lane_lines", "lead_markers", "current_speed_readout",
  "set_speed_box", "limit_sign", "stoplight_chip",
  "radar_overlay", "driver_face", "colored_border", "sidebar_bookmark_buttons",
)


class ScreenMuting:
  """Mute/wake timer plus the cached on/off toggle."""

  def __init__(self, params=None, clock=time.monotonic, wake_seconds: float = WAKE_SECONDS,
               period_s: float = PARAM_PERIOD_S):
    self._params = params
    self._clock = clock
    self._wake_seconds = wake_seconds
    self._period_s = period_s
    self._enabled = True  # matches the param default
    self._last_read: float | None = None  # first read always happens
    self._awake_until = -math.inf  # muted until the first tap
    self._consume_release = False
    self._alert_visible = False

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

  # --- mute / wake --------------------------------------------------------
  def is_muted(self, onroad: bool = True, now: float | None = None) -> bool:
    """True when the onroad screen should be drawn muted right now."""
    if not onroad:
      return False
    now = self._clock() if now is None else now
    self.refresh(now)
    return self._enabled and now >= self._awake_until

  def awake_remaining(self, now: float | None = None) -> float:
    now = self._clock() if now is None else now
    return max(0.0, self._awake_until - now)

  def on_tap(self, onroad: bool = True, now: float | None = None) -> bool:
    """A tap landed on the onroad screen.

    Returns True when that tap woke a muted screen: the caller must then swallow
    it (no sidebar toggle, no HUD button). A tap while already awake restarts the
    timer and returns False so the normal tap action still runs.
    """
    if not onroad:
      return False
    now = self._clock() if now is None else now
    self.refresh(now)
    if not self._enabled:
      return False
    was_muted = now >= self._awake_until
    self._awake_until = now + self._wake_seconds
    self._consume_release = was_muted
    return was_muted

  def consume_release(self) -> bool:
    """For views that act on finger-up: True once after a tap that woke the screen."""
    swallowed, self._consume_release = self._consume_release, False
    return swallowed

  # --- brightness ---------------------------------------------------------
  def set_alert_visible(self, visible: bool) -> None:
    self._alert_visible = bool(visible)

  def dim_brightness(self, brightness: float, floor: float, onroad: bool = True,
                     now: float | None = None) -> float:
    """Brightness the backlight logic should use. Unchanged unless muted with no alert."""
    if self._alert_visible or not self.is_muted(onroad, now):
      return brightness
    return min(brightness, max(floor, brightness * MUTED_BRIGHTNESS_SCALE))


screen_muting = ScreenMuting()
