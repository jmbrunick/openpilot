"""Draws the muted onroad screen (see screen_muting.py for the rules).

One object per onroad view. The view calls render() first; when it returns True
the muted frame is done and the normal drawing is skipped. When it returns False
(toggle off, awake, or offroad) nothing was drawn and the view draws as usual.
"""
from __future__ import annotations

import raylib_nb as rl

from openpilot.selfdrive.nap.screen_muting import muted_hud
from openpilot.selfdrive.nap.screen_muting.screen_muting import ScreenMuting, screen_muting
from openpilot.system.ui.lib.application import FontWeight, gui_app


class MutedRoadView:
  def __init__(self, has_alert, scale: float = 1.0, muting: ScreenMuting | None = None):
    """has_alert: callable returning True while an alert is on screen (backlight stays up then)."""
    self._has_alert = has_alert
    self._scale = scale
    self._muting = muting or screen_muting
    self._font_bold = None
    self._font_medium = None

  @property
  def muting(self) -> ScreenMuting:
    return self._muting

  def on_tap(self, ui_state) -> bool:
    """True when this tap only woke the screen and must not do anything else."""
    return self._muting.on_tap(onroad=bool(ui_state.started))

  def consume_release(self) -> bool:
    return self._muting.consume_release()

  def render(self, rect, hud_rect, alert_renderer, ui_state) -> bool:
    """Draw the muted frame. Returns False (drawing nothing) when the screen is not muted.

    rect is the whole onroad view, hud_rect the area normal overlays use (alerts draw there).
    """
    if not self._muting.is_muted(onroad=bool(ui_state.started)):
      return False

    # Everything that is not on the allowed list is simply never drawn.
    rl.draw_rectangle_rec(rect, rl.BLACK)

    seen = bool(ui_state.received_since_started("carState"))
    items = muted_hud.layout(muted_hud.hud_text(ui_state.sm, ui_state.is_metric, seen),
                             hud_rect.x, hud_rect.y, self._scale)
    if self._font_bold is None:
      self._font_bold = gui_app.font(FontWeight.BOLD)
      self._font_medium = gui_app.font(FontWeight.MEDIUM)
    for item in items:
      font = self._font_bold if item.bold else self._font_medium
      rl.draw_text_ex(font, item.text, rl.Vector2(item.x, item.y), item.size, 0, rl.Color(*item.color))

    # Alerts: same renderer, same rect, same sizes and colors as the normal screen.
    self._muting.set_alert_visible(bool(self._has_alert()))
    rl.begin_scissor_mode(int(hud_rect.x), int(hud_rect.y), int(hud_rect.width), int(hud_rect.height))
    alert_renderer.render(hud_rect)
    rl.end_scissor_mode()
    return True
