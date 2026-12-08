"""Draws the muted onroad screen (see screen_muting.py for the rules).

Shows, all in dim silver: MAX and LIMIT (top-left), the gap lock tile under MAX,
the current speed (bottom-left), plus alerts drawn by the normal alert renderer.

One object per onroad view. The view calls render() first; when it returns True
the muted frame is done and the normal drawing is skipped. When it returns False
(toggle off, awake, or offroad) nothing was drawn and the view draws as usual.
"""
from __future__ import annotations

import raylib_nb as rl

from openpilot.selfdrive.nap.screen_muting import muted_hud
from openpilot.selfdrive.nap.screen_muting.screen_muting import ScreenMuting, screen_muting
from openpilot.system.ui.lib.application import FontWeight, gui_app

TILE_ROUNDNESS = 0.35
TILE_LINE = 4  # outline thickness, px (scaled)
# draw_text_ex y is the top of the font box; digits sit a little lower than the box top
DIGIT_TOP_FRACTION = 0.12
# average glyph width as a fraction of the font size, only if measuring fails
FALLBACK_CHAR_WIDTH = 0.6


class MutedRoadView:
  def __init__(self, has_alert, scale: float = 1.0, muting: ScreenMuting | None = None):
    """has_alert: callable returning True while an alert is on screen (backlight stays up then)."""
    self._has_alert = has_alert
    self._scale = scale
    self._muting = muting or screen_muting
    self._font_bold = None
    self._font_medium = None
    self._speed_right: float | None = None  # right edge of the bottom-left speed number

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
                             hud_rect.x, hud_rect.y, self._scale, hud_rect.width, hud_rect.height)
    if self._font_bold is None:
      self._font_bold = gui_app.font(FontWeight.BOLD)
      self._font_medium = gui_app.font(FontWeight.MEDIUM)
    self._speed_right = None
    for item in items:
      if isinstance(item, muted_hud.TileItem):
        self._draw_tile(item)
      else:
        self._draw_text(item)

    # Alerts: same renderer, same rect, same sizes and colors as the normal screen.
    self._muting.set_alert_visible(bool(self._has_alert()))
    rl.begin_scissor_mode(int(hud_rect.x), int(hud_rect.y), int(hud_rect.width), int(hud_rect.height))
    alert_renderer.render(hud_rect)
    rl.end_scissor_mode()
    return True

  def _measure(self, font, text: str, size: int):
    try:
      from openpilot.system.ui.lib.text_measure import measure_text_cached
      v = measure_text_cached(font, text, size)
      return float(v.x), float(v.y)
    except Exception:
      return len(text) * size * FALLBACK_CHAR_WIDTH, float(size)

  def _draw_text(self, item) -> None:
    font = self._font_bold if item.bold else self._font_medium
    x, y = item.x, item.y
    if item.anchor == "bottomleft":
      w, h = self._measure(font, item.text, item.size)
      y = item.y - h
      self._speed_right = x + w
    elif item.anchor == "unit":
      if not item.text:
        return
      _w, h = self._measure(font, item.text, item.size)
      if self._speed_right is not None:
        x = self._speed_right + SPEED_UNIT_GAP_PX * self._scale
      y = item.y - h
    rl.draw_text_ex(font, item.text, rl.Vector2(x, y), item.size, 0, rl.Color(*item.color))

  def _draw_tile(self, tile) -> None:
    """Outline-only rounded tile, text centered: the normal gap lock chip, dimmed to silver."""
    font = self._font_bold
    tw, th = self._measure(font, tile.text, tile.size)
    w = max(tile.min_width, tw + tile.pad_x)
    h = tile.height
    box = rl.Rectangle(tile.x, tile.y, w, h)
    rl.draw_rectangle_rounded_lines_ex(box, TILE_ROUNDNESS, 8, max(1.0, TILE_LINE * self._scale), rl.Color(*tile.color))
    tx = tile.x + (w - tw) / 2
    ty = tile.y + (h - th) / 2 + th * DIGIT_TOP_FRACTION
    rl.draw_text_ex(font, tile.text, rl.Vector2(tx, ty), tile.size, 0, rl.Color(*tile.color))


SPEED_UNIT_GAP_PX = muted_hud.SPEED_UNIT_GAP
