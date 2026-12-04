"""mici overlay: Force Offroad + Cone line log.

Opened by a triple-tap on the Settings **nap** button. Tap outside the
card to dismiss. Not shown on Driving Mannerisms or the main NAP list.
"""
import raylib_nb as rl

from openpilot.common.params import Params
from openpilot.selfdrive.ui.layouts.settings.nap_content import (
  NAP_CONE_LINE_LOG,
  NAP_FORCE_OFFROAD,
)
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.hardware.nap_force_offroad import apply_force_offroad_toggle
from openpilot.system.ui.lib.application import MousePos
from openpilot.system.ui.widgets import Widget
from openpilot.selfdrive.ui.mici.widgets.button import BigParamControl

DIM = rl.Color(0, 0, 0, 160)
CARD_BG = rl.Color(40, 40, 40, 255)
CARD_PAD = 16


class HiddenTogglesOverlayMici(Widget):
  """Thin full-screen overlay with the hidden NAP toggles."""

  def __init__(self):
    super().__init__()
    self._params = Params()
    self._card_rect = rl.Rectangle(0, 0, 0, 0)

    # Must stay enabled while onroad — that is the point of Force Offroad.
    self._offroad = BigParamControl("force offroad", NAP_FORCE_OFFROAD,
                                    toggle_callback=self._on_force_offroad)
    self._offroad.set_value("WARNING: stops OP — drive manually")

    self._cone_log = BigParamControl("cone line log", NAP_CONE_LINE_LOG)
    self._cone_log.set_value("On — log cones only, does not steer")

  def _on_force_offroad(self, state):
    apply_force_offroad_toggle(self._params, bool(state), started=bool(ui_state.started))

  def show_event(self):
    super().show_event()
    self._offroad.refresh()
    self._cone_log.refresh()

  def _layout(self):
    w2, h2 = self._offroad.rect.width, self._offroad.rect.height
    w4, h4 = self._cone_log.rect.width, self._cone_log.rect.height
    inner_w = max(w2, w4)
    inner_h = h2 + h4 + CARD_PAD
    card_w = inner_w + 2 * CARD_PAD
    card_h = inner_h + 2 * CARD_PAD
    # Left-biased card so it reads as a side panel, not a full page.
    x = self._rect.x + max(20, (self._rect.width - card_w) * 0.12)
    y = self._rect.y + max(20, (self._rect.height - card_h) / 2)
    self._card_rect = rl.Rectangle(x, y, card_w, card_h)

  def _handle_mouse_release(self, mouse_pos: MousePos) -> None:
    if not rl.check_collision_point_rec(rl.Vector2(mouse_pos.x, mouse_pos.y), self._card_rect):
      self.dismiss()

  def _render(self, _):
    rl.draw_rectangle_rec(self._rect, DIM)
    rl.draw_rectangle_rounded(self._card_rect, 0.12, 10, CARD_BG)

    x = self._card_rect.x + CARD_PAD
    y = self._card_rect.y + CARD_PAD
    self._offroad.render(rl.Rectangle(x, y, self._offroad.rect.width, self._offroad.rect.height))
    y += self._offroad.rect.height + CARD_PAD
    self._cone_log.render(rl.Rectangle(x, y, self._cone_log.rect.width, self._cone_log.rect.height))
    self._offroad.refresh()
