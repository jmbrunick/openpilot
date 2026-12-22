"""Icon-only Tesla nav badge on the bottom-left of the 3X onroad view.

A small translucent dark disc with a navigation arrow. Hidden unless tesla_navd
is actively receiving a live destination from the Tesla. Teal while linked,
amber while pre-turn slowing is being applied. No text, no touch handling.
State comes from selfdrive/ev/tesla_nav/nav_hud.py (status file + params, no msgq).
"""
from __future__ import annotations

import math
import time

import raylib_nb as rl

from openpilot.cereal import log

from openpilot.selfdrive.ev.tesla_nav import nav_hud
from openpilot.selfdrive.ui.ui_state import ui_state

_BG = (0, 0, 0, 110)
_TEAL = (45, 212, 191)
_AMBER = (251, 191, 36)


class TeslaNavIcon:
  def __init__(self) -> None:
    self._reader = nav_hud.NavHudStateReader()

  def _turn_slow_active(self) -> bool:
    try:
      if not self._reader.params.get_bool("EVNavTurnSlowEnabled"):
        return False
      sm = ui_state.sm
      if "navInstruction" not in sm.data:
        return False
      nav = sm["navInstruction"]
      mono = sm.logMonoTime.get("navInstruction", 0)
      age = (time.monotonic_ns() - mono) * 1e-9 if mono else 1e9
      return nav_hud.turn_slow_active_from_nav(
        enabled=True,
        valid=bool(sm.valid.get("navInstruction", False)) and bool(sm.alive.get("navInstruction", True)),
        maneuver_type=str(nav.maneuverType or ""),
        maneuver_modifier=str(nav.maneuverModifier or ""),
        maneuver_distance_m=float(nav.maneuverDistance or 0.0),
        age_s=age,
      )
    except Exception:
      return False

  def render(self, rect: rl.Rectangle, *, dm_icon_visible: bool) -> None:
    try:
      state = self._reader.read(turn_slow_active=False)
      if state == nav_hud.HIDDEN:
        return
      if self._turn_slow_active():
        state = nav_hud.SLOWING
      alert_active = False
      try:
        alert_active = ui_state.sm["selfdriveState"].alertSize != log.AlertSize.none
      except Exception:
        pass
      is_rhd = False
      try:
        is_rhd = bool(ui_state.sm["driverMonitoringState"].isRHD)
      except Exception:
        pass
      box = nav_hud.nav_icon_rect(
        (rect.x, rect.y, rect.width, rect.height),
        radar_hud=bool(getattr(ui_state, "radar_hud", False)),
        dm_icon_visible=dm_icon_visible,
        alert_active=alert_active,
        is_rhd=is_rhd,
      )
      if box is None:
        return
      self._draw(box, state)
    except Exception:
      return

  @staticmethod
  def _draw(box, state: str) -> None:
    x, y, w, h = box
    cx, cy, r = x + w / 2.0, y + h / 2.0, w / 2.0
    dim = 1.0
    rgb = _AMBER if state == nav_hud.SLOWING else _TEAL
    rl.draw_circle(int(cx), int(cy), r, rl.Color(*_BG))
    rl.draw_ring(rl.Vector2(cx, cy), r - 4.0, r - 1.5, 0, 360, 36, rl.Color(rgb[0], rgb[1], rgb[2], int(150 * dim)))
    # Navigation arrow (paper-plane dart) pointing up-right, drawn as two triangles.
    a = math.radians(-45.0)
    cos_a, sin_a = math.cos(a), math.sin(a)

    def pt(px: float, py: float) -> rl.Vector2:
      s = r * 0.62
      px, py = px * s, py * s
      return rl.Vector2(cx + px * cos_a - py * sin_a, cy + px * sin_a + py * cos_a)

    col = rl.Color(rgb[0], rgb[1], rgb[2], int(225 * dim))
    tip, left, notch, right = pt(0.0, -1.0), pt(-0.85, 0.85), pt(0.0, 0.45), pt(0.85, 0.85)
    rl.draw_triangle_fan([tip, left, notch, right], 4, col)
