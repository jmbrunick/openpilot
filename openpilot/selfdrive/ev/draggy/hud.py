"""Comma on-screen Draggy overlay (comma 3X / tici onroad view).

One small hook in augmented_road_view.py creates this widget, renders it and
asks owns_touch() before toggling the sidebar.

- IDLE, in Drive, fully stopped, EVDraggyEnabled on: translucent "Full Send?" pill
  on the left side. Ignoring it and driving off just hides it; nothing is armed.
- Tap "Full Send?": sends "arm" -> READY. Then ARMING / READY / RUNNING show a
  translucent status card; DONE shows the result card with Run Again / Dismiss.

Placement (comma 3X, 2160x1080, content rect inset by the 30 px border):
  left column x 60..260 holds MAX (y 45..249), the speed-sign plate (y 265..513)
  and its Yes/No/Temp buttons (y 555..911); the optional Radar HUD sits bottom
  left (x 24..1004, y 620..1000); alerts cover the bottom (mid from y ~660,
  small from y ~810) or the full screen. The pill/cards sit at x 290..740,
  vertically centered (y ~420..600), clear of all of those.
A higher-priority prompt (speed-sign Yes/No/Temp, LIMIT popup, any alert) hides
the overlay until it clears.
"""
from __future__ import annotations

import os
import time

import raylib_nb as rl

from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget
from openpilot.selfdrive.ev.draggy import store

# Label of the stopped-in-Drive trigger pill. Change this one constant to relabel.
FULL_SEND_LABEL = "Full Send?"

PILL_LEFT = 290.0      # from content left; left HUD column ends at 260
PILL_W = 450.0
PILL_H = 180.0
CARD_LEFT = 290.0
CARD_W = 760.0
RESULT_W = 900.0
RESULT_H = 360.0
RESULT_TOP = 250.0   # keeps the card bottom (~640) above the Radar HUD / bottom alerts (~650)
BTN_H = 80.0
STATUS_READ_S = 0.1

BG = rl.Color(0, 0, 0, 120)            # translucent: the road camera shows through
BG_BTN = rl.Color(0, 0, 0, 150)
BG_BTN_HOT = rl.Color(40, 120, 70, 190)
LINE = rl.Color(255, 255, 255, 170)
TEXT = rl.Color(255, 255, 255, 235)
TEXT_DIM = rl.Color(220, 220, 220, 210)
GREEN = rl.Color(80, 230, 130, 240)


def _fmt_t(x) -> str:
  return "\u2014" if x is None else f"{float(x):.2f} s"


def _fmt_n(x, unit: str, digits: int = 0) -> str:
  return "\u2014" if x is None else f"{float(x):.{digits}f} {unit}"


def _inside(x, y, r) -> bool:
  return r is not None and r[0] <= x <= r[0] + r[2] and r[1] <= y <= r[1] + r[3]


class DraggyHud(Widget):
  def __init__(self, hud_renderer=None, alert_renderer=None):
    super().__init__()
    self._hud = hud_renderer
    self._alerts = alert_renderer
    self._status: dict | None = None
    self._status_read = 0.0
    self._status_mtime = None
    self._base = store.data_dir()
    self._buttons: dict[str, tuple[float, float, float, float]] = {}
    self._font_bold = None
    self._font_med = None
    self._last_tap = 0.0

  # ── status ──────────────────────────────────────────────────────────
  def _read_status(self) -> None:
    now = time.monotonic()
    if now - self._status_read < STATUS_READ_S:
      return
    self._status_read = now
    try:
      p = store.status_path(self._base)
      m = os.stat(p).st_mtime_ns
      if m != self._status_mtime or self._status is None:
        self._status_mtime = m
        self._status = store.read_status(self._base, now)
      elif self._status is not None:
        self._status = store.read_status(self._base, now)
    except OSError:
      self._status = None

  def _higher_priority_prompt(self) -> bool:
    try:
      if self._hud is not None:
        ss = getattr(self._hud, "_speed_sign_hud", None)
        if ss is not None:
          from openpilot.selfdrive.speedsignd.hud import hud_confirm_visible
          view = getattr(ss, "_view", None)
          if view is not None and hud_confirm_visible(view):
            return True
        lp = getattr(self._hud, "_limit_popup", None)
        if lp is not None and lp.is_open:
          return True
      if self._alerts is not None:
        from openpilot.selfdrive.ui.onroad.alert_renderer import get_alert
        from openpilot.selfdrive.ui.ui_state import ui_state
        if get_alert(ui_state.sm) is not None:
          return True
    except Exception:
      return False
    return False

  def _mode(self) -> str | None:
    st = self._status
    if not st or st.get("stale") or not st.get("enabled", True):
      return None
    state = st.get("state", "idle")
    if state == "idle":
      return "offer" if st.get("offer") else None
    if state in ("arming", "ready", "running", "done"):
      return state
    return None

  # ── layout ──────────────────────────────────────────────────────────
  def _layout_buttons(self, rect) -> None:
    self._buttons = {}
    mode = self._mode()
    if mode is None or self._higher_priority_prompt():
      return
    cy = rect.y + rect.height / 2.0
    if mode == "offer":
      self._buttons["arm"] = (rect.x + PILL_LEFT, cy - PILL_H / 2.0, PILL_W, PILL_H)
    elif mode in ("arming", "ready"):
      self._buttons["cancel"] = (rect.x + CARD_LEFT + CARD_W - 230.0, cy + 10.0, 200.0, 100.0)
    elif mode == "running":
      pass
    elif mode == "done":
      top = rect.y + RESULT_TOP
      bw = (RESULT_W - 3 * 30.0) / 2.0
      by = top + RESULT_H - BTN_H - 16.0
      self._buttons["again"] = (rect.x + CARD_LEFT + 30.0, by, bw, BTN_H)
      self._buttons["dismiss"] = (rect.x + CARD_LEFT + 60.0 + bw, by, bw, BTN_H)

  @property
  def _hit_rect(self) -> rl.Rectangle:
    if not self._buttons:
      return rl.Rectangle(0, 0, 0, 0)
    x0 = min(b[0] for b in self._buttons.values())
    y0 = min(b[1] for b in self._buttons.values())
    x1 = max(b[0] + b[2] for b in self._buttons.values())
    y1 = max(b[1] + b[3] for b in self._buttons.values())
    return rl.Rectangle(x0, y0, x1 - x0, y1 - y0)

  def owns_touch(self, x: float, y: float) -> bool:
    try:
      self._layout_buttons(self._rect)
      return any(_inside(x, y, b) for b in self._buttons.values())
    except Exception:
      return False

  def _handle_mouse_press(self, mouse_pos) -> None:
    now = time.monotonic()
    if now - self._last_tap < 0.4:
      return
    for cmd, b in self._buttons.items():
      if _inside(mouse_pos.x, mouse_pos.y, b):
        self._last_tap = now
        try:
          store.send_command(cmd, self._base, source="comma_ui")
        except Exception:
          pass
        return

  # ── drawing ─────────────────────────────────────────────────────────
  def _fonts(self):
    if self._font_bold is None:
      self._font_bold = gui_app.font(FontWeight.BOLD)
      self._font_med = gui_app.font(FontWeight.MEDIUM)
    return self._font_bold, self._font_med

  def _text(self, text, x, y, size, color=TEXT, bold=True, center_w=None):
    fb, fm = self._fonts()
    font = fb if bold else fm
    if center_w is not None:
      w = measure_text_cached(font, text, size).x
      x = x + (center_w - w) / 2.0
    rl.draw_text_ex(font, text, rl.Vector2(x, y), size, 0, color)

  def _box(self, b, color=BG, hot=False):
    r = rl.Rectangle(*b)
    rl.draw_rectangle_rounded(r, 0.25, 12, BG_BTN_HOT if hot else color)
    rl.draw_rectangle_rounded_lines_ex(r, 0.25, 12, 4, LINE)

  def _render(self, rect) -> None:
    try:
      self._draw(rect)
    except Exception:
      self._buttons = {}

  def _draw(self, rect) -> None:
    self._read_status()
    self._layout_buttons(rect)
    mode = self._mode()
    if mode is None or self._higher_priority_prompt():
      return
    st = self._status or {}
    metric = bool(st.get("metric"))
    mouse = rl.get_mouse_position()
    pressed = self.is_pressed
    cy = rect.y + rect.height / 2.0

    if mode == "offer":
      b = self._buttons.get("arm")
      if b is None:
        return
      hot = pressed and _inside(mouse.x, mouse.y, b)
      self._box(b, hot=hot)
      self._text(FULL_SEND_LABEL, b[0], b[1] + (b[3] - 84) / 2.0 - 6, 84, TEXT, True, b[2])
      return

    if mode in ("arming", "ready"):
      b = (rect.x + CARD_LEFT, cy - 110.0, CARD_W, 220.0)
      self._box(b)
      title = "READY \u2014 Launch!" if mode == "ready" else "Come to a stop to arm"
      self._text(title, b[0] + 30, b[1] + 26, 72, GREEN if mode == "ready" else TEXT)
      self._text("Draggy armed" if mode == "ready" else "Draggy", b[0] + 30, b[1] + 120, 44, TEXT_DIM, False)
      c = self._buttons.get("cancel")
      if c:
        self._box(c, BG_BTN, pressed and _inside(mouse.x, mouse.y, c))
        self._text("Cancel", c[0], c[1] + 26, 46, TEXT, True, c[2])
      return

    if mode == "running":
      b = (rect.x + CARD_LEFT, cy - 150.0, CARD_W, 300.0)
      self._box(b)
      v = float(st.get("speed_ms") or 0.0)
      speed = v * 3.6 if metric else v * 2.23694
      unit = "km/h" if metric else "mph"
      self._text(f"{float(st.get('elapsed_s') or 0.0):.2f} s", b[0] + 30, b[1] + 20, 110, TEXT)
      self._text(f"{speed:.0f} {unit}", b[0] + 30, b[1] + 150, 80, GREEN)
      live = st.get("live") or {}
      lines = []
      if live.get("t_0_40_mph") is not None:
        lines.append("0\u201340: " + _fmt_t(live.get("t_0_40_mph")) if not metric else "0\u201340 mph: " + _fmt_t(live.get("t_0_40_mph")))
      tgt = live.get("t_0_100_kph") if metric else live.get("t_0_60_mph")
      if tgt is not None:
        lines.append(("0\u2013100 km/h: " if metric else "0\u201360: ") + _fmt_t(tgt))
      for i, ln in enumerate(lines):
        self._text(ln, b[0] + 400, b[1] + 160 + i * 60, 46, TEXT_DIM, False)
      return

    if mode == "done":
      res = st.get("result") or {}
      b = (rect.x + CARD_LEFT, rect.y + RESULT_TOP, RESULT_W, RESULT_H)
      self._box(b)
      title = "Draggy \u2014 run aborted" if res.get("aborted") else "Draggy result"
      self._text(title, b[0] + 30, b[1] + 10, 44, TEXT)
      if metric:
        rows = [("0\u2013100 km/h", _fmt_t(res.get("t_0_100_kph"))), ("0\u201340 mph", _fmt_t(res.get("t_0_40_mph")))]
      else:
        rows = [("0\u201340 mph", _fmt_t(res.get("t_0_40_mph"))), ("0\u201360 mph", _fmt_t(res.get("t_0_60_mph")))]
      q = _fmt_t(res.get("t_quarter_mile"))
      if res.get("trap_quarter_mph") is not None:
        q += f"  @ {res['trap_quarter_mph']:.0f} mph"
      e = _fmt_t(res.get("t_eighth_mile"))
      if res.get("trap_eighth_mph") is not None:
        e += f"  @ {res['trap_eighth_mph']:.0f} mph"
      rows += [("1/8 mile", e), ("1/4 mile", q)]
      if res.get("peak_hp") is not None:
        rows.append(("Peak power", f"{res['peak_hp']:.0f} hp / {res['peak_kw']:.0f} kW"))
      else:
        rows.append(("Peak power", "\u2014"))
      g = res.get("avg_grade_pct")
      rows.append(("Avg grade", "\u2014" if g is None else f"{g:+.1f} %"))
      y = b[1] + 56
      for label, val in rows:
        self._text(label, b[0] + 36, y, 33, TEXT_DIM, False)
        self._text(val, b[0] + 300, y, 34, TEXT)
        y += 33
      for cmd, label in (("again", "Run Again"), ("dismiss", "Dismiss")):
        bb = self._buttons.get(cmd)
        if bb:
          self._box(bb, BG_BTN, pressed and _inside(mouse.x, mouse.y, bb))
          self._text(label, bb[0], bb[1] + (bb[3] - 46) / 2.0 - 4, 46, TEXT, True, bb[2])
