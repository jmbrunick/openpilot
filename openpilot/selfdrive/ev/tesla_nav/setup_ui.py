"""Comma 3X Tesla Nav Sync onboarding UI: first-run Yes/No prompt and QR setup screen."""
from __future__ import annotations

import raylib_nb as rl

from openpilot.common.params import Params
from openpilot.common.qrcode import make_texture
from openpilot.common.swaglog import cloudlog
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.lib.wrap_text import wrap_text
from openpilot.system.ui.widgets import DialogResult, Widget
from openpilot.system.ui.widgets.button import Button, ButtonStyle
from openpilot.system.ui.widgets.confirm_dialog import ConfirmDialog
from openpilot.selfdrive.ev.tesla_nav import setup_flow as flow

_DIM = rl.Color(0, 0, 0, 180)
_CARD = rl.Color(27, 27, 27, 255)
_TEXT = rl.Color(225, 225, 225, 255)
_MUTED = rl.Color(170, 170, 170, 255)
_OK = rl.Color(134, 239, 172, 255)
_WARN = rl.Color(253, 186, 116, 255)


class TeslaNavSetupDialog(Widget):
  """QR code + URL for the nap_dash Tesla Nav tab, with I've Finished Setup / Cancel."""

  def __init__(self, params=None, on_close=None, port=None):
    super().__init__()
    self._params = params if params is not None else Params()
    self._on_close = on_close
    self._url = flow.setup_url(port=port if port is not None else flow.detect_dash_port())
    self._qr = None
    try:
      self._qr = make_texture(self._url)
    except Exception:
      cloudlog.exception("tesla_nav setup QR generation failed")
    self._status = ""
    self._status_ok = False
    self._done_btn = Button("I've Finished Setup", self._on_done, button_style=ButtonStyle.PRIMARY, font_size=54)
    self._cancel_btn = Button("Cancel", self._on_cancel, font_size=54)

  def _close(self) -> None:
    gui_app.pop_widget()
    if self._on_close is not None:
      try:
        self._on_close()
      except Exception:
        cloudlog.exception("tesla_nav setup close callback failed")

  def _on_done(self) -> None:
    if flow.finish_setup(self._params):
      self._close()
      gui_app.push_widget(ConfirmDialog(flow.FINISHED_TEXT, "OK", cancel_text=""))
    else:
      self._status = flow.NOT_FINISHED_HINT
      self._status_ok = False

  def _on_cancel(self) -> None:
    flow.cancel_setup(self._params)
    self._close()

  def _render(self, rect: rl.Rectangle):
    rl.draw_rectangle_rec(rect, _DIM)
    outer = 50
    card = rl.Rectangle(rect.x + outer, rect.y + outer, rect.width - 2 * outer, rect.height - 2 * outer)
    rl.draw_rectangle_rounded(card, 0.03, 12, _CARD)

    margin = 50
    btn_h = 150
    btn_y = card.y + card.height - btn_h - margin
    content_h = btn_y - card.y - margin

    # QR on the right, URL directly underneath it.
    qr_size = min(card.width * 0.36, content_h - 70)
    qr_x = card.x + card.width - margin - qr_size
    qr_y = card.y + margin + max(0.0, (content_h - 70 - qr_size) / 2)
    qr_rect = rl.Rectangle(qr_x, qr_y, qr_size, qr_size)
    rl.draw_rectangle_rec(rl.Rectangle(qr_x - 12, qr_y - 12, qr_size + 24, qr_size + 24), rl.WHITE)
    if self._qr is not None and self._qr.id != 0:
      src = rl.Rectangle(0, 0, self._qr.width, self._qr.height)
      rl.draw_texture_pro(self._qr, src, qr_rect, rl.Vector2(0, 0), 0, rl.WHITE)
    url_font = gui_app.font(FontWeight.BOLD)
    url_size = measure_fit(url_font, self._url, qr_size + 24, 40, 24)
    url_w = measure_text_cached(url_font, self._url, url_size).x
    rl.draw_text_ex(url_font, self._url, rl.Vector2(qr_x + qr_size / 2 - url_w / 2, qr_y + qr_size + 26),
                    url_size, 0, _TEXT)

    # Text on the left.
    left_w = int(qr_x - card.x - 2 * margin - 30)
    title_font = gui_app.font(FontWeight.BOLD)
    body_font = gui_app.font(FontWeight.NORMAL)
    y = card.y + margin + 10
    rl.draw_text_ex(title_font, flow.QR_TITLE, rl.Vector2(card.x + margin, y), 70, 0, _TEXT)
    y += 110
    lines = wrap_text(body_font, flow.QR_INSTRUCTIONS, 42, left_w)
    rl.draw_text_ex(body_font, "\n".join(lines), rl.Vector2(card.x + margin, y), 42, 0, _MUTED)
    y += len(lines) * 52 + 30
    if self._status:
      hint = wrap_text(body_font, self._status, 40, left_w)
      rl.draw_text_ex(body_font, "\n".join(hint), rl.Vector2(card.x + margin, y), 40, 0,
                      _OK if self._status_ok else _WARN)

    btn_w = (card.width - 3 * margin) / 2
    self._cancel_btn.render(rl.Rectangle(card.x + margin, btn_y, btn_w, btn_h))
    self._done_btn.render(rl.Rectangle(card.x + 2 * margin + btn_w, btn_y, btn_w, btn_h))

  def __del__(self):
    try:
      if self._qr is not None and self._qr.id != 0:
        rl.unload_texture(self._qr)
    except Exception:
      pass


def measure_fit(font, text: str, max_w: float, start: int, minimum: int) -> int:
  size = start
  while size > minimum and measure_text_cached(font, text, size).x > max_w:
    size -= 2
  return size


def show_setup_dialog(params=None, on_close=None) -> TeslaNavSetupDialog:
  dlg = TeslaNavSetupDialog(params=params, on_close=on_close, port=flow.detect_dash_port())
  gui_app.push_widget(dlg)
  return dlg


_first_run_open = False


def maybe_show_first_run_prompt(params=None, started: bool | None = None) -> bool:
  """MainLayout tick: one-time offroad 'Set up Tesla Nav Sync?' prompt."""
  global _first_run_open
  if _first_run_open:
    return False
  params = params if params is not None else Params()
  if started is None:
    from openpilot.selfdrive.ui.ui_state import ui_state
    started = bool(ui_state.started)
  if not flow.should_show_first_run_prompt(params, started=bool(started)):
    return False

  def on_result(result: DialogResult) -> None:
    global _first_run_open
    _first_run_open = False
    if flow.answer_first_run_prompt(params, result == DialogResult.CONFIRM):
      show_setup_dialog(params)

  _first_run_open = True
  gui_app.push_widget(ConfirmDialog(flow.FIRST_RUN_TEXT, "Yes", cancel_text="No", callback=on_result))
  return True
