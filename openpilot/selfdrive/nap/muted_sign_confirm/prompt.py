"""Muted-screen speed-sign approval prompt: one large centered Confirm button (param NAPMutedSignConfirm, default 1).

While the screen is muted (nap/screen_muting) and a speed-sign Yes/No prompt is open, the muted view draws a
centered "SIGN 50 - is this accurate?" plate and one large Confirm button. Confirm does exactly what Yes does on the
normal prompt: it goes through the same answer_prompt(seq, yes=True) the normal HUD Yes uses (logs the Yes in
feedback.jsonl and hands the mph to mapd as a saved sign override). There are no No / Temp buttons here; the normal
unmuted screen keeps its full Yes/No/Temp prompt unchanged.

- Unanswered: speedsignd's 20 s timeout clears the prompt, so this one disappears with no action, as today.
- A tap on Confirm is only a Confirm: it does not wake the muted screen and nothing underneath gets it.
- Taps elsewhere behave as today (wake the screen).
- An alert on screen hides the prompt and Confirm; the alert has priority.
- Colors follow the #444 muted-icon brightness (brighten_color), so it is dim at night and brighter in daylight.
  The backlight logic is untouched.

Pure logic lives here (no raylib); muted_view.py does the drawing with the render helpers below.
"""
from __future__ import annotations

import time

PARAM = "NAPMutedSignConfirm"
PARAM_PERIOD_S = 5.0

# Layout at 1.0 scale (comma 3X 2160x1080). Comma four passes a smaller scale.
PLATE_W, PLATE_H = 560, 300
BUTTON_W, BUTTON_H = 760, 260
GAP = 40
PLATE_LABEL_SIZE = 44
PLATE_DIGIT_SIZE = 190
BUTTON_FONT = 110


def _in(x, y, r) -> bool:
  rx, ry, rw, rh = r
  return rw > 0 and rh > 0 and rx <= x <= rx + rw and ry <= y <= ry + rh


def layout(cx: float, cy: float, scale: float = 1.0) -> tuple[tuple, tuple]:
  """(plate rect, Confirm button rect) as (x, y, w, h), stacked and centered on (cx, cy)."""
  pw, ph = PLATE_W * scale, PLATE_H * scale
  bw, bh = BUTTON_W * scale, BUTTON_H * scale
  gap = GAP * scale
  total = ph + gap + bh
  top = cy - total / 2
  plate = (cx - pw / 2, top, pw, ph)
  button = (cx - bw / 2, top + ph + gap, bw, bh)
  return plate, button


class MutedSignConfirm:
  def __init__(self, params=None, clock=time.monotonic, answer=None, mouse_events=None, param_source=None) -> None:
    self._params = params
    self._clock = clock
    self._answer = answer          # callable(seq, snapshot) -> bool; default: the normal HUD Yes path
    self.enabled = True            # default 1
    self._mouse_events = mouse_events   # test hook; default gui_app.mouse_events
    self._local_gate = None
    self._param_source = param_source   # object holding a `.params` already opened (the muted view's ScreenMuting)
    self._param_t = -1e9
    self.visible = False
    self.button: tuple = (0.0, 0.0, 0.0, 0.0)
    self.plate: tuple = (0.0, 0.0, 0.0, 0.0)
    self.seq = 0
    self.mph = 0
    self._snapshot: dict | None = None
    self._answered_seq: int | None = None
    self._shown_last = False       # Confirm was drawn in the previous muted frame
    self._finger_down = False
    self._down_on_confirm = False
    self._swallow_release = False

  # ---- params
  def refresh(self, now: float | None = None) -> None:
    now = self._clock() if now is None else now
    if now - self._param_t < PARAM_PERIOD_S:
      return
    self._param_t = now
    try:
      if self._params is None and self._param_source is not None:
        self._params = getattr(self._param_source, "_params", None)
      if self._params is None:
        from openpilot.common.params import Params
        self._params = Params()
      v = self._params.get(PARAM)
      self.enabled = True if v is None or v in (b"", "") else bool(self._params.get_bool(PARAM))
    except Exception:
      self.enabled = True

  # ---- prompt state (same source and gate as the normal HUD prompt)
  def _read_prompt(self, ui_state) -> tuple[int, int, dict | None]:
    """(mph, seq, snapshot) of the open speed-sign Yes/No prompt, or (0, 0, None).

    Same source as the normal HUD prompt: liveSpeedSignNAP proposed* fields, parsed with the pure helpers in
    speedsignd/hud.py, then filtered by the normal HUD's AnswerGate (so a prompt answered on either screen is
    hidden on both). It does not call sync_hud_prompt: while muted the normal HUD is not drawn, and publishing
    "hidden" could clear the open prompt.
    """
    try:
      from openpilot.selfdrive.speedsignd.hud import apply_runtime_plate, hud_confirm_visible, live_sign_from_event
      from openpilot.selfdrive.speedsignd.install import runtime_missing
      # Same switch as the normal HUD (logger_enabled): the prompt only exists when the speed sign logger is on.
      if not bool(getattr(ui_state, "speed_sign_log", False)):
        return 0, 0, None
      sm = ui_state.sm
      try:
        d = sm["liveSpeedSignNAP"]
        msg_valid = bool(sm.valid["liveSpeedSignNAP"])
      except Exception:
        return 0, 0, None
      view = apply_runtime_plate(live_sign_from_event(True, d, msg_valid), runtime_missing=runtime_missing())
      view = self._gate().filter(view, self._clock())
      if not (view.proposal_mode and hud_confirm_visible(view)):
        return 0, 0, None
      seq = int(view.proposed_seq)
      pm = int(view.proposed_mph)
      snap = {"id": seq, "mph": pm, "way_id": int(view.proposed_way_id), "heading": float(view.proposed_heading)}
      return pm, seq, snap
    except Exception:
      return 0, 0, None

  def _gate(self):
    """The normal HUD's AnswerGate when the HUD module is loaded (always on the device); else a local one."""
    import sys
    hud = sys.modules.get("openpilot.selfdrive.ui.onroad.speed_sign_hud")
    if hud is not None and hasattr(hud, "_GATE"):
      return hud._GATE
    if self._local_gate is None:
      from openpilot.selfdrive.speedsignd.hud import AnswerGate
      self._local_gate = AnswerGate()
    return self._local_gate

  def update(self, ui_state, rect, alert_visible: bool, scale: float = 1.0, prompt=None) -> bool:
    """Decide whether the muted prompt is drawn this frame. Returns visible."""
    self.refresh()
    self.visible = False
    if not self.enabled or alert_visible:
      return False
    mph, seq, snap = prompt if prompt is not None else self._read_prompt(ui_state)
    if mph <= 0 or seq == self._answered_seq:
      return False
    self.mph, self.seq, self._snapshot = mph, seq, snap
    cx = rect.x + rect.width / 2
    cy = rect.y + rect.height / 2
    self.plate, self.button = layout(cx, cy, scale)
    self.visible = True
    return True

  def hit_confirm(self, x: float, y: float) -> bool:
    return self.visible and _in(x, y, self.button)

  def _scan_pointer(self) -> None:
    """Track slot-0 finger down/up from this frame's mouse events, and where the finger went down.

    The road views call the muted view's on_tap() without a position and at different times (press on the 3X,
    press and finger-up on comma four), so the position comes from gui_app.mouse_events. A finger that went
    down on the Confirm drawn in the previous muted frame is a Confirm until that finger lifts.
    """
    self._press_in_frame = False
    self._press_on_confirm = False
    for ev in self._events():
      if getattr(ev, "slot", 0) != 0:
        continue
      if ev.left_pressed:
        self._press_in_frame = True
        self._finger_down = True
        on_btn = self._shown_last and self.hit_confirm(ev.pos.x, ev.pos.y)
        self._down_on_confirm = on_btn
        self._press_on_confirm = on_btn
        if self._down_on_confirm:
          self._swallow_release = True
      elif ev.left_released:
        self._finger_down = False
        self._down_on_confirm = False
        self._release_in_frame = True

  def _events(self):
    try:
      if self._mouse_events is not None:
        return list(self._mouse_events())
      from openpilot.system.ui.lib.application import gui_app
      return list(gui_app.mouse_events)
    except Exception:
      return []

  def on_tap(self) -> bool:
    """Muted-view tap. True = this tap is a Confirm: answered as Yes (once), swallow it (no wake, nothing else)."""
    self._scan_pointer()
    if not (self._press_in_frame and self._press_on_confirm):
      return False   # no press this frame, or it went down outside the drawn Confirm
    if self._answered_seq != int(self.seq):
      self._answer_confirm()
    return True

  def _answer_confirm(self) -> None:
    seq = int(self.seq)
    self._answered_seq = seq
    self.visible = False
    snap = dict(self._snapshot or {"id": seq, "mph": int(self.mph)})
    mph = int(self.mph)
    try:
      gate = self._gate()
      gate.answer(mph, True, self._clock())
      gate.answer_seq(seq)
    except Exception:
      pass
    if self._answer is not None:
      self._answer(seq, snap)
    else:
      import threading
      threading.Thread(target=self._send_yes, args=(seq, snap), daemon=True, name="muted-sign-confirm").start()

  def _send_yes(seq: int, snap: dict) -> None:
    # Same entry as the normal HUD Yes with a prompt seq (speedsignd/mcu_prompt.answer_prompt).
    try:
      from openpilot.selfdrive.speedsignd.mcu_prompt import answer_prompt
      answer_prompt(int(seq), True, snapshot=snap)
    except Exception:
      pass

  def consume_release(self) -> bool:
    """View acting on finger-up (comma four): True when the release belongs to a Confirm press."""
    self._release_in_frame = False
    self._scan_pointer()
    s = self._swallow_release
    if self._release_in_frame and not self._finger_down:
      self._swallow_release = False
    return s


# Colors (RGBA) before the #444 muted-icon brightness gain.
PLATE_FILL = (14, 16, 20, 255)
PLATE_LINE = (150, 154, 160, 255)
PLATE_TEXT = (170, 174, 180, 255)
BUTTON_FILL = (24, 78, 44, 255)
BUTTON_LINE = (90, 200, 120, 255)
BUTTON_TEXT = (225, 230, 226, 255)


def draw(controller: MutedSignConfirm, view, scale: float = 1.0) -> None:
  """Draw the plate and the single large Confirm button. Called only from muted_view while visible."""
  import raylib_nb as rl
  from openpilot.selfdrive.nap.muted_icon_brightness.brightness import muted_icon_brightness
  from openpilot.system.ui.lib.application import FontWeight, gui_app

  def c(col):
    return rl.Color(*muted_icon_brightness.brighten_color(col))

  def centered(font, text, box, size, col, dy=0.0):
    tw, th = view._measure(font, text, size)
    x = box[0] + (box[2] - tw) / 2
    y = box[1] + (box[3] - th) / 2 + dy
    rl.draw_text_ex(font, text, rl.Vector2(x, y), size, 0, c(col))

  bold = gui_app.font(FontWeight.BOLD)
  label = gui_app.font(FontWeight.SEMI_BOLD)
  px, py, pw, ph = controller.plate
  plate = rl.Rectangle(px, py, pw, ph)
  rl.draw_rectangle_rounded(plate, 0.18, 8, c(PLATE_FILL))
  rl.draw_rectangle_rounded_lines_ex(plate, 0.18, 8, max(1.0, 4 * scale), c(PLATE_LINE))
  centered(label, "SIGN", (px, py + 14 * scale, pw, PLATE_LABEL_SIZE * scale * 1.3), int(PLATE_LABEL_SIZE * scale), PLATE_TEXT)
  centered(bold, str(int(controller.mph)), (px, py + ph * 0.30, pw, ph * 0.66), int(PLATE_DIGIT_SIZE * scale), BUTTON_TEXT)

  bx, by, bw, bh = controller.button
  button = rl.Rectangle(bx, by, bw, bh)
  rl.draw_rectangle_rounded(button, 0.25, 10, c(BUTTON_FILL))
  rl.draw_rectangle_rounded_lines_ex(button, 0.25, 10, max(1.0, 6 * scale), c(BUTTON_LINE))
  centered(bold, "CONFIRM", controller.button, int(BUTTON_FONT * scale), BUTTON_TEXT)
