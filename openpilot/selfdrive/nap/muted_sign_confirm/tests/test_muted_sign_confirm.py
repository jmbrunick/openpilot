"""Muted-screen speed-sign Confirm (param NAPMutedSignConfirm, default 1).

The muted screen shows the open speed-sign prompt centered with ONE large Confirm button (Confirm = Yes).
No No / Temp buttons there. Unanswered: speedsignd's 20 s timeout closes the prompt, so it disappears with no action.
"""
from __future__ import annotations

import pytest

import os
import re
from dataclasses import dataclass
from types import SimpleNamespace

from openpilot.selfdrive.nap.muted_sign_confirm import prompt as P
from openpilot.selfdrive.nap.screen_muting.tests import fake_rl

HERE = os.path.dirname(__file__)
NAP = os.path.dirname(os.path.dirname(HERE))
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(NAP)))


@dataclass
class Ev:
  x: float
  y: float
  left_pressed: bool = False
  left_released: bool = False
  slot: int = 0

  @property
  def pos(self):
    return SimpleNamespace(x=self.x, y=self.y)


class Clock:
  def __init__(self):
    self.t = 100.0

  def __call__(self):
    return self.t


class Params:
  def __init__(self, values=None):
    self.v = dict(values or {})

  def get(self, k):
    return self.v.get(k)

  def get_bool(self, k):
    return self.v.get(k) in (b"1", "1", True)


FULL = (0.0, 0.0, 2160.0, 1080.0)
RECT = SimpleNamespace(x=0.0, y=0.0, width=2160.0, height=1080.0)
PROMPT = (50, 7, {"id": 7, "mph": 50, "way_id": 123, "heading": 90.0})


def make(params=None, events=None):
  answers = []
  ev = events if events is not None else []
  c = P.MutedSignConfirm(params=params or Params(), clock=Clock(), answer=lambda s, snap: answers.append((s, snap)),
                         mouse_events=lambda: ev)
  c._hud = SimpleNamespace(_GATE=SimpleNamespace(answer=lambda *a: None, answer_seq=lambda *a: None))
  return c, answers, ev


def center(r):
  return r[0] + r[2] / 2, r[1] + r[3] / 2


def show(c, prompt=PROMPT, alert=False):
  c._shown_last = c.visible
  return c.update(None, RECT, alert, prompt=prompt)


# ---- layout / content
def test_centered_and_single_button_below_plate():
  plate, button = P.layout(1080, 540)
  assert abs((plate[0] + plate[2] / 2) - 1080) < 1e-6 and abs((button[0] + button[2] / 2) - 1080) < 1e-6
  assert abs(((plate[1] + button[1] + button[3]) / 2) - 540) < 1e-6
  assert button[1] >= plate[1] + plate[3]
  assert button[2] >= 700 and button[3] >= 240   # large


def test_draws_only_confirm_no_no_or_temp():
  rec, _module, saved = fake_rl.install()
  try:
    app = __import__("sys").modules["openpilot.system.ui.lib.application"]
    app.FontWeight.SEMI_BOLD = "semibold"
    if not hasattr(rec, "draw_rectangle_rounded"):
      rec.draw_rectangle_rounded = lambda *a: rec.calls.append(("rounded_fill", a))
    c, _, _ = make()
    show(c)
    import importlib
    pp = importlib.import_module("openpilot.selfdrive.nap.muted_sign_confirm.prompt")
    pp.draw(c, SimpleNamespace(_measure=lambda f, t, s: (len(t) * s * 0.55, float(s))))
    texts = rec.texts()
    assert "CONFIRM" in texts and "50" in texts
    assert not any(t.strip().upper() in ("NO", "TEMP", "YES") for t in texts)
  finally:
    fake_rl.uninstall(saved)


# ---- Confirm = Yes
def test_confirm_tap_answers_yes_once_with_read_time_snapshot():
  c, answers, ev = make()
  show(c)                      # frame 1: drawn
  show(c)                      # frame 2
  x, y = center(c.button)
  ev[:] = [Ev(x, y, left_pressed=True)]
  assert c.on_tap() is True
  assert answers == [(7, PROMPT[2])]
  assert c.visible is False    # hidden at once
  ev[:] = []
  assert c.on_tap() is False   # no repeat from a stale finger state
  show(c)
  assert c.visible is False    # same prompt seq stays hidden after Confirm


def test_confirm_release_swallowed_for_finger_up_views():
  c, _answers, ev = make()
  show(c)
  show(c)
  x, y = center(c.button)
  ev[:] = [Ev(x, y, left_pressed=True)]
  assert c.on_tap() is True
  ev[:] = []
  assert c.consume_release() is True      # still held: the finger-up has not come
  ev[:] = [Ev(x, y, left_released=True)]
  assert c.consume_release() is True      # the release of the Confirm press does nothing else
  ev[:] = []
  assert c.consume_release() is False


def test_tap_outside_confirm_is_not_confirm():
  c, answers, ev = make()
  show(c)
  show(c)
  ev[:] = [Ev(100, 100, left_pressed=True)]   # corner: behaves as today (tap-to-wake)
  assert c.on_tap() is False
  assert answers == []
  assert c.consume_release() is False


def test_tap_on_plate_is_not_confirm():
  c, answers, ev = make()
  show(c)
  show(c)
  x, y = center(c.plate)
  ev[:] = [Ev(x, y, left_pressed=True)]
  assert c.on_tap() is False
  assert answers == []


def test_first_frame_press_before_drawn_is_not_confirm():
  c, answers, ev = make()
  show(c)        # first muted frame: nothing was drawn before the press could be aimed
  x, y = center(c.button)
  ev[:] = [Ev(x, y, left_pressed=True)]
  assert c.on_tap() is False
  assert answers == []


# ---- timeout / alert / param
def test_unanswered_timeout_just_hides_with_no_action():
  c, answers, _ = make()
  show(c)
  show(c, prompt=(0, 0, None))   # speedsignd cleared the prompt after 20 s
  assert c.visible is False
  assert answers == []


def test_alert_hides_prompt_and_confirm():
  c, answers, ev = make()
  show(c)
  show(c, alert=True)
  assert c.visible is False
  show(c)
  x, y = center(c.button)
  ev[:] = [Ev(x, y, left_pressed=True)]
  assert c.on_tap() is False     # the button was not on screen last frame
  assert answers == []


def test_param_off_restores_todays_behavior():
  c, answers, ev = make(params=Params({P.PARAM: b"0"}))
  assert show(c) is False
  show(c)
  x, y = center(c.button)
  ev[:] = [Ev(x, y, left_pressed=True)]
  assert c.on_tap() is False
  assert answers == []


def test_param_default_on_and_missing_is_on():
  c, _, _ = make(params=Params())
  show(c)
  assert c.enabled is True
  c2, _, _ = make(params=Params({P.PARAM: b"1"}))
  show(c2)
  assert c2.enabled is True
  keys = open(os.path.join(ROOT, "openpilot/common/nap_params_keys.h")).read()
  assert re.search(r'\{"NAPMutedSignConfirm", \{PERSISTENT, BOOL, "1"\}\}', keys)


def test_new_prompt_after_confirm_shows_again():
  c, _answers, ev = make()
  show(c)
  show(c)
  x, y = center(c.button)
  ev[:] = [Ev(x, y, left_pressed=True)]
  c.on_tap()
  ev[:] = []
  show(c, prompt=(45, 8, {"id": 8, "mph": 45, "way_id": 5, "heading": 1.0}))
  assert c.visible is True and c.mph == 45


def test_hook_is_only_in_muted_view():
  src = open(os.path.join(NAP, "screen_muting/muted_view.py")).read()
  assert "muted_sign_confirm" in src
  for rel in ("openpilot/selfdrive/ui/onroad/augmented_road_view.py",
              "openpilot/selfdrive/ui/mici/onroad/augmented_road_view.py",
              "openpilot/selfdrive/ui/onroad/speed_sign_hud.py"):
    assert "muted_sign_confirm" not in open(os.path.join(ROOT, rel)).read()


def test_normal_prompt_still_has_yes_no_temp():
  src = open(os.path.join(ROOT, "openpilot/selfdrive/ui/onroad/speed_sign_hud.py")).read()
  assert "self._temp" in src and "self._no" in src and "self._yes" in src


# ---- through muted_view (fake raylib)
@pytest.fixture
def mview():
  rec, module, saved = fake_rl.install()
  try:
    if not hasattr(rec, "draw_rectangle_rounded"):
      rec.draw_rectangle_rounded = lambda *a: rec.calls.append(("rounded_fill", a))
    from openpilot.selfdrive.nap.screen_muting.tests.test_screen_muting import Clock as MClock
    from openpilot.selfdrive.nap.screen_muting.tests.test_screen_muting import FakeParams
    from openpilot.selfdrive.nap.screen_muting.screen_muting import ScreenMuting
    muting = ScreenMuting(params=FakeParams(True), clock=MClock())
    shown = {"alert": False}
    mv = module.MutedRoadView(lambda: shown["alert"], muting=muting)
    sc = mv._sign_confirm
    answers, events = [], []
    sc._params = Params()
    sc._param_t = -1e9
    sc._answer = lambda s, snap: answers.append((s, snap))
    sc._mouse_events = lambda: events
    sc._hud = SimpleNamespace(_GATE=SimpleNamespace(answer=lambda *a: None, answer_seq=lambda *a: None))
    sc._read_prompt = lambda ui: PROMPT
    yield SimpleNamespace(rec=rec, mv=mv, sc=sc, muting=muting, shown=shown, answers=answers, events=events)
  finally:
    fake_rl.uninstall(saved)


from openpilot.selfdrive.nap.screen_muting.tests.test_screen_muting import fake_ui as _fake_ui
UI = _fake_ui(limit=24.5872)


def _hud_rect():
  return fake_rl.Rectangle(20, 20, 2120, 1040)


def test_muted_view_draws_confirm_prompt_centered(mview):
  FULLR = fake_rl.Rectangle(0, 0, 2160, 1080)
  assert mview.mv.render(FULLR, _hud_rect(), FakeAlert(mview.rec), UI) is True
  assert "CONFIRM" in mview.rec.texts()
  assert not any(t.strip().upper() in ("NO", "TEMP", "YES") for t in mview.rec.texts())
  px, _py, pw, _ph = mview.sc.plate
  bx, _by, bw, _bh = mview.sc.button
  assert abs((px + pw / 2) - 1080) < 1 and abs((bx + bw / 2) - 1080) < 1


def FakeAlert(rec):
  from openpilot.selfdrive.nap.screen_muting.tests.test_screen_muting import FakeAlertRenderer
  return FakeAlertRenderer(rec)


def test_muted_view_confirm_press_answers_yes_and_does_not_wake(mview):
  FULLR = fake_rl.Rectangle(0, 0, 2160, 1080)
  for _ in range(2):
    mview.mv.render(FULLR, _hud_rect(), FakeAlert(mview.rec), UI)
  assert mview.muting.is_muted() is True
  x, y = center(mview.sc.button)
  mview.events[:] = [Ev(x, y, left_pressed=True)]
  assert mview.mv.on_tap(UI) is True          # swallowed
  assert mview.answers == [(7, PROMPT[2])]
  assert mview.muting.is_muted() is True      # screen stayed muted: not a wake tap
  mview.events[:] = [Ev(x, y, left_released=True)]
  assert mview.mv.consume_release() is True


def test_muted_view_tap_elsewhere_wakes_as_today(mview):
  FULLR = fake_rl.Rectangle(0, 0, 2160, 1080)
  for _ in range(2):
    mview.mv.render(FULLR, _hud_rect(), FakeAlert(mview.rec), UI)
  mview.events[:] = [Ev(150, 900, left_pressed=True)]
  assert mview.mv.on_tap(UI) is True          # wake tap, consumed as today
  assert mview.answers == []
  assert mview.muting.is_muted() is False     # woke


def test_muted_view_alert_priority(mview):
  FULLR = fake_rl.Rectangle(0, 0, 2160, 1080)
  mview.shown["alert"] = True
  for _ in range(2):
    mview.mv.render(FULLR, _hud_rect(), FakeAlert(mview.rec), UI)
  assert "CONFIRM" not in mview.rec.texts()
  x, y = center(P.layout(1080, 540)[1])
  mview.events[:] = [Ev(x, y, left_pressed=True)]
  mview.mv.on_tap(UI)
  assert mview.answers == []


def test_muted_view_param_off_no_prompt(mview):
  FULLR = fake_rl.Rectangle(0, 0, 2160, 1080)
  mview.sc._params = Params({P.PARAM: b"0"})
  for _ in range(2):
    mview.mv.render(FULLR, _hud_rect(), FakeAlert(mview.rec), UI)
  assert "CONFIRM" not in mview.rec.texts()


def test_quick_tap_press_and_release_in_same_frame_is_confirm():
  c, answers, ev = make()
  show(c)
  show(c)
  x, y = center(c.button)
  ev[:] = [Ev(x, y, left_pressed=True), Ev(x, y, left_released=True)]
  assert c.on_tap() is True
  assert answers == [(7, PROMPT[2])]
  assert c.consume_release() is True
