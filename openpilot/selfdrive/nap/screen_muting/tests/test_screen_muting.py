import re

from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.nap.screen_muting import muted_hud
from openpilot.selfdrive.nap.screen_muting.screen_muting import (
  MUTED_BRIGHTNESS_SCALE,
  MUTED_HIDDEN,
  MUTED_SILVER,
  MUTED_SILVER_LABEL,
  MUTED_VISIBLE,
  PARAM_ENABLED,
  WAKE_SECONDS,
  ScreenMuting,
)
from openpilot.selfdrive.nap.screen_muting.tests import fake_rl

ROOT = Path(__file__).resolve().parents[4]  # .../openpilot


class Clock:
  def __init__(self, t=1000.0):
    self.t = t

  def __call__(self):
    return self.t


class FakeParams:
  def __init__(self, value=True):
    self.value = value
    self.reads = 0

  def get_bool(self, key):
    assert key == PARAM_ENABLED
    self.reads += 1
    if isinstance(self.value, Exception):
      raise self.value
    return self.value


def make(value=True):
  clock = Clock()
  params = FakeParams(value)
  return ScreenMuting(params=params, clock=clock), clock, params


# ---------------------------------------------------------------- mute / wake timer
def test_constants():
  assert WAKE_SECONDS == 40.0
  assert PARAM_ENABLED == "NAPScreenMuting"


def test_muted_from_the_start_of_a_drive():
  m, _, _ = make()
  assert m.is_muted(onroad=True)


def test_never_muted_offroad():
  m, _, _ = make()
  assert not m.is_muted(onroad=False)


def test_tap_wakes_for_exactly_40_seconds_then_mutes_again():
  m, clock, _ = make()
  assert m.on_tap() is True  # the wake tap is consumed
  assert not m.is_muted()
  clock.t += 39.9
  assert not m.is_muted()
  clock.t += 0.2
  assert m.is_muted()


def test_each_tap_while_awake_restarts_the_timer_and_is_not_consumed():
  m, clock, _ = make()
  m.on_tap()
  clock.t += 30
  assert m.on_tap() is False  # normal tap action still runs (sidebar etc.)
  clock.t += 30  # 60 s after the wake tap, but only 30 s after the restart
  assert not m.is_muted()
  assert m.awake_remaining() == pytest.approx(10.0)
  clock.t += 10.1
  assert m.is_muted()


def test_tap_after_remuting_wakes_and_is_consumed_again():
  m, clock, _ = make()
  m.on_tap()
  clock.t += 41
  assert m.is_muted()
  assert m.on_tap() is True
  assert not m.is_muted()


def test_release_is_swallowed_once_after_a_wake_tap():
  m, _, _ = make()
  assert m.on_tap() is True
  assert m.consume_release() is True
  assert m.consume_release() is False
  assert m.on_tap() is False  # awake tap: release is not swallowed
  assert m.consume_release() is False


def test_offroad_tap_does_nothing():
  m, _, _ = make()
  assert m.on_tap(onroad=False) is False
  assert m.is_muted(onroad=True)  # no timer was started


# ---------------------------------------------------------------- toggle
def test_toggle_off_means_never_muted_and_taps_are_never_consumed():
  m, _, _ = make(False)
  assert not m.is_muted()
  assert m.on_tap() is False
  assert m.consume_release() is False
  assert m.dim_brightness(80.0, 30.0) == 80.0


def test_toggle_is_reread_at_most_once_a_second():
  m, clock, params = make(True)
  for _ in range(50):
    m.is_muted()
  assert params.reads == 1
  params.value = False
  clock.t += 0.5
  assert m.is_muted()  # still the cached value
  clock.t += 0.6
  assert not m.is_muted()
  assert params.reads == 2


def test_default_is_on_and_a_failed_read_keeps_the_last_value():
  m, clock, params = make(RuntimeError("boom"))
  assert m.enabled is True  # default On when a read has never worked
  params.value = False
  clock.t += 2
  assert m.enabled is False
  params.value = RuntimeError("boom")
  clock.t += 2
  assert m.enabled is False  # keeps the last good value


# ---------------------------------------------------------------- backlight
def test_brightness_untouched_unless_muted():
  m, _, _ = make()
  m.on_tap()
  assert m.dim_brightness(80.0, 30.0) == 80.0  # awake
  assert m.dim_brightness(80.0, 30.0, onroad=False) == 80.0


def test_muted_brightness_is_scaled_and_floored():
  m, _, _ = make()
  assert m.dim_brightness(100.0, 30.0) == pytest.approx(100.0 * MUTED_BRIGHTNESS_SCALE)
  assert m.dim_brightness(40.0, 30.0) == 30.0  # floor wins
  assert m.dim_brightness(20.0, 30.0) == 20.0  # never raised above what auto-brightness chose
  assert m.dim_brightness(0.0, 30.0) == 0.0


def test_backlight_stays_up_while_an_alert_is_showing():
  m, _, _ = make()
  m.set_alert_visible(True)
  assert m.dim_brightness(100.0, 30.0) == 100.0
  m.set_alert_visible(False)
  assert m.dim_brightness(100.0, 30.0) < 100.0


# ---------------------------------------------------------------- muted HUD content
def fake_sm(cruise_kph=100.0, limit_ms=None, v_ego=None, gap_lock_m=None):
  valid = {}
  md = SimpleNamespace(speedLimitValid=False, speedLimit=0.0)
  if limit_ms is not None:
    valid["liveMapDataNAP"] = True
    md = SimpleNamespace(speedLimitValid=True, speedLimit=limit_ms)
  cs = SimpleNamespace(vCruiseCluster=cruise_kph)
  if v_ego is not None:
    cs.vEgo = v_ego
  data = {"carState": cs, "liveMapDataNAP": md}
  if gap_lock_m is not None:
    valid["longitudinalPlan"] = True
    data["longitudinalPlan"] = SimpleNamespace(gapLockM=gap_lock_m)
  return _SM(data, valid)


class _SM(dict):
  def __init__(self, data, valid):
    super().__init__(data)
    self.valid = valid


def test_hud_text_imperial_matches_the_normal_hud_rules():
  t = muted_hud.hud_text(fake_sm(cruise_kph=100.0, limit_ms=24.5872), is_metric=False)  # 100 km/h = 62 mph, 55 mph
  assert t.max_text == "62"
  assert t.limit_text == "55"


def test_hud_text_metric():
  t = muted_hud.hud_text(fake_sm(cruise_kph=90.0, limit_ms=25.0), is_metric=True)
  assert (t.max_text, t.limit_text) == ("90", "90")


def test_hud_text_cruise_not_set_shows_dash_and_not_available_shows_nothing():
  assert muted_hud.hud_text(fake_sm(cruise_kph=255.0), False).max_text == "–"
  assert muted_hud.hud_text(fake_sm(cruise_kph=0.0), False).max_text == "–"
  assert muted_hud.hud_text(fake_sm(cruise_kph=-1.0, limit_ms=20.0), False) == muted_hud.HudText()
  assert muted_hud.hud_text(fake_sm(), False, car_state_seen=False) == muted_hud.HudText()


def test_hud_text_has_no_limit_without_a_valid_map_limit():
  assert muted_hud.hud_text(fake_sm(limit_ms=None), False).limit_text is None


def test_layout_is_small_dim_silver_only():
  items = muted_hud.layout(muted_hud.HudText("65", "55"), 0, 0)
  assert [i.text for i in items] == ["MAX", "65", "LIMIT", "55"]
  for i in items:
    assert i.color in (MUTED_SILVER, MUTED_SILVER_LABEL)
    assert max(i.color[:3]) <= 130  # dim: nothing close to white
    assert i.size <= 80  # small-to-normal
  assert muted_hud.layout(muted_hud.HudText(), 0, 0) == []
  assert [i.text for i in muted_hud.layout(muted_hud.HudText("65", None), 0, 0)] == ["MAX", "65"]


def test_layout_scales_down_for_the_comma_four():
  big = muted_hud.layout(muted_hud.HudText("65", "55"), 0, 0, 1.0)
  small = muted_hud.layout(muted_hud.HudText("65", "55"), 0, 0, 0.55)
  assert all(s.size < b.size for s, b in zip(small, big, strict=True))


def test_visible_and_hidden_lists_are_pinned():
  assert MUTED_VISIBLE == ("max_speed", "speed_limit", "gap_lock_tile", "current_speed_left_center", "alerts")
  assert not set(MUTED_VISIBLE) & set(MUTED_HIDDEN)
  for hidden in ("camera", "path_and_lane_lines", "lead_markers", "colored_border"):
    assert hidden in MUTED_HIDDEN


# ---------------------------------------------------------------- what the muted view draws
class FakeAlertRenderer:
  def __init__(self, rec):
    self.rec = rec
    self.rects = []

  def render(self, rect):
    self.rects.append(rect)
    self.rec.calls.append(("alert", (rect,)))


def fake_ui(started=True, cruise=100.0, limit=None, metric=False, v_ego=None, gap_lock_m=None):
  sm = fake_sm(cruise_kph=cruise, limit_ms=limit, v_ego=v_ego, gap_lock_m=gap_lock_m)
  return SimpleNamespace(started=started, sm=sm, is_metric=metric, received_since_started=lambda _s: True)


@pytest.fixture
def view():
  rec, module, saved = fake_rl.install()
  try:
    clock = Clock()
    muting = ScreenMuting(params=FakeParams(True), clock=clock)
    alerts = FakeAlertRenderer(rec)
    shown = {"alert": False}
    mv = module.MutedRoadView(lambda: shown["alert"], muting=muting)
    yield SimpleNamespace(rec=rec, mv=mv, muting=muting, clock=clock, alerts=alerts, shown=shown)
  finally:
    fake_rl.uninstall(saved)


FULL = fake_rl.Rectangle(0, 0, 2160, 1080)
HUD = fake_rl.Rectangle(20, 20, 2120, 1040)


def test_muted_frame_is_black_with_only_max_limit_and_alerts(view):
  assert view.mv.render(FULL, HUD, view.alerts, fake_ui(limit=24.5872)) is True
  names = view.rec.names()
  assert names[0] == "rect"
  assert view.rec.calls[0][1][0] is FULL
  assert view.rec.calls[0][1][1] == fake_rl.Recorder.BLACK
  assert view.rec.texts() == ["MAX", "62", "LIMIT", "55"]
  assert names.count("rect") == 1  # no boxes, fills or borders
  for name, args in view.rec.calls:
    if name == "text":
      assert args[4].r <= 130 and args[4].g <= 130 and args[4].b <= 130
  assert view.alerts.rects == [HUD]  # alerts drawn once, in the normal overlay rect
  assert names[-3:] == ["scissor_begin", "alert", "scissor_end"]


def test_alert_drawn_even_with_no_cruise_and_nothing_else(view):
  view.mv.render(FULL, HUD, view.alerts, fake_ui(cruise=-1.0))
  assert view.rec.texts() == []
  assert view.alerts.rects == [HUD]


def test_alert_visibility_keeps_backlight_up(view):
  view.shown["alert"] = True
  view.mv.render(FULL, HUD, view.alerts, fake_ui())
  assert view.muting.dim_brightness(100.0, 30.0) == 100.0
  view.shown["alert"] = False
  view.mv.render(FULL, HUD, view.alerts, fake_ui())
  assert view.muting.dim_brightness(100.0, 30.0) < 100.0


def test_awake_draws_nothing_so_the_normal_ui_runs(view):
  view.mv.on_tap(fake_ui())
  assert view.mv.render(FULL, HUD, view.alerts, fake_ui()) is False
  assert view.rec.calls == []
  assert view.alerts.rects == []
  view.clock.t += 41
  assert view.mv.render(FULL, HUD, view.alerts, fake_ui()) is True


def test_toggle_off_draws_nothing(view):
  view.muting._params.value = False
  assert view.mv.render(FULL, HUD, view.alerts, fake_ui()) is False
  assert view.rec.calls == []
  assert view.mv.on_tap(fake_ui()) is False


def test_offroad_draws_nothing(view):
  assert view.mv.render(FULL, HUD, view.alerts, fake_ui(started=False)) is False
  assert view.rec.calls == []
  assert view.mv.on_tap(fake_ui(started=False)) is False


def test_wake_tap_then_release_is_swallowed(view):
  assert view.mv.on_tap(fake_ui()) is True
  assert view.mv.consume_release() is True


# ---------------------------------------------------------------- wiring
def read(rel):
  return (ROOT / rel).read_text()


def test_param_default_on():
  assert '{"NAPScreenMuting", {PERSISTENT, BOOL, "1"}}' in read("common/nap_params_keys.h")


def test_toggle_in_both_driving_mannerisms_pages():
  tici = read("selfdrive/ui/layouts/settings/driving_mannerisms.py")
  mici = read("selfdrive/ui/mici/layouts/settings/driving_mannerisms.py")
  assert '"Screen Muting"' in tici and "NAP_SCREEN_MUTING" in tici and "put_bool(NAP_SCREEN_MUTING" in tici
  assert '"screen muting"' in mici and "NAP_SCREEN_MUTING" in mici
  assert 'NAP_SCREEN_MUTING = "NAPScreenMuting"' in read("selfdrive/ui/layouts/settings/nap_content.py")


def test_3x_road_view_hooks():
  src = read("selfdrive/ui/onroad/augmented_road_view.py")
  render = src.split("def _render(self, rect)", 1)[1].split("def _handle_mouse_press", 1)[0]
  # muted check comes before the camera and every overlay are drawn
  assert render.index("self._muted_view.render(") < render.index("super()._render(")
  assert render.index("self._muted_view.render(") < render.index("self.model_renderer.render(")
  assert render.index("self._muted_view.render(") < render.index("self._draw_border(")
  press = src.split("def _handle_mouse_press", 1)[1].split("def _handle_mouse_release", 1)[0]
  assert press.index("self._muted_view.on_tap(") < press.index("self._click_callback")
  assert press.index("self._muted_view.on_tap(") < press.index("touch_on_hud_button")


def test_comma_four_road_view_hooks():
  src = read("selfdrive/ui/mici/onroad/augmented_road_view.py")
  render = src.split("def _render(self, rect: rl.Rectangle):", 1)[1].split("def _render_offroad_text", 1)[0]
  assert render.index("self._muted_view.render(") < render.index("super()._render(")
  assert render.index("self._muted_view.render(") < render.index("self._bookmark_icon.render(")
  assert "self._muted_view.on_tap(" in src
  release = src.split("def _handle_mouse_release", 1)[1].split("def _render", 1)[0]
  assert release.index("consume_release()") < release.index("super()._handle_mouse_release")


def test_brightness_hook_is_one_call_after_the_filter():
  src = read("selfdrive/ui/ui_state.py")
  body = src.split("def _update_brightness", 1)[1].split("def _update_wakefulness", 1)[0]
  assert body.count("screen_muting.dim_brightness(") == 1
  assert body.index("_brightness_filter.update(") < body.index("screen_muting.dim_brightness(") < body.index("gui_app.set_dim(")


def test_ci_runs_this_test_file():
  workflow = (ROOT.parent / ".github/workflows/tests.yaml").read_text()
  assert "openpilot/selfdrive/nap/screen_muting/tests/test_screen_muting.py" in workflow


# ---------------------------------------------------------------- gap lock tile + bottom-left current speed
MPH_25 = 25 / muted_hud.MS_TO_MPH


def chip(meters):
  """Stand-in for gap_lock.gap_lock_hud_chip with the same text."""
  return f"LOCK {int(round(meters))}m" if meters and meters > 0 else None


def test_normal_gap_lock_helper_text_is_reused_verbatim():
  # The real helper lives in gap_lock.py, which imports opendbc (not on every box), so pin its format.
  src = (ROOT / "selfdrive/controls/lib/gap_lock.py").read_text()
  body = src.split("def gap_lock_hud_chip", 1)[1].split("\ndef ", 1)[0]
  assert 'return f"LOCK {int(round(value))}m"' in body
  assert muted_hud._fallback_gap_lock_chip(30.4) == "LOCK 30m"
  assert muted_hud._fallback_gap_lock_chip(0.0) is None
  assert muted_hud._fallback_gap_lock_chip(None) is None


def test_gap_lock_text_uses_the_normal_helper_and_only_when_plan_is_valid():
  sm = fake_sm(gap_lock_m=30.0)
  assert muted_hud.gap_lock_text(sm, chip) == "LOCK 30m"
  assert muted_hud.gap_lock_text(fake_sm(gap_lock_m=0.0), chip) is None
  assert muted_hud.gap_lock_text(fake_sm(), chip) is None  # no longitudinalPlan


def test_hud_text_includes_speed_and_gap_lock():
  t = muted_hud.hud_text(fake_sm(v_ego=MPH_25, gap_lock_m=30.0), is_metric=False, gap_lock_chip=chip)
  assert (t.speed_text, t.unit_text, t.gap_lock_text) == ("25", "mph", "LOCK 30m")
  t = muted_hud.hud_text(fake_sm(v_ego=MPH_25), is_metric=True, gap_lock_chip=chip)
  assert (t.speed_text, t.unit_text, t.gap_lock_text) == ("40", "km/h", None)


def test_current_speed_shows_with_cruise_off_but_gap_lock_follows_cruise_availability():
  t = muted_hud.hud_text(fake_sm(cruise_kph=-1.0, v_ego=MPH_25, gap_lock_m=30.0), False, gap_lock_chip=chip)
  assert t.max_text is None and t.speed_text == "25" and t.gap_lock_text is None
  t = muted_hud.hud_text(fake_sm(v_ego=0.0), False, gap_lock_chip=chip)
  assert t.speed_text == "0"


def test_speed_font_size_matches_the_normal_main_screen():
  # the normal 3X main screen draws the current speed at FONT_SIZES.current_speed
  src = (ROOT / "selfdrive/ui/onroad/hud_renderer.py").read_text()
  m = re.search(r"current_speed: int = (\d+)", src)
  assert m and int(m.group(1)) == muted_hud.SPEED_NUMBER_SIZE


def test_layout_places_gap_lock_under_max_and_speed_left_center_3x():
  text = muted_hud.HudText("65", "55", "25", "mph", "LOCK 30m")
  items = muted_hud.layout(text, 0, 0, 1.0, 2160, 1080)
  tiles = [i for i in items if isinstance(i, muted_hud.TileItem)]
  assert len(tiles) == 1 and tiles[0].text == "LOCK 30m"
  max_number = next(i for i in items if i.text == "65")
  assert tiles[0].x == max_number.x
  assert tiles[0].y > max_number.y + max_number.size  # below the MAX number
  speed = next(i for i in items if getattr(i, "anchor", "") == "centerleft")
  unit = next(i for i in items if getattr(i, "anchor", "") == "unit")
  assert speed.text == "25" and unit.text == "mph"
  assert speed.x == max_number.x  # same left margin as MAX
  assert speed.x < 2160 / 4  # left side
  assert speed.y == pytest.approx(1080 / 2)  # vertically centered
  assert speed.size == 176  # same as the normal main screen
  assert unit.size < speed.size / 4  # unit label stays small


def test_layout_comma_four_speed_is_right_of_the_limit_column_and_centered():
  text = muted_hud.HudText("65", "55", "25", "mph", "LOCK 30m")
  items = muted_hud.layout(text, 72, 0, 0.55, 464, 240)
  speed = next(i for i in items if getattr(i, "anchor", "") == "centerleft")
  limit_label = next(i for i in items if i.text == "LIMIT")
  tile = next(i for i in items if isinstance(i, muted_hud.TileItem))
  assert speed.x > limit_label.x + 60  # clear of the LIMIT column
  assert speed.x > tile.x + tile.min_width  # clear of the gap lock tile
  assert speed.y == pytest.approx(120)  # vertically centered
  assert speed.size == round(176 * 0.55)  # same pixel size relative to the small screen (97)


def test_layout_new_items_are_dim_silver_only():
  items = muted_hud.layout(muted_hud.HudText("65", "55", "25", "mph", "LOCK 30m"), 0, 0, 1.0, 2160, 1080)
  for i in items:
    assert i.color in (MUTED_SILVER, MUTED_SILVER_LABEL)
    assert max(i.color[:3]) <= 130  # nothing bright, no green


def test_layout_scales_tile_and_unit_for_the_comma_four():
  text = muted_hud.HudText("65", "55", "25", "mph", "LOCK 30m")
  big = muted_hud.layout(text, 0, 0, 1.0, 2160, 1080)
  small = muted_hud.layout(text, 0, 0, 0.55, 536, 240)
  for b_, s_ in zip(big, small, strict=True):
    if getattr(b_, "anchor", "") == "centerleft":
      continue  # the speed itself is handled by its own comma-four rule
    assert s_.size < b_.size


def test_muted_frame_draws_gap_lock_tile_outline_and_left_center_speed(view):
  view.mv.render(FULL, HUD, view.alerts, fake_ui(limit=24.5872, v_ego=MPH_25, gap_lock_m=30.0))
  texts = view.rec.texts()
  assert texts[:4] == ["MAX", "62", "LIMIT", "55"]
  assert "LOCK 30m" in texts and "25" in texts and "mph" in texts
  outlines = [a for n, a in view.rec.calls if n == "rounded_outline"]
  assert len(outlines) == 1  # the gap lock tile: outline only, no fill
  assert view.rec.names().count("rect") == 1  # only the black background fill
  for name, args in view.rec.calls:
    if name in ("text", "rounded_outline"):
      c = args[-1]
      assert c.r <= 130 and c.g <= 130 and c.b <= 130
  speed = next(a for n, a in view.rec.calls if n == "text" and a[1] == "25")
  assert speed[2].x < FULL.width / 4
  assert speed[3] == 176  # same size as the normal main screen
  # drawn box top is above the middle and the digits straddle the vertical middle
  assert speed[2].y < FULL.height / 2 < speed[2].y + speed[3]
  assert view.rec.names()[-3:] == ["scissor_begin", "alert", "scissor_end"]  # alerts still on top


def test_muted_frame_without_gap_lock_has_no_tile(view):
  view.mv.render(FULL, HUD, view.alerts, fake_ui(limit=24.5872, v_ego=MPH_25))
  assert "LOCK 30m" not in view.rec.texts()
  assert not [a for n, a in view.rec.calls if n == "rounded_outline"]


def test_comma_four_muted_frame_has_tile_and_speed(view):
  view.mv._scale = 0.55
  full = fake_rl.Rectangle(0, 0, 536, 240)
  hud = fake_rl.Rectangle(72, 0, 464, 240)
  view.mv.render(full, hud, view.alerts, fake_ui(limit=24.5872, v_ego=MPH_25, gap_lock_m=30.0))
  texts = view.rec.texts()
  assert "LOCK 30m" in texts and "25" in texts and "mph" in texts
