"""Tests for NAP Muted Icon Auto Brightness (muted screen letters follow the ambient light)."""
import itertools
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.nap.muted_icon_brightness import brightness as mib
from openpilot.selfdrive.nap.muted_icon_brightness.brightness import (
  AUTO_BRIGHTNESS_MIN,
  MAX_GAIN,
  MUTED_BRIGHTNESS_SCALE,
  PARAM_ENABLED,
  MutedIconBrightness,
  auto_brightness,
  brighten_color,
  cie_lightness,
  letter_gain,
  muted_backlight,
)
from openpilot.selfdrive.nap.screen_muting import screen_muting as sm_mod
from openpilot.selfdrive.nap.screen_muting.screen_muting import MUTED_SILVER, MUTED_SILVER_LABEL
from openpilot.selfdrive.nap.screen_muting.tests import fake_rl

ROOT = Path(__file__).resolve().parents[4]  # .../openpilot
LIGHTS = [float(x) for x in range(0, 101, 2)]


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
  return MutedIconBrightness(params=FakeParams(value))


def settle(m, light, alert=False, frames=60 * 120):
  for _ in range(frames):
    m.update(light, alert)
  return m.gain


# ---------------------------------------------------------------- the curve is the main screen's
def _ui_state_auto_brightness(light):
  """Copy of the CIE branch in ui_state.Device._update_brightness (3X floor)."""
  c = light
  if c <= 8:
    c = c / 903.3
  else:
    c = ((c + 16.0) / 116.0) ** 3.0
  lo, hi = AUTO_BRIGHTNESS_MIN, 100.0
  c = min(max(c, 0.0), 1.0)
  return lo + (hi - lo) * c


def test_curve_matches_ui_state_source():
  src = (ROOT / "selfdrive/ui/ui_state.py").read_text()
  body = src.split("def _update_brightness", 1)[1].split("def _update_wakefulness", 1)[0]
  assert "clipped_brightness / 903.3" in body
  assert "((clipped_brightness + 16.0) / 116.0) ** 3.0" in body
  assert "np.interp(clipped_brightness, [0, 1], [BRIGHTNESS_MIN, 100])" in body
  assert "BACKLIGHT_MIN = 30" in src
  for light in LIGHTS:
    assert auto_brightness(light) == pytest.approx(_ui_state_auto_brightness(light))


def test_muted_backlight_matches_screen_muting():
  assert MUTED_BRIGHTNESS_SCALE == sm_mod.MUTED_BRIGHTNESS_SCALE
  m = sm_mod.ScreenMuting(params=SimpleNamespace(get_bool=lambda _k: True))
  for light in LIGHTS:
    auto = auto_brightness(light)
    assert muted_backlight(auto) == pytest.approx(m.dim_brightness(auto, AUTO_BRIGHTNESS_MIN))


def test_cie_endpoints():
  assert cie_lightness(0.0) == 0.0
  assert cie_lightness(100.0) == pytest.approx(1.0)


# ---------------------------------------------------------------- mapping
def test_night_unchanged():
  assert letter_gain(auto_brightness(0.0)) == 1.0  # dark: exactly today
  for light in (2.0, 5.0):
    assert letter_gain(auto_brightness(light)) == pytest.approx(1.0, abs=0.015)  # < 1.5 %
  m = make()
  assert m.update(0.0) == 1.0
  assert brighten_color(MUTED_SILVER, m.gain) == MUTED_SILVER
  assert brighten_color(MUTED_SILVER_LABEL, m.gain) == MUTED_SILVER_LABEL


def test_gain_increases_monotonically_with_light():
  gains = [letter_gain(auto_brightness(light)) for light in LIGHTS]
  assert all(b >= a - 1e-12 for a, b in itertools.pairwise(gains))
  assert gains[-1] > gains[0]


def test_daylight_gain_is_auto_over_muted_backlight():
  auto = auto_brightness(100.0)
  assert auto == pytest.approx(100.0)
  assert muted_backlight(auto) == pytest.approx(60.0)
  assert letter_gain(auto) == pytest.approx(100.0 / 60.0)
  # letters: 120 -> 200, labels 88 -> 147
  assert brighten_color(MUTED_SILVER, letter_gain(auto))[:3] == (200, 207, 217)
  assert brighten_color(MUTED_SILVER_LABEL, letter_gain(auto))[:3] == (147, 153, 163)


def test_perceived_letter_brightness_follows_auto_brightness():
  """letter gain x muted backlight = auto-brightness, at every light level."""
  for light in LIGHTS:
    auto = auto_brightness(light)
    assert letter_gain(auto) * muted_backlight(auto) == pytest.approx(auto)


def test_gain_clamped_between_one_and_no_clip():
  for light in LIGHTS + [-5.0, 150.0]:
    g = letter_gain(auto_brightness(max(light, 0.0)))
    assert 1.0 <= g <= MAX_GAIN
  assert MAX_GAIN == pytest.approx(255.0 / 130.0)
  # even at the clamp no channel of the muted colors goes past 255
  for color in (MUTED_SILVER, MUTED_SILVER_LABEL):
    assert max(brighten_color(color, MAX_GAIN)[:3]) <= 255


def test_alert_visible_keeps_todays_letters():
  for light in LIGHTS:
    assert letter_gain(auto_brightness(light), alert_visible=True) == 1.0


def test_no_light_reading_keeps_todays_letters():
  m = make()
  settle(m, 100.0)
  assert m.gain > 1.5
  assert m.update(-1.0) == 1.0
  assert m.update(float("nan")) == 1.0


# ---------------------------------------------------------------- param
def test_param_off_means_no_change():
  m = make(False)
  for light in LIGHTS:
    assert settle(m, light, frames=10) == 1.0
  assert brighten_color(MUTED_SILVER, m.gain) == MUTED_SILVER


def test_param_default_on_and_failed_read_keeps_last_value():
  m = MutedIconBrightness(params=FakeParams(RuntimeError("no params")))
  assert m.enabled is True
  hdr = (ROOT / "common/nap_params_keys.h").read_text()
  assert '{"NAPMutedIconAutoBrightness", {PERSISTENT, BOOL, "1"}}' in hdr


def test_toggle_is_reread_at_most_once_a_second():
  t = {"now": 100.0}
  params = FakeParams(True)
  m = MutedIconBrightness(params=params, clock=lambda: t["now"])
  for _ in range(30):
    m.update(50.0)
  assert params.reads == 1
  t["now"] += 1.5
  m.update(50.0)
  assert params.reads == 2


# ---------------------------------------------------------------- filter
def test_filter_smooths_a_sudden_light_change():
  m = make()
  m.update(0.0)
  assert m.gain == 1.0
  g1 = m.update(100.0)
  assert g1 == pytest.approx(1.0, abs=0.01)  # one frame barely moves
  prev = g1
  for _ in range(60 * 60):
    g = m.update(100.0)
    assert g >= prev - 1e-12
    prev = g
  assert prev == pytest.approx(100.0 / 60.0, abs=1e-3)


def test_filter_time_constant_matches_backlight_filter():
  src = (ROOT / "selfdrive/ui/ui_state.py").read_text()
  assert "FirstOrderFilter(BACKLIGHT_OFFROAD, 10.00, 1 / gui_app.target_fps)" in src
  assert mib.FILTER_RC_S == 10.0
  assert mib.FRAME_DT_S == pytest.approx(1 / 60)
  m = make()
  m.update(0.0)
  # after one time constant (600 frames) a first-order filter has covered 1 - 1/e of the step
  for _ in range(600):
    m.update(100.0)
  frac = (m._filtered_auto - 30.0) / (100.0 - 30.0)
  assert frac == pytest.approx(1 - 2.718281828 ** -1, abs=0.01)


# ---------------------------------------------------------------- hook in the muted view
@pytest.fixture
def view():
  rec, module, saved = fake_rl.install()
  saved_gain = (mib.muted_icon_brightness._gain, mib.muted_icon_brightness._filtered_auto,
                mib.muted_icon_brightness._params)
  mib.muted_icon_brightness._params = FakeParams(True)
  mib.muted_icon_brightness._gain = 1.0
  mib.muted_icon_brightness._filtered_auto = None
  try:
    shown = {"alert": False}
    muting = sm_mod.ScreenMuting(params=SimpleNamespace(get_bool=lambda _k: True))
    alerts = SimpleNamespace(render=lambda rect: rec.calls.append(("alert", (rect,))))
    mv = module.MutedRoadView(lambda: shown["alert"], muting=muting)
    yield SimpleNamespace(rec=rec, mv=mv, shown=shown, alerts=alerts)
  finally:
    fake_rl.uninstall(saved)
    (mib.muted_icon_brightness._gain, mib.muted_icon_brightness._filtered_auto,
     mib.muted_icon_brightness._params) = saved_gain


def _ui(light):
  cs = SimpleNamespace(vCruiseCluster=100.0, vEgo=20.0)
  md = SimpleNamespace(speedLimitValid=True, speedLimit=24.5872)
  sm = {"carState": cs, "liveMapDataNAP": md, "longitudinalPlan": SimpleNamespace(gapLockM=30.0)}
  sm = type("SM", (dict,), {"valid": {"liveMapDataNAP": True, "longitudinalPlan": True}})(sm)
  return SimpleNamespace(started=True, sm=sm, is_metric=False, light_sensor=light,
                         received_since_started=lambda _s: True)


FULL = fake_rl.Rectangle(0, 0, 2160, 1080)
HUD = fake_rl.Rectangle(20, 20, 2120, 1040)


def _colors(rec):
  out = []
  for name, args in rec.calls:
    if name == "text":
      out.append((args[4].r, args[4].g, args[4].b, args[4].a))
    elif name == "rounded_outline":
      out.append((args[2].r, args[2].g, args[2].b, args[2].a))
  return out


def test_muted_view_night_and_no_reading_draw_todays_silver(view):
  for light in (0.0, -1.0):
    view.rec.calls.clear()
    assert view.mv.render(FULL, HUD, view.alerts, _ui(light)) is True
    cols = _colors(view.rec)
    assert cols
    assert set(cols) <= {MUTED_SILVER, MUTED_SILVER_LABEL}


def test_muted_view_daylight_brightens_letters_and_tile(view):
  for _ in range(60 * 120):
    view.mv.render(FULL, HUD, view.alerts, _ui(100.0))
  view.rec.calls.clear()
  view.mv.render(FULL, HUD, view.alerts, _ui(100.0))
  cols = set(_colors(view.rec))
  assert brighten_color(MUTED_SILVER, 100.0 / 60.0) in cols
  assert brighten_color(MUTED_SILVER_LABEL, 100.0 / 60.0) in cols
  assert MUTED_SILVER not in cols
  names = view.rec.names()
  assert names.count("rounded_outline") == 1  # the gap lock tile outline is brightened too
  assert names[-3:] == ["scissor_begin", "alert", "scissor_end"]  # alerts untouched


def test_muted_view_param_off_draws_todays_silver_in_daylight(view):
  mib.muted_icon_brightness._params = FakeParams(False)
  mib.muted_icon_brightness._last_read = None
  for _ in range(60 * 10):
    view.mv.render(FULL, HUD, view.alerts, _ui(100.0))
  view.rec.calls.clear()
  view.mv.render(FULL, HUD, view.alerts, _ui(100.0))
  assert set(_colors(view.rec)) <= {MUTED_SILVER, MUTED_SILVER_LABEL}


def test_hook_is_small_and_alerts_are_not_recolored():
  src = (ROOT / "selfdrive/nap/screen_muting/muted_view.py").read_text()
  assert src.count("muted_icon_brightness.update(") == 1
  alert_part = src.split("# Alerts: same renderer", 1)[1].split("return True", 1)[0]
  assert "brighten" not in alert_part
  # backlight logic untouched
  ui = (ROOT / "selfdrive/ui/ui_state.py").read_text()
  assert "muted_icon_brightness" not in ui


def test_ci_runs_this_test_file():
  workflow = (ROOT.parent / ".github/workflows/tests.yaml").read_text()
  assert "openpilot/selfdrive/nap/muted_icon_brightness/tests/test_brightness.py" in workflow
