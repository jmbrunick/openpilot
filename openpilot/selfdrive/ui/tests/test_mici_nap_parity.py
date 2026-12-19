"""Comma four EV UI keeps parity with 3X controls and the LIMIT hold."""
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]


def test_comma_four_has_the_3x_lateral_controls():
  mici = (ROOT / "selfdrive/ui/mici/layouts/settings/driving_mannerisms.py").read_text()
  tici = (ROOT / "selfdrive/ui/layouts/settings/driving_mannerisms.py").read_text()
  for key in ("NAP_ROUNDABOUT_ASSIST", "NAP_DRIVER_LAT_HANDOFF", "NAP_LOW_VIS_BACKOFF", "NAP_CONE_LINE_HOLD"):
    assert key in tici and key in mici
  for cls in ("SpeedFollowingLayout", "SteeringLayout", "AlertsDisplayLayout"):
    assert cls in tici
    assert f"{cls}Mici" in mici


def test_comma_four_nap_page_has_source_reset_and_emergency():
  nap = (ROOT / "selfdrive/ui/mici/layouts/settings/nap.py").read_text()
  speed_limits = (ROOT / "selfdrive/ui/mici/layouts/settings/map_speed.py").read_text()
  for text in (
    "NAP_SPEED_LIMIT_PREFER_OSM",
    "NAP_SPEED_LIMIT_OSM_FALLBACK",
    "speed sign reader",
  ):
    assert text in speed_limits
  for text in (
    "speed & following",
    "steering",
    "alerts & display",
    "speed limits & signs",
    "emergency disable",
    "reset to defaults",
    "apply_nap_factory_defaults",
  ):
    assert text in nap
  widgets = nap.split("self._scroller.add_widgets", 1)[1]
  assert widgets.index("restore_epas_btn") < widgets.index("emergency_disable_btn")
  assert widgets.index("emergency_disable_btn") < widgets.index("reset_defaults_btn")


def test_comma_four_limit_chip_is_persistent_and_sourced():
  hud = (ROOT / "selfdrive/ui/mici/onroad/hud_renderer.py").read_text()
  assert "LimitPopupHud" in hud
  assert "MAP_SOURCE_TAGS" in hud
  assert "gap_lock_hud_chip" in hud
  assert 'f"OSM {lim}"' not in hud
  set_speed = hud.split("def _draw_set_speed", 1)[1].split("def _draw_map_limit", 1)[0]
  assert "map_speed_limit" not in set_speed
  assert "self._limit_popup.render" in hud
