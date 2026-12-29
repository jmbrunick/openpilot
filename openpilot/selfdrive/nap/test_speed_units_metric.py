"""Metric (km/h) support for EV speed limits, tied to IsMetric (Use Metric System).

IsMetric = 0 must keep the exact mph behavior; IsMetric = 1 uses 5 km/h steps, 5..150 km/h.
"""
import json

import pytest

from openpilot.selfdrive.nap import speed_units as su

KPH = su.KPH_TO_MS
MPH = su.MPH_TO_MS


class FakeParams:
  def __init__(self, **kw):
    self.d = dict(kw)
    self.puts = {}

  def get_bool(self, k):
    return bool(self.d.get(k, False))

  def get(self, k, return_default=False):
    return self.d.get(k)

  def put(self, k, v):
    self.puts[k] = v

  def put_bool(self, k, v):
    self.puts[k] = v


# ---- helper -------------------------------------------------------------------

def test_helper_steps_ranges_labels():
  assert su.unit_label(False) == "mph" and su.unit_label(True) == "km/h"
  assert su.unit_range(False) == (5, 85) and su.unit_range(True) == (5, 150)
  assert su.step_unit(50, True, False) == 55 and su.step_unit(85, True, False) == 85
  assert su.step_unit(5, False, False) == 5
  assert su.step_unit(50, True, True) == 55 and su.step_unit(150, True, True) == 150
  assert su.step_unit(5, False, True) == 5 and su.step_unit(90, False, True) == 85
  assert su.step_unit(52, True, False) == 55 and su.step_unit(52, False, False) == 50


def test_helper_read_metric_defaults_mph():
  assert su.read_metric(FakeParams()) is False
  assert su.read_metric(FakeParams(IsMetric=True)) is True
  assert su.read_metric(object()) is False


# ---- Tesla map limit ----------------------------------------------------------

@pytest.mark.parametrize("kph", [30, 50, 60, 70, 80, 90, 100, 110, 130, 150])
def test_tesla_base_metric_rounds_5_kph(kph):
  from openpilot.selfdrive.mapd.tesla_limit import base_mph
  assert base_mph(kph * KPH, metric=True) == kph


def test_tesla_base_metric_range_and_mph_unchanged():
  from openpilot.selfdrive.mapd.tesla_limit import base_mph, mpp_mph
  assert base_mph(160 * KPH, metric=True) == 0
  assert base_mph(0.0, metric=True) == 0
  # mph mode: unchanged 5 mph rounding, 85 mph cap
  assert base_mph(50 * KPH) == 30            # 31.07 mph -> 30 mph (the old metric problem)
  assert base_mph(60 * MPH) == 60
  assert base_mph(90 * MPH) == 0
  assert mpp_mph(50, units_kph=True, metric=True) == 50
  assert mpp_mph(30, units_kph=False, metric=True) == 50   # 30 mph MPP -> 50 km/h
  assert mpp_mph(30) == 30


def test_select_current_metric_publishes_exact_kph():
  from openpilot.selfdrive.mapd.limit_source import choose_current
  for kph in (50, 60, 90, 110, 130):
    cur, src, _ = choose_current(None, kph, 0.0, metric=True)
    assert src == "tesla"
    assert cur == pytest.approx(kph * KPH)
  # mph unchanged
  cur, src, _ = choose_current(None, 30, 0.0)
  assert cur == pytest.approx(30 * MPH)


def test_town_cap_metric_uses_same_physical_rule():
  from openpilot.selfdrive.mapd.tesla_limit import select_current
  # tagged OSM 30 km/h town street, Tesla 90 km/h: dropped in both modes
  osm = 30 * KPH
  assert select_current(None, 90, osm, osm_estimated=False, metric=True)[1] is None
  assert select_current(None, 55, osm, osm_estimated=False)[1] is None
  # Tesla 50 on OSM 50: kept
  assert select_current(None, 50, 50 * KPH, osm_estimated=False, metric=True)[0] == pytest.approx(50 * KPH)


def test_fallback_metric_compares_kph():
  from openpilot.selfdrive.mapd.limit_source import SOURCE_OSM_FALLBACK, choose_current
  osm70 = 70 * KPH
  osm_mph = int(round(osm70 / MPH))
  _, src, fb = choose_current(None, 110, osm70, fallback_on=True, osm_tagged_mph=osm_mph, osm_estimated=False, metric=True)
  assert fb and src == SOURCE_OSM_FALLBACK
  _, src, fb = choose_current(None, 90, osm70, fallback_on=True, osm_tagged_mph=osm_mph, osm_estimated=False, metric=True)
  assert not fb and src == "tesla"


# ---- manual requests / saved overrides ---------------------------------------

@pytest.mark.parametrize("kph", [50, 60, 90, 110, 130, 150])
def test_manual_metric_round_trip_exact(tmp_path, kph):
  from openpilot.selfdrive.mapd import limit_source
  from openpilot.selfdrive.mapd.speed_overrides import SpeedOverrides, parse_confirmed
  p = FakeParams()
  assert limit_source.request_manual(kph, 1.0, p, metric=True)
  raw = p.puts[limit_source.PARAM_MANUAL]
  assert raw["kph"] == kph and raw["unit"] == "kph"
  conf = limit_source.manual_confirmed(raw, 101, 45.0, -95.0, 90.0)
  assert conf is not None and conf["kph"] == kph
  assert parse_confirmed(conf)["kph"] == kph
  so = SpeedOverrides(path=str(tmp_path / "o.json"))
  e = so.add(101, 90.0, conf, now=1.0)
  assert e["kph"] == kph and e["unit"] == "kph"
  # reload from disk: exact km/h
  so2 = SpeedOverrides(path=str(tmp_path / "o.json"))
  so2.load()
  row = so2.entries[0]
  assert su.record_ms(row) == pytest.approx(kph * KPH)
  ms = so2.limit_ms(101, 90.0)
  if ms is not None:
    assert ms == pytest.approx(kph * KPH)
  # the legacy mph field is the nearest mph, never used for the published limit
  assert row["mph"] == su.kph_to_mph_int(kph)


def test_manual_mph_unchanged_and_legacy_rows_read():
  from openpilot.selfdrive.mapd import limit_source
  p = FakeParams()
  assert limit_source.request_manual(55, 1.0, p)
  assert p.puts[limit_source.PARAM_MANUAL] == {"mph": 55, "seq": 1.0}
  assert limit_source.parse_manual({"mph": 55, "seq": 1.0}) == {"mph": 55, "seq": 1.0}
  assert limit_source.parse_manual({"mph": 90, "seq": 1.0}) is None
  assert limit_source.request_manual(155, 1.0, p, metric=True) is False
  assert limit_source.request_manual(52, 1.0, p, metric=True) is False
  legacy = {"v": 2, "way_id": 1, "heading": 0.0, "mph": 45}
  assert su.record_ms(legacy) == pytest.approx(45 * MPH)
  assert su.record_unit_value(legacy, True) == 70      # 45 mph shown as 70 km/h
  assert su.record_unit_value({"mph": 31, "kph": 50, "unit": "kph"}, False) == 31


def test_step_mph_mph_mode_unchanged():
  from openpilot.selfdrive.mapd.limit_source import step_mph
  assert step_mph(30, True) == 35 and step_mph(85, True) == 85 and step_mph(5, False) == 5
  assert step_mph(110, True, True) == 115 and step_mph(150, True, True) == 150


def test_limit_popup_metric_steps_and_save():
  from openpilot.selfdrive.ui.onroad.limit_popup import LimitPopupModel
  writes = []
  m = LimitPopupModel(writer=lambda k, v: writes.append((k, v)), clock=lambda: 10.0)
  m.metric = True
  m.press_sign()
  m._clock = lambda: 12.5
  m.tick(True, 50, 50, 48, False)      # current plate 50 km/h
  assert m.is_open and m.value == 50
  m.tap("up")
  assert m.value == 55
  m.value = 150
  m.tap("up")
  assert m.value == 150
  m.tap("save")
  assert writes[-1] == ("manual", 150)
  m2 = LimitPopupModel(writer=lambda k, v: writes.append((k, v)), clock=lambda: 10.0)
  m2.press_sign()
  m2._clock = lambda: 12.5
  m2.tick(True, 60, 60, 60, False)
  m2.value = 85
  m2.tap("up")
  assert m2.value == 85               # mph mode unchanged


def test_max_speed_updates_map_metric():
  from openpilot.selfdrive.nap.max_speed_map_override.max_speed_map_override import limit_mph_for_max
  assert limit_mph_for_max(50.0, 0.0, metric=True) == 50
  assert limit_mph_for_max(112.0, 5.0, metric=True) == 105
  assert limit_mph_for_max(160.0, 0.0, metric=True) is None
  assert limit_mph_for_max(50 * 1.609344, 0.0) == 50
  assert limit_mph_for_max(90 * 1.609344, 0.0) is None


# ---- offset -------------------------------------------------------------------

def test_offset_metric_is_5_kph():
  from openpilot.selfdrive.mapd.map_speed_policy import read_map_speed_params
  assert read_map_speed_params(FakeParams(EVMapSpeedOffsetMph=5))[1] == pytest.approx(5 * 1.609344)
  assert read_map_speed_params(FakeParams(EVMapSpeedOffsetMph=-5))[1] == pytest.approx(-5 * 1.609344)
  assert read_map_speed_params(FakeParams(EVMapSpeedOffsetMph=5, IsMetric=True))[1] == pytest.approx(5.0)
  assert read_map_speed_params(FakeParams(EVMapSpeedOffsetMph=-5, IsMetric=True))[1] == pytest.approx(-5.0)
  assert read_map_speed_params(FakeParams(EVMapSpeedOffsetMph=0, IsMetric=True))[1] == 0.0


# ---- Tesla-learned rows -------------------------------------------------------

def test_learned_metric_rows_round_trip(tmp_path):
  from openpilot.selfdrive.mapd.tesla_learned import TeslaLearned
  path = str(tmp_path / "learned.json")
  rows = [[1, 0, 50, 70, 2, 1, 1, 1, 1, 2, 1],    # km/h row
          [2, 0, 55, 45, 2, 1, 1, 1, 1, 2]]       # legacy mph row
  (tmp_path / "learned.json").write_text(json.dumps({"v": 1, "rows": rows}))
  tl = TeslaLearned(path=path) if "path" in TeslaLearned.__init__.__code__.co_varnames else TeslaLearned()
  if tl.path != path:
    tl.path = path
  tl.load()
  assert tl.limit_ms(1, 10.0) == pytest.approx(50 * KPH)
  assert tl.limit_ms(2, 10.0) == pytest.approx(55 * MPH)


# ---- US sign reader -----------------------------------------------------------

def test_sign_reader_off_in_metric():
  from openpilot.system.manager.process_config import speed_sign_log
  assert speed_sign_log(True, FakeParams(EVSpeedSignLog=True), None) is True
  assert speed_sign_log(True, FakeParams(EVSpeedSignLog=True, IsMetric=True), None) is False
  assert speed_sign_log(True, FakeParams(EVSpeedSignLog=False), None) is False


def test_auto_confirm_off_in_metric():
  from openpilot.selfdrive.speedsignd.auto_confirm import AutoConfirm
  ac = AutoConfirm()
  ac.refresh(FakeParams(EVSignAutoConfirm=True), 0.0)
  assert ac.enabled
  ac2 = AutoConfirm()
  ac2.refresh(FakeParams(EVSignAutoConfirm=True, IsMetric=True), 0.0)
  assert not ac2.enabled

  from openpilot.selfdrive.nap.speed_sign_autoconfirm.hook import SpeedSignAutoConfirm
  h = SpeedSignAutoConfirm()
  h.refresh(FakeParams(EVSpeedSignAutoConfirm=True), 0.0)
  assert h.enabled
  h2 = SpeedSignAutoConfirm()
  h2.refresh(FakeParams(EVSpeedSignAutoConfirm=True, IsMetric=True), 0.0)
  assert not h2.enabled


# ---- settings text ------------------------------------------------------------

def test_settings_text_switches_units(monkeypatch):
  from openpilot.selfdrive.ui.layouts.settings import nap_content as nc
  monkeypatch.setattr(su, "ui_metric", lambda: False)
  assert "mph" in nc.MAP_SPEED_OFFSET_DESCRIPTION() and "km/h" not in nc.MAP_SPEED_OFFSET_DESCRIPTION()
  assert nc.MAP_SPEED_OFFSET_DESCRIPTION() == nc.MAP_SPEED_OFFSET_DESCRIPTION_MPH
  monkeypatch.setattr(su, "ui_metric", lambda: True)
  assert "km/h" in nc.MAP_SPEED_OFFSET_DESCRIPTION()
  assert "30 km/h" in nc.SPEED_LIMIT_OSM_FALLBACK_DESCRIPTION()
  assert "5 km/h" in nc.MAX_SPEED_UPDATES_MAP_DESCRIPTION()
  for name in ("MAP_SPEED_ACCEL_DESCRIPTION", "FOLLOW_DISTANCE_CITY_DESCRIPTION", "FOLLOW_DISTANCE_HWY_DESCRIPTION",
               "FOLLOW_DISTANCE_DESCRIPTION", "HYPERMILE_STEP_DOWN_DESCRIPTION", "STOPLIGHT_CHIME_DESCRIPTION",
               "SPEED_SIGN_AUTO_CONFIRM_DESCRIPTION", "SPEED_LIMIT_PREFER_OSM_DESCRIPTION", "SPEED_SIGN_LOG_DESCRIPTION"):
    assert "mph" not in getattr(nc, name)().replace("bearing, mph, conf", "").replace("US mph signs", ""), name
