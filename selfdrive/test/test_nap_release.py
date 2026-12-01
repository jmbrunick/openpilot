"""nap-release switches: speed sign reader off, Roundabout Steering Assist off,
log-only wouldSteer off, and Force Offroad prompts only while moving in Drive."""
import math
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.common import nap_release
from openpilot.system.hardware.nap_force_offroad import CONFIRMED_PARAM, PARAM, prompt_needed

ROOT = Path(__file__).resolve().parents[2]


class _Params:
  def __init__(self, **vals):
    self.vals = dict(vals)

  def get_bool(self, key, *a, **k):
    return bool(self.vals.get(key, False))

  def put_bool(self, key, value):
    self.vals[key] = bool(value)

  def get(self, key, *a, **k):
    return self.vals.get(key)


def test_release_flags():
  assert nap_release.NAP_RELEASE
  assert not nap_release.SPEED_SIGN_ENABLED
  assert not nap_release.ROUNDABOUT_ASSIST_ENABLED
  assert not nap_release.LOG_ONLY_EXTRAS
  assert not any((nap_release.TRUNK_RING_ENABLED, nap_release.RING_EXIT_HOLD_ENABLED,
                  nap_release.RING_SPEED_ONSET_ENABLED, nap_release.RING_EXIT_GATE_ENABLED,
                  nap_release.RING_MAP_V4_ENABLED))


def test_speedsignd_never_starts_even_with_the_param_on():
  text = (ROOT / "system/manager/process_config.py").read_text()
  assert "SPEED_SIGN_ENABLED and started" in text
  from openpilot.system.manager.process_config import speed_sign_log
  assert not speed_sign_log(True, _Params(NAPSpeedSignLog=True), None)


def test_speed_sign_ui_is_hidden_but_schema_and_package_stay():
  tici = (ROOT / "selfdrive/ui/layouts/settings/nap.py").read_text()
  mici = (ROOT / "selfdrive/ui/mici/layouts/settings/nap.py").read_text()
  assert "if not SPEED_SIGN_ENABLED:" in tici
  assert "(NAP_SPEED_SIGN_LOG, NAP_SIGN_OTHERS, NAP_SIGN_AUTO_CONFIRM)" in tici
  assert "self._speed_sign_items[:] = [it for it in self._speed_sign_items if id(it) not in hidden]" in tici
  assert "if SPEED_SIGN_ENABLED else []" in mici
  mici_rows = mici.split("speed_sign_rows = [", 1)[1].split("]", 1)[0]
  for row in ("speed_sign_log", "sign_others", "sign_auto_confirm", "self._weights_status", "install_weights_btn"):
    assert row in mici_rows
  widgets = mici.split("self._scroller.add_widgets([\n      *speed_sign_rows[:2]", 1)[1].split("])", 1)[0]
  for row in ("speed_sign_log,", "sign_others,", "sign_auto_confirm,", "install_weights_btn,"):
    assert "\n      " + row not in widgets
  for hud in ("selfdrive/ui/onroad/hud_renderer.py", "selfdrive/ui/mici/onroad/hud_renderer.py"):
    assert "if SPEED_SIGN_ENABLED:" in (ROOT / hud).read_text()
  ui_state = (ROOT / "selfdrive/ui/ui_state.py").read_text()
  assert "SPEED_SIGN_ENABLED and self.params.get_bool(\"NAPSpeedSignLog\")" in ui_state
  # Schema, service and the shared NV12 helper are kept.
  assert "liveSpeedSignNAP @108" in (ROOT / "cereal/log.capnp").read_text()
  assert '"liveSpeedSignNAP"' in (ROOT / "cereal/services.py").read_text()
  assert (ROOT / "selfdrive/speedsignd/nv12.py").exists()


def test_roundabout_assist_stays_off_with_the_param_on():
  from openpilot.selfdrive.controls.lib.roundabout_guide import RoundaboutAssist
  rb = RoundaboutAssist(True, _Params(NAPRoundaboutAssist=True))
  for _ in range(5):
    rb._read_toggle()
  assert rb.enabled is False
  ui = (ROOT / "selfdrive/ui/layouts/settings/driving_mannerisms.py").read_text()
  assert "if ROUNDABOUT_ASSIST_ENABLED:\n      self._all_items.append(self._rb_assist)" in ui
  mici = (ROOT / "selfdrive/ui/mici/layouts/settings/driving_mannerisms.py").read_text()
  assert "roundabout.set_visible(lambda: ROUNDABOUT_ASSIST_ENABLED)" in mici


def test_cone_line_would_steer_is_not_logged_on_release():
  text = (ROOT / "selfdrive/controls/lib/cone_line.py").read_text()
  assert "dest.wouldSteer = float(sample.would_steer) if nap_release.LOG_ONLY_EXTRAS else 0.0" in text


def test_selfdrived_keeps_path_obstacle_literal():
  assert "'pathObstacleNAP'" in (ROOT / "selfdrive/selfdrived/selfdrived.py").read_text()


@pytest.mark.parametrize("drive,v,want", [
  (True, 12.0, True),
  (True, 0.01, True),
  (True, 0.0, False),
  (False, 5.0, False),   # Reverse / Neutral rolling: no prompt
  (False, 0.0, False),   # Park
  (True, float("nan"), True),  # unknown speed: ask
])
def test_force_offroad_prompt_needed(drive, v, want):
  assert prompt_needed(drive, v) is want


def _cs(gear, v):
  return SimpleNamespace(gearShifter=gear, vEgo=v)


def test_force_offroad_parked_goes_offroad_without_prompt(monkeypatch):
  pytest.importorskip("pyray")
  from openpilot.selfdrive.ui.onroad import force_offroad_confirm as fc
  from cereal import car
  shown = []
  monkeypatch.setattr(fc, "show_force_offroad_confirm", lambda: shown.append(1) or True)
  park = car.CarState.GearShifter.park
  drive = car.CarState.GearShifter.drive
  for cs in (_cs(park, 0.0), _cs(drive, 0.0)):
    params = _Params(**{PARAM: True})
    assert fc.maybe_show_force_offroad_confirm(params, started=True, car_state=cs) is False
    assert params.get_bool(CONFIRMED_PARAM) is True
  assert shown == []
  # Rolling in Drive: the Yes/No is shown and nothing is confirmed yet.
  params = _Params(**{PARAM: True})
  assert fc.maybe_show_force_offroad_confirm(params, started=True, car_state=_cs(drive, 8.0)) is True
  assert shown == [1]
  assert params.get_bool(CONFIRMED_PARAM) is False


def test_curve_follow_forced_off_even_with_the_param_active():
  from openpilot.common import nap_release
  from openpilot.selfdrive.controls.lib import curve_follow as cf
  assert nap_release.CURVE_FOLLOW_ENABLED is False

  class _P:
    def get(self, key, return_default=False):
      return 2
  assert cf.read_curve_follow_mode(_P()) == cf.MODE_OFF


def test_sight_cap_log_is_off_on_release():
  from openpilot.selfdrive.controls.lib.sight_cap import MODE_OFF, read_sight_cap_mode
  assert read_sight_cap_mode(_Params(NAPSightCap=1)) == MODE_OFF


def test_obstacle_brake_log_is_off_on_release():
  from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
  planner = SimpleNamespace(_frame=0, _params=_Params(NAPObstacleBrake=True))
  assert LongitudinalPlanner._obstacle_brake_log(planner, SimpleNamespace()) == (False, 0.0, 0)


def test_camera_cone_confirm_log_is_off_on_release():
  text = (ROOT / "selfdrive/pathobstacled/pathobstacled.py").read_text()
  assert "if cone is None or not nap_release.LOG_ONLY_EXTRAS:" in text


# --- newer roundabout work is off on release (Dec 1) --------------------------------------------------------
# Release keeps roundabout yield (#290), MAX restore once the ring hint clears (#289) and the map ring speed
# ease at the fixed 140 m onset. Each test checks the release state, then lifts the switch to prove the
# test would see the newer behavior.
_RB_FLAGS = ("TRUNK_RING_ENABLED", "RING_EXIT_HOLD_ENABLED", "RING_SPEED_ONSET_ENABLED",
             "RING_EXIT_GATE_ENABLED", "RING_MAP_V4_ENABLED")


def _lift(monkeypatch, *flags):
  for flag in flags:
    monkeypatch.setattr(nap_release, flag, True)


def test_newer_roundabout_flags_are_off_on_release():
  for flag in _RB_FLAGS:
    assert getattr(nap_release, flag) is False, flag


def test_trunk_rings_stay_suppressed(monkeypatch, tmp_path):
  from openpilot.selfdrive.mapd.tests.test_roundabout import _db_with_ring_and_approach, _offset
  from openpilot.selfdrive.nap.roundabout.trunk_ring import GATE_BLOCK, GATE_OPEN, GATE_TOUCH, trunk_ring_gate
  for hw in ("motorway", "motorway_link", "trunk", "trunk_link"):
    assert trunk_ring_gate(hw) == GATE_BLOCK
  assert trunk_ring_gate("primary") == GATE_OPEN
  db, west_lat, west_lon = _db_with_ring_and_approach(tmp_path, tagged=True)
  qlat, qlon = _offset(west_lat, west_lon, 270.0, 90.0)
  assert not db.find_roundabout(qlat, qlon, bearing_deg=90.0, current_highway="trunk").approaching
  assert db.find_roundabout(qlat, qlon, bearing_deg=90.0, current_highway="residential").approaching
  _lift(monkeypatch, "TRUNK_RING_ENABLED")
  assert trunk_ring_gate("trunk") == GATE_TOUCH
  db.close()


def test_ring_exit_hold_is_off(monkeypatch):
  import math
  from openpilot.selfdrive.nap.roundabout.ring_exit import RingExitHold, leaving_ring

  def run():
    hold, out = RingExitHold(), False
    for _ in range(15):
      out = hold.update(True, True, 60.0, 0.1)
    for _ in range(5):
      out = hold.update(True, True, 0.0, 0.1)
    return out

  lat0, lon0, r = 45.0, -95.0, 20.0
  ring = [(lat0 + math.degrees(r * math.sin(a) / 6371000.0),
           lon0 + math.degrees(r * math.cos(a) / (6371000.0 * math.cos(math.radians(lat0)))))
          for a in [i * 2.0 * math.pi / 16 for i in range(17)]]
  car_lon = lon0 + math.degrees(30.0 / (6371000.0 * math.cos(math.radians(lat0))))
  assert run() is False
  assert leaving_ring(lat0, car_lon, 90.0, ring) is False
  _lift(monkeypatch, "RING_EXIT_HOLD_ENABLED")
  assert run() is True
  assert leaving_ring(lat0, car_lon, 90.0, ring) is True


def test_ring_exit_hold_is_not_wired_around_the_switch():
  for path, needle in (("selfdrive/nap/roundabout/ring_exit.py", "nap_release.RING_EXIT_HOLD_ENABLED"),
                       ("selfdrive/nap/roundabout/trunk_ring.py", "nap_release.TRUNK_RING_ENABLED")):
    assert needle in (ROOT / path).read_text()


def test_ring_onset_is_the_fixed_140m_law(monkeypatch):
  from openpilot.selfdrive.mapd.roundabout import (
    RB_A_FLOOR_MS2, RB_A_FLOOR_V_MS, RB_DECEL_D_MIN_M, RoundaboutHint, rb_decel_onset_m, roundabout_decel_ms2,
    roundabout_ease_v_ms, roundabout_target_ms)
  v = 25.0
  hint = RoundaboutHint(approaching=True, distance_m=200.0, speed_limit_ms=8.0)
  target = roundabout_target_ms(hint.speed_limit_ms)
  assert rb_decel_onset_m(v) == 140.0
  # Flat ring target (no speed-based MAX ramp).
  assert roundabout_ease_v_ms(hint, v, 0.0) == pytest.approx(target)
  # Pre-#314 decel law: -2.0 floor, no profile buffer, Willmar floor from 40 mph.
  d = max(hint.distance_m, RB_DECEL_D_MIN_M)
  a = max(-2.0, min(0.0, (target * target - v * v) / (2.0 * d)))
  if v >= RB_A_FLOOR_V_MS:
    a = min(a, RB_A_FLOOR_MS2)
  assert roundabout_decel_ms2(hint, v) == pytest.approx(a)
  fast = RoundaboutHint(approaching=True, distance_m=60.0, speed_limit_ms=8.0)
  assert roundabout_decel_ms2(fast, 29.0) < -1.0  # the pre-#314 law may go past the new -1.0 cap
  _lift(monkeypatch, "RING_SPEED_ONSET_ENABLED")
  assert rb_decel_onset_m(v) > 140.0
  assert roundabout_ease_v_ms(hint, v, 0.0) > target
  assert roundabout_decel_ms2(fast, 29.0) >= -1.0 - 1e-9


def test_ring_funnel_does_not_latch_out_to_450m(monkeypatch, tmp_path):
  from openpilot.selfdrive.mapd.tests.test_roundabout import _db_with_ring_and_approach, _offset
  db, west_lat, west_lon = _db_with_ring_and_approach(tmp_path, tagged=True)
  near = _offset(west_lat, west_lon, 270.0, 135.0)
  far = _offset(west_lat, west_lon, 270.0, 180.0)
  assert db.find_roundabout(*near, bearing_deg=90.0).approaching
  assert db.find_roundabout(*far, bearing_deg=90.0).approaching is False  # no latch past 140 m
  _lift(monkeypatch, "RING_SPEED_ONSET_ENABLED")
  assert db.find_roundabout(*near, bearing_deg=90.0).approaching
  assert db.find_roundabout(*far, bearing_deg=90.0).approaching  # latched
  db.close()


def test_ring_exit_target_is_the_pre_314_rule(monkeypatch):
  from openpilot.common.constants import CV
  from openpilot.selfdrive.car.card import _ring_exit_target_ms
  hold = SimpleNamespace(sticky_set_kph=None, held_max_kph=None, policy_kph=30.0 * CV.MPH_TO_KPH)
  detect = 40.0 * CV.MPH_TO_MS
  assert _ring_exit_target_ms(hold, None, None, detect) == pytest.approx(30.0 * CV.MPH_TO_MS)
  _lift(monkeypatch, "RING_SPEED_ONSET_ENABLED")
  assert _ring_exit_target_ms(hold, None, None, detect) == pytest.approx(detect)


def test_ring_exit_blinker_gate_is_off(monkeypatch):
  from openpilot.selfdrive.mapd.roundabout import RingExitGate, RoundaboutHint

  def run():
    gate = RingExitGate()
    hint = RoundaboutHint(on_roundabout=True, speed_limit_ms=8.0, way_id=7)
    for _ in range(20):
      gate.update(hint, False, 0.05, 0.1)
    return any(gate.update(hint, True, 0.015, 0.1) for _ in range(20))

  assert run() is False  # release: MAX restores once the ring hint clears (#289)
  _lift(monkeypatch, "RING_EXIT_GATE_ENABLED")
  assert run() is True


def test_ring_latched_param_ignores_the_map_on_release(monkeypatch):
  from openpilot.selfdrive.controls.lib.roundabout_guide import RoundaboutAssist
  seen = []
  me = SimpleNamespace(latched=False, _latched_param=False, params=SimpleNamespace(put_bool=lambda k, v: seen.append(v)))
  RoundaboutAssist._sync_latched_param(me, on_ring=True)
  assert seen == []
  _lift(monkeypatch, "RING_EXIT_GATE_ENABLED")
  RoundaboutAssist._sync_latched_param(me, on_ring=True)
  assert seen == [True]


def test_card_exit_restore_rate_is_off_on_release():
  text = (ROOT / "selfdrive/car/card.py").read_text()
  assert "if not nap_release.RING_EXIT_GATE_ENABLED:\n        self._rb_restoring = False" in text
  planner = (ROOT / "selfdrive/controls/lib/longitudinal_planner.py").read_text()
  assert "if not nap_release.RING_SPEED_ONSET_ENABLED:\n        a_rb_jl = float(a_rb_plan)" in planner


def test_ring_advisory_and_mini_rings_are_off(monkeypatch, tmp_path):
  from openpilot.selfdrive.mapd.osm_db import OsmSpeedLimitDB
  from openpilot.selfdrive.mapd.roundabout_map import ROLE_RING, mini_roundabout_way, roundabout_rows
  ring = {"way_id": 1, "tags": {"highway": "tertiary", "junction": "roundabout", "maxspeed": "30 mph",
                                "maxspeed:advisory": "15 mph"},
          "node_ids": list(range(100, 109)),
          "coords": [(45.0 + 0.0002 * math.sin(a), -95.0 + 0.0003 * math.cos(a)) for a in [i * math.pi / 4 for i in range(9)]]}
  def mph():
    return [r for r in roundabout_rows([ring]) if r["role"] == ROLE_RING][0]["maxspeed_ms"] / 0.44704

  assert mph() == pytest.approx(30.0, abs=0.1)
  lat, lon = 45.12, -95.04
  mini = mini_roundabout_way(555, lat, lon, {"highway": "mini_roundabout"})
  road = {"way_id": 3, "tags": {"highway": "residential"}, "node_ids": [554, 555, 556],
          "coords": [(lat - 0.001, lon), (lat, lon), (lat + 0.001, lon)]}
  path = str(tmp_path / "pack.sqlite")
  con = OsmSpeedLimitDB.create(path)
  OsmSpeedLimitDB.insert_way(con, 3, "Main", "residential", 11.0, road["coords"], junction="")
  for r in roundabout_rows([mini, road]):
    OsmSpeedLimitDB.insert_rb_way(con, r)
  OsmSpeedLimitDB.recount_rb_ways(con)
  con.commit()
  con.close()
  db = OsmSpeedLimitDB(path)
  assert db.open()
  qlat = lat - 0.0008
  assert not db.find_roundabout(qlat, lon, 0.0, current_highway="residential").approaching
  _lift(monkeypatch, "RING_MAP_V4_ENABLED")
  assert mph() == pytest.approx(15.0, abs=0.1)
  assert db.find_roundabout(qlat, lon, 0.0, current_highway="residential").approaching
  db.close()
