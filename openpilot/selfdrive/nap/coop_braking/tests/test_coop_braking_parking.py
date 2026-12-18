"""Co-op braking from-stop release in a parking lot / off road / after a stall pull-in."""
from types import SimpleNamespace

import pytest

from opendbc.car.tesla.values import CruiseButtons
from openpilot.selfdrive.nap.coop_braking import coop_braking as cb
from openpilot.selfdrive.nap.coop_braking.tests.test_coop_braking import MPH, Sim
from openpilot.selfdrive.nap.coop_braking.tests.test_coop_braking_red_light import light

MAP_KEYS = dict(cb._map)


@pytest.fixture(autouse=True)
def _reset():
  cb._map.update(MAP_KEYS, seen=False)
  cb._stoplight.update(seen=False, enabled=False, gated=False, red=False, green=False, t=0.0)
  cb._stopmap.update(seen=False, active=False, dist=-1.0, t=0.0)
  cb._stopverify.update(seen=False, active=False, sign=False, t=0.0)
  yield
  cb._map.update(MAP_KEYS, seen=False)


def road(highway="residential", *, dist=3.0, way=12345, valid=True, alive=True, db=True,
         lat=45.12, lon=-95.04, ring=False):
  cb._map.update(seen=True, alive=alive, valid=valid, db=db, lat=lat, lon=lon,
                 highway=highway, way=way, dist=dist, ring=ring)


def unmatched(**kw):
  road("", dist=0.0, way=0, valid=False, **kw)


def stopped_coop_pause(angle=None):
  s = Sim(set_mph=35.0, v_mph=15.0)
  s.step(20, slowing=True)
  s.step(200, brake=True, v_mph=0.0, angle=angle)
  assert s.coop.paused
  return s


def test_service_road_blocks_from_stop_resume():
  s = stopped_coop_pause()
  road("service")
  s.step(1, brake=False)
  assert not s.eng.enableLongControl and s.eng.cruiseEnabled and s.eng.enableJustCC
  assert s.coop.park_hold
  assert s.set_mph() == pytest.approx(35.0)
  light(green=True)
  s.step(300, brake=False)
  assert not s.eng.enableLongControl  # never pulls away by itself


@pytest.mark.parametrize("hw", sorted(cb.PARK_HIGHWAYS))
def test_parking_and_non_road_classes_block(hw):
  s = stopped_coop_pause()
  road(hw)
  s.step(1, brake=False)
  assert not s.eng.enableLongControl and s.coop.park_hold


def test_unmatched_with_live_gps_and_db_blocks():
  s = stopped_coop_pause()
  unmatched()
  s.step(1, brake=False)
  assert not s.eng.enableLongControl and s.coop.park_hold


def test_far_from_road_centerline_blocks():
  s = stopped_coop_pause()
  road("residential", dist=18.0)
  s.step(1, brake=False)
  assert not s.eng.enableLongControl and s.coop.park_hold


def test_exactly_15m_does_not_block():
  s = stopped_coop_pause()
  road("residential", dist=15.0)
  s.step(1, brake=False)
  assert s.eng.enableLongControl


@pytest.mark.parametrize("hw", ["primary", "secondary", "residential", "tertiary", "motorway"])
def test_normal_road_resumes(hw):
  s = stopped_coop_pause()
  road(hw, dist=6.0)
  s.step(1, brake=False)
  assert s.eng.enableLongControl
  assert not s.coop.park_hold
  assert s.set_mph() == pytest.approx(35.0)


def test_roundabout_hint_without_match_does_not_block():
  s = stopped_coop_pause()
  road("", dist=0.0, way=0, valid=True, ring=True)
  s.step(1, brake=False)
  assert s.eng.enableLongControl


@pytest.mark.parametrize("setup", ["never_seen", "stale", "no_gps", "db_not_loaded"])
def test_missing_stale_or_no_gps_does_not_block(setup):
  s = stopped_coop_pause()
  if setup == "stale":
    unmatched(alive=False)  # mapd stopped publishing
  elif setup == "no_gps":
    unmatched(lat=0.0, lon=0.0)  # mapd zeroes the position without a fix
  elif setup == "db_not_loaded":
    unmatched(db=False)
  s.step(1, brake=False)
  assert s.eng.enableLongControl
  assert not s.coop.park_hold


def test_sharp_turn_into_stop_blocks_even_if_gps_snapped_to_street():
  s = Sim(set_mph=35.0, v_mph=15.0)
  s.step(20, slowing=True)
  s.step(150, brake=True, v_mph=4.0, angle=-130.0)  # turning into the stall
  s.step(100, brake=True, v_mph=0.0, angle=-20.0)  # straightened in the spot
  road("residential", dist=4.0)  # GPS snapped to the street beside the stall
  s.step(1, brake=False)
  assert not s.eng.enableLongControl and s.coop.park_hold
  assert s.coop.stop_peak_deg == pytest.approx(130.0)


def test_gentle_curve_before_stop_resumes():
  s = Sim(set_mph=35.0, v_mph=15.0)
  s.step(20, slowing=True)
  s.step(150, brake=True, v_mph=4.0, angle=40.0)
  s.step(100, brake=True, v_mph=0.0, angle=10.0)
  road("residential")
  s.step(1, brake=False)
  assert s.eng.enableLongControl and not s.coop.park_hold


def test_old_slow_turn_is_forgotten():
  s = Sim(set_mph=35.0, v_mph=15.0)
  s.step(20, slowing=True)
  s.step(50, brake=True, v_mph=4.0, angle=140.0)
  s.step(600, brake=True, v_mph=6.0, angle=5.0)  # 6 s slow straight rolling
  s.step(600, brake=True, v_mph=6.0, angle=5.0)  # 12 s total: the 140 deg peak is over 10 s old
  s.step(100, brake=True, v_mph=0.0)
  s.step(1, brake=False)
  assert s.eng.enableLongControl


def test_turn_above_approach_speed_does_not_count():
  s = Sim(set_mph=35.0, v_mph=30.0)
  s.step(20, slowing=True)
  s.step(50, v_mph=20.0, angle=150.0)  # fast turn, above 7 m/s
  s.step(200, brake=True, v_mph=0.0, angle=0.0)
  s.step(1, brake=False)
  assert s.eng.enableLongControl


def test_moving_release_unaffected():
  s = Sim(set_mph=60.0, v_mph=55.0)
  s.step(20, slowing=True)
  s.step(50, brake=True, v_mph=50.0)
  road("service")
  s.step(1, brake=False)
  assert s.eng.enableLongControl and not s.coop.park_hold


def test_moving_release_after_sharp_wheel_is_existing_exit_behavior():
  # Moving lift-off with the wheel past 45 deg already drops to steering-only (turn/exit rule).
  s = Sim(set_mph=40.0, v_mph=30.0)
  s.step(20, slowing=True)
  s.step(50, brake=True, v_mph=10.0, angle=120.0)
  road("service")
  s.step(1, brake=False)
  assert not s.coop.park_hold


def test_park_hold_ends_on_stalk_set():
  s = stopped_coop_pause()
  road("service")
  s.step(1, brake=False)
  assert s.coop.park_hold and not s.eng.enableLongControl
  s.step(1, brake=False, button=CruiseButtons.MAIN)
  s.step(3, brake=False)
  assert not s.coop.park_hold


def test_park_hold_overrides_red_light_green_go():
  s = stopped_coop_pause()
  unmatched()
  light(red=True)
  s.step(1, brake=False)
  assert s.coop.park_hold and not s.coop.red_hold
  light(red=False, green=True)
  s.step(5, brake=False)
  assert not s.eng.enableLongControl


def test_note_map_reads_card_submaster():
  d = SimpleNamespace(dbLoaded=True, latitude=45.1, longitude=-95.0, highway="Service",
                      wayId=77, matchDistance=2.0, onRoundabout=False, approachingRoundabout=False)
  class SM(SimpleNamespace):
    def __getitem__(self, k):
      return self.data[k]
  sm = SM(seen={"liveMapDataNAP": True}, alive={"liveMapDataNAP": True},
          valid={"liveMapDataNAP": True}, data={"liveMapDataNAP": d})
  cb.note_map(sm)
  assert cb.map_parking_or_offroad()
  sm.alive["liveMapDataNAP"] = False
  cb.note_map(sm)
  assert not cb.map_parking_or_offroad()


def test_speed_constants():
  assert cb.PARK_APPROACH_SPEED == 7.0 and cb.MOVING_SPEED == 2.0
  assert 4.0 * MPH < cb.PARK_APPROACH_SPEED
