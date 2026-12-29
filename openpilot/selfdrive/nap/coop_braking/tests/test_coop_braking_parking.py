"""Parking-lot / off-road / stall pull-in guard for from-stop co-op release."""
from types import SimpleNamespace

import pytest

from opendbc.car.tesla.values import CruiseButtons
from openpilot.selfdrive.nap.coop_braking import coop_braking as cb
from openpilot.selfdrive.nap.coop_braking.tests.test_coop_braking import MPH, Sim, _install, set_lead  # noqa: F401


def set_map(*, seen=True, alive=True, valid=True, db=True, lat=45.3, lon=-95.6,
            highway="residential", way=12345, dist=2.0, ring=False):
  cb._map.update(seen=seen, alive=alive, valid=valid, db=db, lat=lat, lon=lon,
                 highway=highway, way=way, dist=dist, ring=ring)


def stop_behind_lead():
  s = Sim(set_mph=35.0, v_mph=12.0)
  set_lead(v_lead=0.0, v_rel=0.0, d_rel=4.0, model_prob=0.96)
  s.step(50, brake=True, v_mph=0.0)
  assert s.coop.paused
  return s


def test_service_road_blocks_from_stop_resume():
  s = stop_behind_lead()
  set_map(highway="service")
  s.step(1, brake=False)
  assert s.coop.park_hold and not s.eng.enableLongControl
  set_lead(v_lead=2.0, v_rel=2.0, d_rel=6.0, model_prob=0.96)
  s.step(30, brake=False)
  assert not s.eng.enableLongControl


@pytest.mark.parametrize("hw", ["service", "track", "living_street", "footway", "path", "pedestrian"])
def test_parking_and_non_road_classes_block(hw):
  s = stop_behind_lead()
  set_map(highway=hw)
  s.step(1, brake=False)
  assert s.coop.park_hold and not s.eng.enableLongControl


def test_unmatched_with_live_gps_and_db_blocks():
  s = stop_behind_lead()
  set_map(valid=False, way=0)
  s.step(1, brake=False)
  assert s.coop.park_hold and not s.eng.enableLongControl


def test_far_from_road_centerline_blocks():
  s = stop_behind_lead()
  set_map(dist=20.0)
  s.step(1, brake=False)
  assert s.coop.park_hold and not s.eng.enableLongControl


def test_exactly_15m_does_not_block():
  s = stop_behind_lead()
  set_map(dist=15.0)
  s.step(1, brake=False)
  assert not s.coop.park_hold and s.coop.lead_hold


@pytest.mark.parametrize("hw", ["motorway", "trunk", "primary", "secondary", "tertiary", "residential"])
def test_normal_road_arms_lead_hold(hw):
  s = stop_behind_lead()
  set_map(highway=hw)
  s.step(1, brake=False)
  assert not s.coop.park_hold and s.coop.lead_hold


def test_roundabout_hint_without_match_does_not_block():
  s = stop_behind_lead()
  set_map(valid=False, way=0, ring=True)
  s.step(1, brake=False)
  assert not s.coop.park_hold and s.coop.lead_hold


def test_sharp_turn_into_stop_blocks_even_if_gps_snapped_to_street():
  s = Sim(set_mph=35.0, v_mph=10.0)
  set_lead(v_lead=0.0, v_rel=0.0, d_rel=4.0, model_prob=0.96)
  set_map(highway="residential", dist=2.0)
  s.step(20, brake=True, v_mph=8.0, angle=120.0)
  s.step(20, brake=True, v_mph=0.0, angle=0.0)
  s.step(1, brake=False)
  assert s.coop.park_hold and not s.eng.enableLongControl


def test_park_hold_ends_on_stalk_set():
  s = stop_behind_lead()
  set_map(highway="service")
  s.step(1, brake=False)
  assert s.coop.park_hold
  s.step(1, brake=False, button=CruiseButtons.MAIN)
  s.step(3, brake=False)
  assert not s.coop.park_hold


def test_note_map_reads_card_submaster():
  d = SimpleNamespace(dbLoaded=True, latitude=45.3, longitude=-95.6, highway="service",
                      wayId=99, matchDistance=3.0, onRoundabout=False, approachingRoundabout=False)

  class _SM:
    seen = {"liveMapDataNAP": True}
    alive = {"liveMapDataNAP": True}
    valid = {"liveMapDataNAP": True}
    def __getitem__(self, k):
      return d

  cb.note_map(_SM())
  assert cb.map_parking_or_offroad()
