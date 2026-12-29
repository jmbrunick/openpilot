"""A turn onto another road ends a held Tesla limit; dropouts on the same road keep 10 s."""
import math
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.ev.map_personal.store import PersonalMapStore
from openpilot.selfdrive.ev.map_personal.unified import UnifiedMapReader
from openpilot.selfdrive.mapd.limit_source import choose_current, manual_confirmed
from openpilot.selfdrive.mapd.map_speed_policy import map_source_for
from openpilot.selfdrive.mapd.osm_db import OsmSpeedLimitDB, SpeedLimitMatch
from openpilot.selfdrive.mapd.overpass import resolve_way_speed
from openpilot.selfdrive.mapd.speed_overrides import MPH_TO_MS, SpeedOverrides
from openpilot.selfdrive.mapd.tesla_limit import MapdTeslaHook, TeslaLimitFusion, TeslaPrimary

M = MPH_TO_MS
LAT0, LON0 = 45.3150, -95.6000


def xy(east: float, north: float) -> tuple[float, float]:
  return (LAT0 + north / 111320.0, LON0 + east / (111320.0 * math.cos(math.radians(LAT0))))


START = (1, "US 12", "primary", (-600, 0), (0, 0))
SPLIT = (2, "West US 12", "primary", (0, 0), (600, 0))
CROSS = (3, "Main Street", "residential", (0, 0), (0, 600))
EAST = ((-30, 0), 90.0)
NORTH = ((0, 30), 0.0)


class Drive:
  def __init__(self, tmp_path, tags=None, cross=CROSS, split=SPLIT):
    self.tmp_path = tmp_path
    tags = {"maxspeed": "35 mph"} if tags is None else tags
    path = str(tmp_path / "osm.db")
    con = OsmSpeedLimitDB.create(path)
    for road in (START, split, cross):
      wid, name, hw, a, b = road
      coords = [xy(*a), xy(*b)]
      if wid == cross[0]:
        limit, src = resolve_way_speed({"highway": hw, **tags}, coords, fill_unmarked=True)
      else:
        limit, src = 60 * M, "osm"
      OsmSpeedLimitDB.insert_way(con, wid, name, hw, limit, coords, estimated=src != "osm")
    con.commit()
    con.close()
    self.db = OsmSpeedLimitDB(path)
    assert self.db.open()
    self.o_path = str(tmp_path / "overrides.json")
    self.overrides = SpeedOverrides(self.o_path)
    self.f = TeslaLimitFusion()
    self.p = TeslaPrimary()
    self.hook = SimpleNamespace(primary=self.p, primary_on=True, reader=SimpleNamespace(fusion=self.f))
    self.t = 0.0

  def match(self, road):
    w = self.db.way_info(road[0])
    est = road[0] == CROSS[0] and self.cross_default
    return SpeedLimitMatch(speed_limit_ms=float(w["maxspeed_ms"]), way_id=road[0], road_name=road[1],
                           highway=road[2], distance_m=0.0, coords=tuple(w["coords"]), estimated=est)

  cross_default = False

  def step(self, t, tesla, road=START, pos=EAST, conf=None):
    self.t = t
    self.f.add_base(t, tesla, (99 if tesla > 0 else 0) if conf is None else conf)
    m = self.match(road)
    (east, north), bearing = pos
    lat, lon = xy(east, north)
    held = MapdTeslaHook.primary_mph(self.hook, t, (m.road_name, m.highway),
                                     road_context=(m, lat, lon, bearing, self.db))
    saved = self.overrides.limit_ms(int(m.way_id), bearing, lat, lon, m.coords)
    raw = int(round(m.speed_limit_ms / M))
    cur, src, _ = choose_current(saved, held, m.speed_limit_ms, None, fallback_on=False,
                                 osm_tagged_mph=0 if m.estimated else raw, osm_estimated=m.estimated)
    return held, round(cur / M), src or map_source_for(m.estimated)

  def start(self, tesla=55):
    for i in range(9):
      self.step(round(i * 0.5, 1), tesla)
    assert self.p.last_mph == tesla
    return self.t

  def save_stalk(self, mph, seq=1.0, at=(0, 20)):
    lat, lon = xy(*at)
    c = manual_confirmed({"mph": mph, "seq": seq, "forward_only": True}, CROSS[0], lat, lon, 0.0)
    return self.overrides.consume(c, self.match(CROSS), 0.0, seq, way_coords=self.db.way_coords, db=self.db)


def make_drive(tmp_path, default=False, highway="residential", **kw):
  if default:
    cross = (CROSS[0], CROSS[1], highway, CROSS[3], CROSS[4])
    d = Drive(tmp_path, tags={}, cross=cross, **kw)
    d.cross_default = True
    return d, cross
  return Drive(tmp_path, **kw), CROSS


def test_same_road_dropout_holds_10_seconds(tmp_path):
  d, _ = make_drive(tmp_path)
  t0 = d.start()
  for dt in (0.5, 3.0, 6.0, 9.0, 10.0):
    assert d.step(t0 + dt, 0) == (55, 55, "tesla")
  assert d.step(t0 + 10.5, 0) == (0, 60, "osm")


def test_turn_onto_new_road_with_blank_tesla_uses_new_osm_at_once(tmp_path):
  d, cross = make_drive(tmp_path)
  t0 = d.start()
  assert d.step(t0 + 0.5, 0) == (55, 55, "tesla")
  assert d.step(t0 + 1.0, 0, cross, NORTH) == (0, 35, "osm")
  assert d.step(t0 + 1.5, 0, cross, NORTH) == (0, 35, "osm")


@pytest.mark.parametrize("highway, expected", [("residential", 30), ("primary", 55)])
def test_new_road_without_osm_tag_uses_road_type_default(tmp_path, highway, expected):
  d, cross = make_drive(tmp_path, default=True, highway=highway)
  t0 = d.start(tesla=50)
  assert d.step(t0 + 0.5, 0, cross, NORTH) == (0, expected, "osm_default")


@pytest.mark.parametrize("split", [
  SPLIT,
  (2, "US 12", "primary", (600, 0), (0, 0)),       # same road digitized the other way
  (2, "", "primary", (600, 0), (0, 0)),            # unnamed continuation
  (2, "Atlantic Avenue", "primary", (0, 0), (600, 0)),
])
def test_way_split_on_same_road_same_heading_keeps_hold(tmp_path, split):
  d, _ = make_drive(tmp_path, split=split)
  t0 = d.start()
  for dt, jitter in ((0.5, 88.0), (2.0, 95.0), (5.0, 85.0), (9.5, 92.0)):
    assert d.step(t0 + dt, 0, split, ((30, 2), jitter)) == (55, 55, "tesla")
  assert d.step(t0 + 10.5, 0, split, ((100, 0), 90.0))[0] == 0


def test_gps_jitter_or_cross_street_snap_keeps_hold(tmp_path):
  d, cross = make_drive(tmp_path)
  t0 = d.start()
  # heading jitter while still matched to the same road
  assert d.step(t0 + 0.5, 0, START, ((-5, 3), 150.0))[0] == 55
  assert d.step(t0 + 1.0, 0)[0] == 55
  # map snaps to a cross street, car still driving straight
  assert d.step(t0 + 1.5, 0, cross, ((0, 2), 92.0))[0] == 55
  assert d.step(t0 + 2.0, 0)[0] == 55


def test_turn_without_car_heading_debounces_one_cycle(tmp_path):
  d, cross = make_drive(tmp_path)
  t0 = d.start()
  stopped = ((0, 30), None)
  assert d.step(t0 + 0.5, 0, cross, stopped)[0] == 55
  assert d.step(t0 + 1.0, 0, cross, stopped) == (0, 35, "osm")


@pytest.mark.parametrize("value", [40, 45])
def test_new_nonzero_tesla_value_takes_over(tmp_path, value):
  d, cross = make_drive(tmp_path)
  t0 = d.start()
  assert d.step(t0 + 0.5, 0, cross, NORTH) == (0, 35, "osm")
  out = None
  for i in range(2, 12):
    out = d.step(t0 + i * 0.5, value, cross, NORTH)
  assert out == (value, value, "tesla")


def test_tesla_value_debouncing_during_turn_is_unchanged(tmp_path):
  d, cross = make_drive(tmp_path)
  t0 = d.start(tesla=45)
  assert d.step(t0 + 0.5, 40, cross, NORTH) == (45, 45, "tesla")
  out = None
  for i in range(2, 10):
    out = d.step(t0 + i * 0.5, 40, cross, NORTH)
  assert out == (40, 40, "tesla")


@pytest.mark.parametrize("default", [False, True])
@pytest.mark.parametrize("kind", ["stalk", "sign"])
def test_saved_override_on_new_road_beats_fill(tmp_path, default, kind):
  d, cross = make_drive(tmp_path, default=default)
  if kind == "stalk":
    assert d.save_stalk(45) is not None
  else:
    lat, lon = xy(0, 20)
    assert d.overrides.consume({"mph": 45, "seq": 1.0, "way_id": cross[0], "heading": 0.0,
                                "lat": lat, "lon": lon, "sign_lat": lat, "sign_lon": lon},
                               d.match(cross), 0.0, 1.0, way_coords=d.db.way_coords, db=d.db) is not None
  d.overrides = SpeedOverrides(d.o_path)     # saved from an earlier drive
  t0 = d.start()
  assert d.step(t0 + 0.5, 0, cross, NORTH) == (0, 45, "sign")


@pytest.mark.parametrize("default", [False, True])
def test_stalk_commit_after_turn_becomes_the_limit(tmp_path, default):
  d, cross = make_drive(tmp_path, default=default)
  t0 = d.start()
  fill = (0, 30, "osm_default") if default else (0, 35, "osm")
  assert d.step(t0 + 0.5, 0, cross, NORTH) == fill
  assert d.save_stalk(40, at=(0, 25)) is not None
  assert d.step(t0 + 1.0, 0, cross, NORTH) == (0, 40, "sign")
  assert d.step(t0 + 12.0, 0, cross, ((0, 80), 0.0)) == (0, 40, "sign")
  d.overrides = SpeedOverrides(d.o_path)
  assert d.step(t0 + 12.5, 0, cross, ((0, 90), 0.0)) == (0, 40, "sign")


@pytest.mark.parametrize("default", [False, True])
def test_personal_layer_row_beats_fill(tmp_path, default):
  d, cross = make_drive(tmp_path, default=default)
  store = PersonalMapStore(str(tmp_path / "map_user.sqlite"))
  try:
    lat, lon = xy(0, 20)
    store.upsert_speed_override(way_id=cross[0], lat=lat, lon=lon, heading=0.0, mph=45,
                                raw={"v": 2, "way_id": cross[0], "heading": 0.0, "mph": 45, "both": True})
    t0 = d.start()
    held, _, _ = d.step(t0 + 0.5, 0, cross, NORTH)
    assert held == 0
    m = d.match(cross)
    lat, lon = xy(0, 30)
    got = UnifiedMapReader(None, store).resolve_speed_limit(
      way_id=cross[0], bin_idx=None, lat=lat, lon=lon, heading=0.0,
      tesla_live_val=held or None, osm_val=round(m.speed_limit_ms / M), coords=m.coords, db=d.db)
    assert got is not None and got.limit_val == 45 and got.source == "override"
  finally:
    store.close()
