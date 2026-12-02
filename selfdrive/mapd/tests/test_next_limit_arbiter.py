"""One arbiter for the current AND the next limit (Dec 2 2026).

Dec 1 2026, County Road 31 / 80th Avenue NE (tagged 55, Tesla map 30): the current limit
fell back to OSM 55 (> 20 mph rule) while the lookahead read the Tesla-learned 30 sections
as upcoming drops and slewed MAX 55 -> 33 over and over. Learned values choose_current
would reject must not create lookahead events either.
"""
import pytest

from openpilot.selfdrive.mapd.limit_source import (FALLBACK_DIFF_MPH, SOURCE_OSM_FALLBACK, arbitrated_learned,
                                                    choose_current, over_fallback_diff)
from openpilot.selfdrive.mapd.osm_db import OsmSpeedLimitDB
from openpilot.selfdrive.mapd.speed_overrides import MPH_TO_MS, SpeedOverrides, effective_next
from openpilot.selfdrive.mapd.tests.test_speed_override_sections import mk_db, pt, way_at, yes

MPH = MPH_TO_MS


def learned_rows(rows):
  """learned(way_id, s) over {way_id: [(s0, s1, mph)]} like TeslaLearned.limit_ms (m/s or None)."""
  def fn(way_id, s):
    if s is None:
      return None
    for s0, s1, mph in rows.get(int(way_id), ()):
      if s0 <= s < s1:
        return mph * MPH
    return None
  return fn


def next_at(db, x, learned, osm_next=None, bearing=90.0, o=None, tagged=True):
  w = way_at(db, x)
  lat, lon = pt(x)
  o = o or SpeedOverrides("/nonexistent/none.json")
  ms = o.limit_ms(w["way_id"], bearing, lat, lon, w["coords"])
  cur = ms if ms is not None else w["maxspeed_ms"]
  osm = None if osm_next is None else (osm_next[0] * MPH, osm_next[1])
  r = effective_next(o.entries, db, w["way_id"], w["coords"], lat, lon, bearing, cur, ms is not None, osm, learned=learned)
  return None if r is None else (round(r[0] / MPH), r[1])


def tagged_fn(db):
  return db.way_tagged_mph


def test_over_fallback_diff_threshold():
  assert FALLBACK_DIFF_MPH == 20
  assert over_fallback_diff(30, 55) is True       # 25 over
  assert over_fallback_diff(35, 55) is False      # exactly 20
  assert over_fallback_diff(75, 55) is False
  assert over_fallback_diff(76, 55) is True       # higher counts too, as choose_current does
  assert over_fallback_diff(30, 0) is False       # estimated / unknown OSM never triggers
  assert over_fallback_diff(30, 55, fallback_on=False) is False


def test_choose_current_unchanged_by_refactor():
  assert choose_current(None, 30, 55 * MPH, osm_tagged_mph=55)[1] == SOURCE_OSM_FALLBACK
  assert choose_current(None, 35, 55 * MPH, osm_tagged_mph=55)[1] == "tesla"
  assert choose_current(None, 0, 55 * MPH, 30 * MPH, osm_tagged_mph=55)[1] == SOURCE_OSM_FALLBACK
  assert choose_current(None, 30, 55 * MPH, fallback_on=False, osm_tagged_mph=55)[1] == "tesla"
  assert choose_current(None, 30, 55 * MPH, osm_tagged_mph=0)[1] == "tesla"


@pytest.mark.parametrize("learned_mph", range(5, 90, 5))
@pytest.mark.parametrize("tagged", [0, 25, 30, 45, 55, 65])
@pytest.mark.parametrize("fallback_on", [True, False])
def test_same_decision_as_choose_current(learned_mph, tagged, fallback_on):
  """The lookahead accepts a learned value iff choose_current would publish it as the current limit."""
  osm_ms = (tagged or 55) * MPH
  cur_src = choose_current(None, 0, osm_ms, learned_mph * MPH, fallback_on=fallback_on, osm_tagged_mph=tagged)[1]
  fn = arbitrated_learned(lambda w, s: learned_mph * MPH, lambda w: tagged, fallback_on=fallback_on)
  assert (fn(1, 0.0) is not None) == (cur_src == "tesla_learned")


def test_prefer_osm_ignores_learned_like_the_current_limit():
  assert choose_current(None, 0, 55 * MPH, 45 * MPH, prefer_osm=True, osm_tagged_mph=55)[1] is None
  assert arbitrated_learned(lambda w, s: 45 * MPH, lambda w: 55, prefer_osm=True) is None


def test_no_learned_is_none_and_rows_are_never_modified():
  assert arbitrated_learned(None, lambda w: 55) is None
  rows = {7: [(0, 100, 30)]}
  inner = learned_rows(rows)
  fn = arbitrated_learned(inner, lambda w: 55)
  assert fn(7, 50.0) is None and inner(7, 50.0) == 30 * MPH     # filtered view only
  assert rows == {7: [(0, 100, 30)]}
  assert fn(7, None) is None and fn(8, 5.0) is None


def test_way_tagged_mph(tmp_path):
  path = str(tmp_path / "osm.db")
  con = OsmSpeedLimitDB.create(path)
  c = [pt(0), pt(100), pt(200)]
  OsmSpeedLimitDB.insert_way(con, 1, "A", "tertiary", 55 * MPH, c)
  OsmSpeedLimitDB.insert_way(con, 2, "B", "tertiary", 55 * MPH, c, estimated=True)
  OsmSpeedLimitDB.insert_way(con, 3, "C", "residential", 0.0, c)
  con.commit()
  con.close()
  db = OsmSpeedLimitDB(path)
  assert db.open()
  assert db.way_tagged_mph(1) == 55
  assert db.way_tagged_mph(2) == 0      # state default, never triggers the fallback
  assert db.way_tagged_mph(3) == 0
  assert db.way_tagged_mph(99) == 0
  db.close()
  assert db.way_tagged_mph(1) == 0


def test_phantom_learned_30_on_tagged_55_makes_no_next_event(tmp_path):
  # County Road 31: tagged 55 for 3 km, Tesla-learned 30 on two stretches ahead
  db = mk_db(tmp_path, [(0, 1500, 55, False), (1500, 3000, 55, True)], name="County Road 31")
  w0, w1 = way_at(db, 100)["way_id"], way_at(db, 2000)["way_id"]
  rows = {w0: [(800, 1100, 30)], w1: [(100, 400, 30)]}
  raw = learned_rows(rows)
  # before: 30 is 700 m... a next-30 event the current limit would never adopt
  m = next_at(db, 400, raw)
  assert m is not None and m[0] == 30
  arb = arbitrated_learned(raw, tagged_fn(db))
  assert next_at(db, 400, arb) is None
  assert next_at(db, 1400, arb) is None
  # the learned row under the car does not make the following 55 a "next" either
  assert next_at(db, 900, raw) is not None and next_at(db, 900, arb) is None


def test_learned_within_20_mph_still_drives_the_lookahead(tmp_path):
  # tagged 55, learned 40 (15 off): choose_current publishes it, so the lookahead keeps it
  db = mk_db(tmp_path, [(0, 3000, 55, False)])
  wid = way_at(db, 100)["way_id"]
  arb = arbitrated_learned(learned_rows({wid: [(1500, 2500, 40)]}), tagged_fn(db))
  m = next_at(db, 1000, arb)
  assert m is not None and m[0] == 40 and abs(m[1] - 500) <= 10


def test_real_osm_town_drop_still_a_next_event(tmp_path):
  # tagged 55 -> 30 town zone: a plain OSM change comes through osm_next, with or without the arbiter
  db = mk_db(tmp_path, [(0, 1500, 55, False), (1500, 3000, 30, False)])
  wid = way_at(db, 100)["way_id"]
  arb = arbitrated_learned(learned_rows({wid: [(900, 1000, 30)]}), tagged_fn(db))   # a phantom on top
  assert next_at(db, 1000, arb, osm_next=(30, 500)) == (30, 500)
  assert next_at(db, 1000, None, osm_next=(30, 500)) == (30, 500)


def test_learned_matching_a_real_town_drop_is_kept_where_tagged_agrees(tmp_path):
  # tagged 30 in town: learned 30 agrees with OSM there, so it stays a valid lookahead value
  db = mk_db(tmp_path, [(0, 1500, 55, False), (1500, 3000, 30, False)])
  w1 = way_at(db, 2000)["way_id"]
  arb = arbitrated_learned(learned_rows({w1: [(0, 1500, 30)]}), tagged_fn(db))
  assert arb(w1, 100.0) == 30 * MPH


def test_confirmed_sign_sections_still_win(tmp_path):
  db = mk_db(tmp_path, [(0, 3000, 55, False)], name="County Road 31")
  wid = way_at(db, 100)["way_id"]
  o = SpeedOverrides(str(tmp_path / "o.json"))
  yes(o, db, 1200, 45, 90.0, 1)       # a Justin-approved 45 sign at x=1200
  rows = {wid: [(800, 1100, 30)]}      # Tesla-learned 30 just before the sign
  arb = arbitrated_learned(learned_rows(rows), tagged_fn(db))
  m_raw = next_at(db, 700, learned_rows(rows), o=o)
  assert m_raw is not None and m_raw[0] == 30 and abs(m_raw[1] - 100) <= 10   # old: phantom 30 first
  m_arb = next_at(db, 700, arb, o=o)
  assert m_arb is not None and m_arb[0] == 45 and abs(m_arb[1] - 500) <= 10   # sign section still reported
  # no learned at all: identical to the arbitrated result
  assert next_at(db, 700, None, o=o) == m_arb
