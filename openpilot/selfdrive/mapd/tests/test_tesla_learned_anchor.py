"""Learned Tesla limits keep their position across OSM map updates."""
import json
import os
import sqlite3

import pytest

from openpilot.selfdrive.ev.map_backup.snapshot import write_map_snapshot
from openpilot.selfdrive.ev.map_personal import sync
from openpilot.selfdrive.mapd import tesla_learned as tl
from openpilot.selfdrive.mapd import tesla_learned_anchor as tla
from openpilot.selfdrive.mapd.limit_source import choose_current
from openpilot.selfdrive.mapd.osm_db import OsmSpeedLimitDB
from openpilot.selfdrive.mapd.speed_overrides import MPH_TO_MS, SpeedOverrides, along_way
from openpilot.selfdrive.mapd.tests.test_speed_override_sections import LAT0, LON0, M_PER_DEG_LON, pt


def make_db(tmp_path, ways, name="map.db", extra=()):
  """ways: (way id, start x, end x); start > end means digitized westward."""
  path = str(tmp_path / name)
  con = OsmSpeedLimitDB.create(path)
  for wid, a, b in ways:
    OsmSpeedLimitDB.insert_way(con, wid, "US 12", "primary", 55 * MPH_TO_MS,
                                [pt(a), pt((a + b) / 2), pt(b)])
  for wid, coords in extra:
    OsmSpeedLimitDB.insert_way(con, wid, "Frontage Rd", "residential", 35 * MPH_TO_MS, coords)
  con.commit()
  con.close()
  db = OsmSpeedLimitDB(path)
  assert db.open()
  return db


def locate(db, x):
  lat, lon = pt(x)
  for (wid,) in db._con.execute("SELECT way_id FROM ways WHERE name='US 12'").fetchall():
    c = db.way_coords(wid)
    xs = [(p[1] - LON0) * M_PER_DEG_LON for p in c]
    if min(xs) - 0.1 <= x <= max(xs) + 0.1:
      return int(wid), along_way(lat, lon, c)[0]
  raise AssertionError(x)


def drive(store, db, wall, value=45, x0=0, x1=600, west=False):
  xs = list(range(x0 + 5, x1, 10))
  if west:
    xs.reverse()
  for i, x in enumerate(xs):
    w, s = locate(db, x)
    lat, lon = pt(x)
    store.observe(w, s, value(x) if callable(value) else value, 55, 20.0, wall + i * 0.5,
                  position=(lat, lon, 270.0 if west else 90.0))
  store.observe(None, None, 0, 0, 0.0, wall + len(xs))


def learned(tmp_path, db, west=False, value=None):
  value = value or (lambda x: 45 if 100 <= x < 300 else 55)
  store = tl.TeslaLearned(str(tmp_path / "tesla_learned_limits.json"), drive="d1")
  store.load(db=db)
  drive(store, db, 1000.0, value, west=west)
  store.drive = "d2"
  drive(store, db, 5000.0, value, west=west)
  store.save(0.0, force=True)
  return store


def at(store, db, x):
  w, s = locate(db, x)
  v = store.limit_ms(w, s)
  return None if v is None else round(v / MPH_TO_MS)


def xpos(latlon):
  return (latlon[1] - LON0) * M_PER_DEG_LON


def reopen(store, db, drive_id="d3"):
  out = tl.TeslaLearned(store.path, drive=drive_id)
  out.load(db=db)
  return out


def test_new_rows_record_car_position_heading_and_section(tmp_path):
  db = make_db(tmp_path, [(1, 0, 600)])
  store = learned(tmp_path, db, west=True)
  r = store.rows[(1, 1)]
  p = tla.position(r)
  assert p is not None
  assert 100 <= xpos(p[:2]) < 200
  assert p[0] == pytest.approx(LAT0)
  assert p[2] == pytest.approx(270.0)
  assert xpos(p[3:5]) == pytest.approx(200, abs=0.5)
  assert xpos(p[5:7]) == pytest.approx(100, abs=0.5)
  assert p[9] == "car"
  assert reopen(store, db).rows == store.rows


@pytest.mark.parametrize("ways", [
  [(501, 0, 600)],                         # renumbered
  [(501, 0, 160), (502, 160, 230), (503, 230, 600)],  # split
  [(501, 600, 0)],                         # renumbered and reversed
  [(1, 600, 0)],                           # same id, reversed
  [(1, 0, 160), (502, 160, 600)],          # split, first piece keeps its id
])
def test_learned_rows_survive_renumber_and_split(tmp_path, ways):
  db = make_db(tmp_path, [(1, 0, 600)])
  store = learned(tmp_path, db)
  original = json.loads(open(store.path).read())
  db2 = make_db(tmp_path, ways, name="new.db")
  store2 = reopen(store, db2)
  for x in range(5, 600, 10):
    expected = 45 if 100 <= x < 300 else None
    assert at(store2, db2, x) == expected, x
  assert json.loads(open(store.path).read()) == original
  # The re-anchored section remains the same learned row on later drives and can retire.
  drive(store2, db2, 9000.0, 55)
  assert store2.rows == {}


def test_reanchored_inactive_row_promotes_on_next_drive(tmp_path):
  db = make_db(tmp_path, [(1, 0, 600)])
  store = tl.TeslaLearned(str(tmp_path / "l.json"), drive="d1")
  store.load(db=db)
  drive(store, db, 1000.0, lambda x: 45 if 100 <= x < 200 else 55)
  store.save(0.0, force=True)
  db2 = make_db(tmp_path, [(50, 0, 150), (51, 150, 600)], name="new.db")
  store2 = reopen(store, db2)
  drive(store2, db2, 5000.0, lambda x: 45 if 100 <= x < 200 else 55)
  assert list(store2.rows) == [(1, 1)]
  assert store2.rows[(1, 1)][tl.ACTIVE] == 1
  assert at(store2, db2, 125) == at(store2, db2, 175) == 45


def test_ambiguous_and_missing_roads_follow_existing_rules(tmp_path):
  db = make_db(tmp_path, [(1, 0, 600)])
  store = learned(tmp_path, db)
  # Car position 6 m off the old center line, with two separate roads equally near.
  off = 6.0 / 111320.0
  for r in store.rows.values():
    p = r[tl.POS]
    p[0] += off
  store.dirty = True
  store.save(0.0, force=True)
  north = [(a + 2 * off, b) for a, b in (pt(-100), pt(700))]
  # Make the northern road disjoint from the main road.
  db2 = make_db(tmp_path, [(501, 0, 600)], name="amb.db", extra=[(900, north)])
  store2 = reopen(store, db2)
  assert at(store2, db2, 125) is None
  assert set(store2.rows) == set(store.rows)

  far = [(a + 0.01, b) for a, b in (pt(0), pt(600))]
  path = str(tmp_path / "far.db")
  con = OsmSpeedLimitDB.create(path)
  OsmSpeedLimitDB.insert_way(con, 700, "Elsewhere", "primary", 55 * MPH_TO_MS, far)
  con.commit()
  con.close()
  db3 = OsmSpeedLimitDB(path)
  assert db3.open()
  store3 = reopen(store, db3)
  assert store3.rows == store.rows
  assert store3.limit_ms(700, 125) is None


def test_backfill_old_rows_and_mark_unavailable(tmp_path):
  db = make_db(tmp_path, [(1, 600, 0)])
  path = tmp_path / "tesla_learned_limits.json"
  old = [1, 2, 45, 55, 2, 1, 2, "d1", 1, 2]
  metric = [1, 3, 70, 90, 2, 1, 2, "d1", 1, 2, 1]
  missing = [999, 4, 40, 55, 2, 1, 2, "d1", 1, 2]
  beyond = [1, 20, 40, 55, 2, 1, 2, "d1", 1, 2]
  path.write_text(json.dumps({"v": 1, "bin_m": 100.0, "rows": [old, metric, missing, beyond]}))
  store = tl.TeslaLearned(str(path))
  store.load()
  store.bind_map(db)
  for key, original in [((1, 2), old), ((1, 3), metric)]:
    r = store.rows[key]
    assert r[:len(original)] == original
    p = tla.position(r)
    assert p[9] == "backfill"
    assert p[2] == pytest.approx(270.0, abs=0.2)
  p = tla.position(store.rows[(1, 2)])
  assert xpos(p[:2]) == pytest.approx(350.0, abs=1.5)
  for row in (missing, beyond):
    r = store.rows[(row[0], row[1])]
    assert r[:10] == row
    assert r[tl.POS] == tla.UNAVAILABLE
  saved = json.loads(path.read_text())["rows"]
  assert len(saved) == 4

  # A previously unavailable row gets a position if a later map has its road.
  db2 = make_db(tmp_path, [(999, 0, 600), (1, 600, 700)], name="later.db")
  store.bind_map(db2)
  assert tla.position(store.rows[(999, 4)]) is not None


def test_priority_below_saved_overrides_and_signs_above_osm(tmp_path):
  db = make_db(tmp_path, [(1, 0, 600)])
  store = learned(tmp_path, db)
  db2 = make_db(tmp_path, [(501, 0, 160), (502, 160, 600)], name="new.db")
  store = reopen(store, db2)
  for seq, extra in enumerate([{}, {"manual": True}, {"manual": True, "forward_only": True}], 1):
    o = SpeedOverrides(str(tmp_path / f"o{seq}.json"))
    w, _ = locate(db, 110)
    lat, lon = pt(110)
    conf = {"mph": 35, "seq": float(seq), "way_id": w, "heading": 90.0, "lat": lat, "lon": lon, **extra}
    assert o.consume(json.dumps(conf), None, 90.0, float(seq), way_coords=db.way_coords, db=db) is not None
    w2, s2 = locate(db2, 180)
    lat2, lon2 = pt(180)
    sign = o.limit_ms(w2, 90.0, lat2, lon2, db2.way_coords(w2), db=db2)
    lm = store.limit_ms(w2, s2)
    assert round(sign / MPH_TO_MS) == 35
    cur, src, _ = choose_current(sign, 0, 55 * MPH_TO_MS, lm)
    assert (round(cur / MPH_TO_MS), src) == (35, "sign")
    cur, src, _ = choose_current(None, 0, 55 * MPH_TO_MS, lm)
    assert (round(cur / MPH_TO_MS), src) == (45, "tesla_learned")
  w2, s2 = locate(db2, 450)
  assert store.limit_ms(w2, s2) is None
  cur, _, _ = choose_current(None, 0, 55 * MPH_TO_MS, store.limit_ms(w2, s2))
  assert round(cur / MPH_TO_MS) == 55


def test_positions_sync_to_personal_db_and_backup(tmp_path):
  db = make_db(tmp_path, [(1, 0, 600)])
  store = learned(tmp_path, db)
  sync.flush()

  def rows():
    con = sqlite3.connect(str(tmp_path / "map_user.sqlite"))
    try:
      return con.execute("SELECT way_id, bin_idx, lat, lon, heading, section_json FROM tesla_learned ORDER BY bin_idx").fetchall()
    finally:
      con.close()

  got = rows()
  assert len(got) == 2
  for wid, b, lat, lon, heading, section in got:
    p = tla.position(store.rows[(wid, b)])
    assert (lat, lon, heading) == pytest.approx(tuple(p[:3]))
    assert json.loads(section)["start"] == p[3:5]

  # Existing mirrored rows without coordinates receive them when only the position changes.
  con = sqlite3.connect(str(tmp_path / "map_user.sqlite"))
  con.execute("UPDATE tesla_learned SET lat=NULL, lon=NULL, heading=NULL, section_json=NULL")
  con.commit()
  con.close()
  sync.sync_now("learned", store.path)
  assert rows() == got

  snap = write_map_snapshot(ev_dir=str(tmp_path), snap_dir=str(tmp_path / "boot"), force=True)
  assert snap and os.path.exists(snap)
  with open(snap) as f:
    bundle = json.load(f)
  assert bundle["files"]["tesla_learned_limits.json"]["data"] == json.loads(open(store.path).read())
  assert "map_user.sqlite" in bundle["files"]
