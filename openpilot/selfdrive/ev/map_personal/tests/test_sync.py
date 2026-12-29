"""map_user.sqlite follows the live JSON stores after saves and deletes."""
import json
import sqlite3

from openpilot.selfdrive.ev.map_personal import sync
from openpilot.selfdrive.mapd.speed_overrides import SpeedOverrides
from openpilot.selfdrive.mapd.tesla_learned import TeslaLearned
from openpilot.selfdrive.nap_stopmap.store import LearnedStore, SRC_CAM


def db_rows(tmp_path, sql):
  sync.flush()
  con = sqlite3.connect(str(tmp_path / "map_user.sqlite"))
  try:
    return con.execute(sql).fetchall()
  finally:
    con.close()


def test_overrides_mirror_saves_and_deletes(tmp_path):
  p = str(tmp_path / "map_speed_overrides.json")
  o = SpeedOverrides(p)
  o.consume({"mph": 55, "seq": 1.0, "way_id": 111, "heading": 90.0, "lat": 45.1, "lon": -95.1}, None, 90.0, 0.0)
  o.consume({"mph": 45, "seq": 2.0, "way_id": 222, "heading": 90.0, "lat": 45.2, "lon": -95.2}, None, 90.0, 1.0)
  sync.flush()
  js = json.load(open(p))["overrides"]
  got = db_rows(tmp_path, "SELECT raw_json FROM speed_overrides ORDER BY updated_at, id")
  assert sorted(json.loads(r[0])["mph"] for r in got) == sorted(e["mph"] for e in js) == [45, 55]
  # delete one (clear on way 111)
  o.clear(111, 90.0)
  js = json.load(open(p))["overrides"]
  got = db_rows(tmp_path, "SELECT raw_json FROM speed_overrides")
  assert [json.loads(r[0])["mph"] for r in got] == [e["mph"] for e in js] == [45]


def test_tombstoned_override_is_not_put_back(tmp_path):
  from openpilot.selfdrive.ev.map_personal import PersonalMapStore
  from openpilot.selfdrive.ev.map_personal.store import override_key
  p = str(tmp_path / "map_speed_overrides.json")
  o = SpeedOverrides(p)
  e = o.consume({"mph": 55, "seq": 1.0, "way_id": 111, "heading": 90.0, "lat": 45.1, "lon": -95.1}, None, 90.0, 0.0)
  sync.flush()
  assert e is not None
  key = override_key(111, e["lat"], e["lon"], e["heading"], 55)
  store = PersonalMapStore(str(tmp_path / "map_user.sqlite"))
  store.delete_speed_override(key)
  store.close()
  o.consume({"mph": 35, "seq": 2.0, "way_id": 333, "heading": 90.0, "lat": 45.3, "lon": -95.3}, None, 90.0, 1.0)
  got = db_rows(tmp_path, "SELECT mph FROM speed_overrides")
  assert [g[0] for g in got] == [35]
  assert len(json.load(open(p))["overrides"]) == 2   # JSON stays the source of truth


def test_learned_and_stops_mirror(tmp_path):
  lp = str(tmp_path / "tesla_learned_limits.json")
  tl = TeslaLearned(lp, drive=1)
  tl.load()
  tl.rows[(10, 0)] = [10, 0, 45, 55, 2, 1, 2, 1, 1, 2]
  tl.dirty = True
  tl.save(0.0, force=True)
  assert db_rows(tmp_path, "SELECT way_id, bin_idx, limit_val, active FROM tesla_learned") == [(10, 0, 45, 1)]
  tl.rows.clear()
  tl.dirty = True
  tl.save(100.0, force=True)
  assert db_rows(tmp_path, "SELECT * FROM tesla_learned") == []

  sp = str(tmp_path / "stop_signs_learned.json")
  st = LearnedStore(sp)
  st.add(45.5, -95.5, 90.0, SRC_CAM, "d1")
  st.save()
  assert len(db_rows(tmp_path, "SELECT id FROM learned_controls")) == 1
  st.clear()
  st.save()
  assert db_rows(tmp_path, "SELECT id FROM learned_controls") == []
