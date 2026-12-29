"""Saved limits survive an OSM update that renumbers the road's ways (position re-anchoring)."""
import itertools
import json

from openpilot.selfdrive.mapd.osm_db import OsmSpeedLimitDB
from openpilot.selfdrive.mapd.speed_overrides import MPH_TO_MS, SpeedOverrides
from openpilot.selfdrive.mapd.tests.test_speed_override_sections import LAT0, LON0, M_PER_DEG_LON, mk_db, pt, short_ways, way_at
from openpilot.selfdrive.mapd.tests.test_sign_override_never_behind import DEGRAFF, EB, WB


def renumber(tmp_path, pieces, shift=5000, name="renum.db", split=None, extra=None):
  """Same geometry, every way id changed (and optionally split differently)."""
  path = str(tmp_path / name)
  con = OsmSpeedLimitDB.create(path)
  wid = 1000 + shift
  for (x0, x1, mph, rev) in pieces:
    xs = [x0, x1]
    if split:
      xs = [x0] + [x for x in split if x0 < x < x1] + [x1]
    for a, b in itertools.pairwise(xs):
      c = [pt(a), pt((a + b) / 2), pt(b)]
      OsmSpeedLimitDB.insert_way(con, wid, "US 12", "primary", mph * MPH_TO_MS, c[::-1] if rev else c)
      wid += 1
  for j, (c, mph, nm) in enumerate(extra or []):
    OsmSpeedLimitDB.insert_way(con, 9000 + j, nm, "residential", mph * MPH_TO_MS, c)
  con.commit()
  con.close()
  db = OsmSpeedLimitDB(path)
  assert db.open()
  return db


def confirm(o, db, x, mph, heading, seq, **extra):
  w = way_at(db, x)
  lat, lon = pt(x)
  conf = {"mph": mph, "seq": float(seq), "way_id": w["way_id"], "heading": heading, "lat": lat, "lon": lon, **extra}
  return o.consume(json.dumps(conf), None, heading, float(seq), way_coords=db.way_coords, db=db)


def way_any(db, x):
  best = None
  for (wid,) in db._con.execute("SELECT way_id FROM ways").fetchall():
    w = db.way_info(int(wid))
    xs = sorted(((p[1] - LON0) * M_PER_DEG_LON) for p in w["coords"])
    ys = [abs(p[0] - LAT0) for p in w["coords"]]
    if max(ys) < 1e-5 and xs[0] - 0.5 <= x <= xs[-1] + 0.5:
      best = w
  return best


def lim(o, db, x, bearing):
  w = way_any(db, x)
  lat, lon = pt(x)
  ms = o.limit_ms(w["way_id"], bearing, lat, lon, w["coords"], db=db)
  return None if ms is None else round(ms / MPH_TO_MS)


def test_degraff_sign_survives_way_renumbering(tmp_path):
  db = mk_db(tmp_path, DEGRAFF)
  o = SpeedOverrides(str(tmp_path / "o.json"))
  confirm(o, db, 1045, 60, WB, 1)
  db2 = renumber(tmp_path, DEGRAFF, split=[250, 750, 1300])
  # without the map the old way ids match nothing
  w = way_any(db2, 700)
  lat, lon = pt(700)
  assert o.limit_ms(w["way_id"], WB, lat, lon, w["coords"]) is None
  for x in (1005, 1020, 1040, 1080):
    assert lim(o, db2, x, EB) is None, x      # never behind the sign
    assert lim(o, db2, x, WB) is None, x
  for x in (990, 700, 200):
    assert lim(o, db2, x, WB) == 60, x
    assert lim(o, db2, x, EB) == 60, x        # both directions ahead of the sign
  # original rows untouched on disk
  assert all("reanchored_from" not in e for e in o.entries)


def test_override_and_resume_survive_way_renumbering(tmp_path):
  pieces = short_ways([(0, 2000, 65), (2000, 6000, 55)])
  db = mk_db(tmp_path, pieces)
  o = SpeedOverrides(str(tmp_path / "o.json"))
  confirm(o, db, 1970, 55, EB, 1, sign_lat=pt(2000)[0], sign_lon=pt(2000)[1])
  resumes = [e for e in o.entries if e.get("source") == "resume"]
  assert resumes and resumes[0]["mph"] == 65
  xs = list(range(100, 5900, 150))
  before = {(x, b): lim(o, db, x, b) for x in xs for b in (EB, WB)}
  assert before[(1000, WB)] == 65            # resume: 65 back in the other direction
  assert before[(2950, EB)] == 55
  db2 = renumber(tmp_path, pieces, split=[1000, 3000, 4500])
  after = {(x, b): lim(o, db2, x, b) for x in xs for b in (EB, WB)}
  assert after == before


def test_stalk_forward_only_survives_and_stays_directional(tmp_path):
  pieces = short_ways([(0, 6000, 55)])
  db = mk_db(tmp_path, pieces)
  o = SpeedOverrides(str(tmp_path / "o.json"))
  confirm(o, db, 4000, 45, WB, 1, manual=True, forward_only=True)
  db2 = renumber(tmp_path, pieces)
  assert lim(o, db2, 3000, WB) == 45
  assert lim(o, db2, 3000, EB) is None
  assert lim(o, db2, 4100, WB) is None       # forward-only: nothing behind the anchor


def test_ambiguous_parallel_road_is_skipped(tmp_path):
  db = mk_db(tmp_path, DEGRAFF)
  o = SpeedOverrides(str(tmp_path / "o.json"))
  confirm(o, db, 1045, 60, WB, 1)
  lat, lon = pt(700)
  off = 6.0 / 111320.0
  parallel = [(lat + off, lon - 0.01), (lat + off, lon + 0.01)]
  db2 = renumber(tmp_path, DEGRAFF, extra=[(parallel, 30, "Frontage Rd")])
  for x in (990, 700, 200):
    assert lim(o, db2, x, WB) is None, x
    assert lim(o, db2, x, EB) is None, x


def test_personal_layer_uses_same_reanchoring(tmp_path, monkeypatch):
  from openpilot.selfdrive.ev.map_personal import PersonalMapStore, migrate_json_to_sqlite
  monkeypatch.setenv("EV_MAP_SPEED_OVERRIDES", str(tmp_path / "map_speed_overrides.json"))
  db = mk_db(tmp_path, DEGRAFF)
  o = SpeedOverrides(str(tmp_path / "map_speed_overrides.json"))
  confirm(o, db, 1045, 60, WB, 1)
  migrate_json_to_sqlite(ev_dir=str(tmp_path), db_path=str(tmp_path / "map_user.sqlite"), force=True)
  db2 = renumber(tmp_path, DEGRAFF)
  store = PersonalMapStore(str(tmp_path / "map_user.sqlite"))
  try:
    for x, b, want in ((700, WB, 60), (700, EB, 60), (1040, EB, None), (1040, WB, None)):
      w = way_any(db2, x)
      lat, lon = pt(x)
      hit = store.find_speed_override(w["way_id"], lat, lon, b, db=db2)
      got = None if hit is None else hit["mph"]
      assert got == want == lim(o, db2, x, b), (x, b, got, want)
  finally:
    store.close()


def test_clear_removes_reanchored_row(tmp_path):
  db = mk_db(tmp_path, DEGRAFF)
  p = str(tmp_path / "o.json")
  o = SpeedOverrides(p)
  confirm(o, db, 1045, 60, WB, 1)
  db2 = renumber(tmp_path, DEGRAFF)
  w = way_any(db2, 700)
  lat, lon = pt(700)
  assert lim(o, db2, 700, WB) == 60
  gone = o.clear(w["way_id"], WB, lat, lon, w["coords"], db=db2)
  assert [g["mph"] for g in gone] == [60]
  assert o.entries == []
  assert SpeedOverrides(p).entries == []
