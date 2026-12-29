"""The personal layer and unified reader apply the live sign rules (mapd/speed_overrides.py)."""
import json

from openpilot.selfdrive.ev.map_personal import PersonalMapStore, UnifiedMapReader, migrate_json_to_sqlite
from openpilot.selfdrive.mapd.speed_overrides import MPH_TO_MS, SpeedOverrides
from openpilot.selfdrive.mapd.tests.test_speed_override_sections import mk_db, pt, short_ways, way_at
from openpilot.selfdrive.mapd.tests.test_sign_override_never_behind import DEGRAFF, EB, WB


def _confirm(o, db, x, mph, heading, seq, **extra):
  w = way_at(db, x)
  lat, lon = pt(x)
  conf = {"mph": mph, "seq": float(seq), "way_id": w["way_id"], "heading": heading, "lat": lat, "lon": lon, **extra}
  return o.consume(json.dumps(conf), None, heading, float(seq), way_coords=db.way_coords, db=db)


def _live(o, db, x, bearing):
  w = way_at(db, x)
  lat, lon = pt(x)
  ms = o.limit_ms(w["way_id"], bearing, lat, lon, w["coords"])
  return None if ms is None else round(ms / MPH_TO_MS)


def _compare(tmp_path, db, o, xs):
  migrate_json_to_sqlite(ev_dir=str(tmp_path), db_path=str(tmp_path / "map_user.sqlite"), force=True)
  store = PersonalMapStore(str(tmp_path / "map_user.sqlite"))
  unified = UnifiedMapReader(personal_store=store)
  mismatches = []
  try:
    for x in xs:
      for b in (EB, WB):
        w = way_at(db, x)
        lat, lon = pt(x)
        live = _live(o, db, x, b)
        hit = store.find_speed_override(w["way_id"], lat, lon, b, db=db)
        got = None if hit is None else hit["mph"]
        sp = unified.resolve_speed_limit(way_id=w["way_id"], bin_idx=0, lat=lat, lon=lon, heading=b, db=db)
        uni = None if sp is None or sp.source != "override" else round(sp.limit_val)
        if got != live or uni != live:
          mismatches.append((x, b, live, got, uni))
  finally:
    unified.close()
  return mismatches


def test_degraff_never_behind_the_sign_matches_live(tmp_path, monkeypatch):
  monkeypatch.setenv("EV_MAP_SPEED_OVERRIDES", str(tmp_path / "map_speed_overrides.json"))
  db = mk_db(tmp_path, DEGRAFF)
  o = SpeedOverrides(str(tmp_path / "map_speed_overrides.json"))
  _confirm(o, db, 1045, 60, WB, 1)          # unlocated read: section moved up to the town edge
  xs = [200, 700, 990, 1005, 1020, 1040, 1080, 1300]
  assert _compare(tmp_path, db, o, xs) == []
  store = PersonalMapStore(str(tmp_path / "map_user.sqlite"))
  try:
    w = way_at(db, 1040)
    lat, lon = pt(1040)
    assert store.find_speed_override(w["way_id"], lat, lon, EB, db=db) is None   # behind the sign
    w = way_at(db, 900)
    lat, lon = pt(900)
    hit = store.find_speed_override(w["way_id"], lat, lon, EB, db=db)
    assert hit is not None and hit["mph"] == 60   # both directions ahead
  finally:
    store.close()


def test_chains_stalk_rows_and_resume_match_live(tmp_path, monkeypatch):
  monkeypatch.setenv("EV_MAP_SPEED_OVERRIDES", str(tmp_path / "map_speed_overrides.json"))
  db = mk_db(tmp_path, short_ways([(0, 2000, 65), (2000, 6000, 55)]))
  o = SpeedOverrides(str(tmp_path / "map_speed_overrides.json"))
  _confirm(o, db, 1970, 55, EB, 1, sign_lat=pt(2000)[0], sign_lon=pt(2000)[1])
  _confirm(o, db, 4000, 45, WB, 2, manual=True, forward_only=True)
  assert any(e.get("source") == "resume" for e in o.entries)
  xs = list(range(100, 5900, 150))
  assert _compare(tmp_path, db, o, xs) == []


def test_migration_keeps_sign_fields(tmp_path):
  row = {"v": 2, "way_id": 7, "heading": 90.0, "bearing": 90.0, "mph": 55, "both": True, "from_s": 12.0, "dir": 1,
         "chain": [[7, 12.0, 100.0, 0.0, 88.0]], "lat": 45.3, "lon": -95.6, "sign_lat": 45.3, "sign_lon": -95.6,
         "sign_range_m": 20.0, "sign_at": "located", "source": "sign_yes", "t": 5.0}
  (tmp_path / "map_speed_overrides.json").write_text(json.dumps({"version": 2, "overrides": [row]}))
  migrate_json_to_sqlite(ev_dir=str(tmp_path), db_path=str(tmp_path / "map_user.sqlite"), force=True)
  store = PersonalMapStore(str(tmp_path / "map_user.sqlite"))
  try:
    assert store.speed_override_rows() == [row]
  finally:
    store.close()
