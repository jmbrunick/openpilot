import json
import os

from openpilot.selfdrive.ev.map_bundle import (
  FLAG_DIRECTED,
  KIND_SIGNAL,
  KIND_STOP,
  ControlRecord,
  SharedMapReader,
  write_control_tiles,
)
from openpilot.selfdrive.ev.map_personal import (
  PersonalMapStore,
  UnifiedMapReader,
  migrate_json_to_sqlite,
)
from openpilot.selfdrive.mapd.osm_db import OsmSpeedLimitDB


def test_verified_migration_keeps_old_json_files(tmp_path):
  ev_dir = tmp_path / "ev"
  ev_dir.mkdir()
  (ev_dir / "map_speed_overrides.json").write_text(json.dumps({
    "version": 2,
    "overrides": [{"way_id": 12345, "lat": 45.315, "lon": -95.600, "bearing": 90.0, "mph": 45, "source": "sign_yes"}],
  }))
  (ev_dir / "tesla_learned_limits.json").write_text(json.dumps({
    "v": 1, "bin_m": 200,
    "rows": [[12345, 0, 50, 55, 3, 100, 200, "d1", 1, 2]],
  }))
  (ev_dir / "stop_signs_learned.json").write_text(json.dumps({
    "version": 1,
    "stops": [{"lat": 28.03725, "lon": -97.53020, "brg": 0.0, "kind": 2, "drives": ["d1"], "hits": 2, "last_t": 500.0}],
  }))

  rep = migrate_json_to_sqlite(ev_dir=str(ev_dir))
  assert rep.verified
  assert rep.overrides_imported == 1
  assert rep.tesla_imported == 1
  assert rep.stops_imported == 1
  # Old JSON files MUST remain untouched
  assert (ev_dir / "map_speed_overrides.json").is_file()
  assert (ev_dir / "tesla_learned_limits.json").is_file()
  assert (ev_dir / "stop_signs_learned.json").is_file()
  assert os.path.isfile(rep.db_path)

  # Idempotent second run
  rep2 = migrate_json_to_sqlite(ev_dir=str(ev_dir))
  assert rep2.skipped_already_done


def test_spatial_fallback_survives_osm_way_id_change_and_tombstones(tmp_path):
  store = PersonalMapStore(str(tmp_path / "map_user.sqlite"))
  try:
    store.upsert_speed_override(way_id=100, lat=45.3150, lon=-95.6000, heading=90.0, mph=40,
                                raw={"v": 2, "way_id": 100, "heading": 90.0, "mph": 40, "both": True})
    hit = store.find_speed_override(100, 45.3150, -95.6000, 92.0)
    assert hit is not None and hit["mph"] == 40
    # Live sign rules key rows to their way: another way id does not pick this row up.
    assert store.find_speed_override(999999, 45.3150, -95.5999, 92.0) is None

    # Learned control: 1st pass pending -> 2nd drive active -> delete -> tombstone blocks re-import
    c1 = store.upsert_learned_control(kind=KIND_STOP, lat=28.03725, lon=-97.53020, heading=0.0, drive="d1")
    assert c1 is not None and c1.status == "pending"
    c2 = store.upsert_learned_control(kind=KIND_STOP, lat=28.03726, lon=-97.53020, heading=2.0, drive="d2")
    assert c2 is not None and c2.id == c1.id and c2.status == "active"

    assert store.delete_learned_control(c1.id, reason="user_removed")
    # Re-importing from an older backup must NOT resurrect it
    c3 = store.upsert_learned_control(kind=KIND_STOP, lat=28.03725, lon=-97.53020, heading=0.0, drive="old_backup")
    assert c3 is None
  finally:
    store.close()


def test_unified_reader_combines_bundle_and_personal_with_priority(tmp_path):
  bundle_path = str(tmp_path / "bundle.sqlite")
  con = OsmSpeedLimitDB.create(bundle_path)
  write_control_tiles(
    con,
    stops=[ControlRecord(28.03725, -97.53020, 0.0, FLAG_DIRECTED, KIND_STOP)],
    signals=[ControlRecord(28.03800, -97.53020, 0.0, FLAG_DIRECTED, KIND_SIGNAL)],
  )
  con.commit()
  con.close()

  pstore = PersonalMapStore(str(tmp_path / "map_user.sqlite"))
  pstore.upsert_speed_override(way_id=55, lat=28.0365, lon=-97.5302, heading=0.0, mph=35,
                               raw={"v": 2, "way_id": 55, "heading": 0.0, "mph": 35, "both": True})
  pstore.upsert_tesla_learned(way_id=55, bin_idx=0, limit_val=45, osm_val=55, active=1, lat=28.0365, lon=-97.5302, heading=0.0)
  pstore.upsert_learned_control(kind=KIND_STOP, lat=28.03725, lon=-97.53020, heading=0.0, drive="d1", status="active")

  unified = UnifiedMapReader(SharedMapReader(bundle_path, enable_seed_fallback=False), pstore)
  try:
    # Override wins over tesla_learned, tesla_live, osm
    sp = unified.resolve_speed_limit(way_id=55, bin_idx=0, lat=28.0365, lon=-97.5302, heading=0.0, tesla_live_val=50, osm_val=55)
    assert sp is not None and sp.source == "override" and sp.limit_val == 35.0

    # Stops + signals merged, duplicate stop deduplicated with personal winning
    hits = unified.controls_ahead(28.03650, -97.53020, 0.0)
    assert len(hits) == 2
    assert hits[0].kind == KIND_STOP and hits[0].source == "personal"
    assert hits[1].kind == KIND_SIGNAL and hits[1].source == "bundle"
  finally:
    unified.close()
