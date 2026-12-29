import time

from openpilot.selfdrive.ev.map_bundle import (
  FLAG_ALL_WAY,
  FLAG_DIRECTED,
  KIND_SIGNAL,
  KIND_STOP,
  SCHEMA_VERSION,
  ControlRecord,
  SharedMapReader,
  decode_tile_records,
  encode_tile_records,
  write_control_tiles,
)
from openpilot.selfdrive.mapd.osm_db import OsmSpeedLimitDB


def test_tile_encode_decode_roundtrip():
  recs = [
    ControlRecord(45.3150, -95.6000, 90.0, FLAG_DIRECTED, KIND_STOP),
    ControlRecord(45.3160, -95.5980, 270.0, FLAG_ALL_WAY, KIND_STOP),
  ]
  blob = encode_tile_records(recs)
  assert len(blob) < 64
  decoded = decode_tile_records(blob, KIND_STOP)
  assert len(decoded) == 2
  assert abs(decoded[0].lat - 45.3150) < 2e-5
  assert abs(decoded[0].lon - (-95.6000)) < 2e-5
  assert abs(decoded[0].bearing - 90.0) < 1.5
  assert decoded[0].flags == FLAG_DIRECTED


def test_shared_reader_schema6_stops_signals_and_lru_cache(tmp_path):
  db_path = str(tmp_path / "speed_limits_v6.sqlite")
  con = OsmSpeedLimitDB.create(db_path)
  stops = [
    ControlRecord(28.03725, -97.53020, 0.0, FLAG_DIRECTED, KIND_STOP),   # TX 188 ramp NB
    ControlRecord(28.03725, -97.53020, 180.0, FLAG_DIRECTED, KIND_STOP), # opposite direction
    ControlRecord(45.31500, -95.60000, 90.0, FLAG_ALL_WAY, KIND_STOP),   # Benson MN EB
  ]
  signals = [
    ControlRecord(28.04000, -97.53020, 0.0, FLAG_DIRECTED, KIND_SIGNAL), # 305 m ahead NB
  ]
  n_tiles, n_stops, n_signals = write_control_tiles(con, stops, signals)
  con.commit()
  ver = con.execute("SELECT value FROM meta WHERE key='schema_version'").fetchone()[0]
  con.close()

  assert int(ver) == SCHEMA_VERSION
  assert n_tiles == 2
  assert n_stops == 3
  assert n_signals == 1

  reader = SharedMapReader(db_path, max_tiles=4, enable_seed_fallback=False)
  try:
    assert reader.has_tiled_controls
    # Car 150 m south of TX 188 stop heading north (0 deg)
    st_hits = reader.stops_ahead(28.03590, -97.53020, 0.0)
    assert len(st_hits) == 1
    assert 130.0 < st_hits[0].forward_m < 170.0
    assert st_hits[0].source == "bundle"

    sg_hits = reader.signals_ahead(28.03590, -97.53020, 0.0)
    assert len(sg_hits) == 1
    assert 430.0 < sg_hits[0].forward_m < 480.0

    # Warm lookup should be well under 1 ms
    t0 = time.perf_counter()
    for _ in range(100):
      reader.controls_ahead(28.03590, -97.53020, 0.0)
    avg_ms = (time.perf_counter() - t0) * 1000.0 / 100.0
    assert avg_ms < 2.0
    assert reader.cache_stats()["cached_tiles"] >= 1
  finally:
    reader.close()


def test_shared_reader_fallback_to_bundled_seed_on_schema5(tmp_path):
  db_path = str(tmp_path / "speed_limits_v5.sqlite")
  con = OsmSpeedLimitDB.create(db_path)
  con.commit()
  con.close()

  reader = SharedMapReader(db_path, enable_seed_fallback=True)
  try:
    assert not reader.has_tiled_controls
    from openpilot.selfdrive.nap_stopmap.seed import decode as decode_seed, seed_files
    mn = [p for p in seed_files() if p.endswith("stops_mn.bin")][0]
    with open(mn, "rb") as sf:
      sample = decode_seed(sf.read())[0]
    hits = reader.stops_ahead(sample.lat, sample.lon, sample.bearing, max_dist_m=50.0, max_lat_m=20.0, max_bearing_deg=10.0)
    assert len(hits) > 0
    assert all(h.source == "seed_fallback" for h in hits)
    assert reader.signals_ahead(45.3150, -95.6000, 90.0) == []
  finally:
    reader.close()
