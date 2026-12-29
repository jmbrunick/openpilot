from openpilot.selfdrive.ev.map_bundle import (
  FLAG_DIRECTED,
  KIND_SIGNAL,
  KIND_STOP,
  ControlRecord,
  SharedMapReader,
  write_control_tiles,
)
from openpilot.selfdrive.ev.stop_light_layer import (
  StopLightMapProvider,
  StoplightMapTrigger,
  effective_verify_req,
)
from openpilot.selfdrive.mapd.osm_db import OsmSpeedLimitDB


def test_provider_queries_stops_and_signals(tmp_path):
  db_path = str(tmp_path / "v6.sqlite")
  con = OsmSpeedLimitDB.create(db_path)
  write_control_tiles(
    con,
    stops=[ControlRecord(28.03725, -97.53020, 0.0, FLAG_DIRECTED, KIND_STOP)],
    signals=[ControlRecord(28.03810, -97.53020, 0.0, FLAG_DIRECTED, KIND_SIGNAL)],
  )
  con.commit()
  con.close()

  prov = StopLightMapProvider(SharedMapReader(db_path, enable_seed_fallback=False))
  try:
    res = prov.query(28.03650, -97.53020, 0.0, speed_ms=25.0)
    assert res.stop is not None and 70.0 < res.stop.forward_m < 95.0
    assert res.signal is not None and 165.0 < res.signal.forward_m < 190.0
  finally:
    prov.close()


def test_effective_verify_req_pretriggers_and_preserves_camera_only():
  # Planner request always wins
  assert effective_verify_req(2) == 2
  # No map coverage -> stays 0 (camera-only behavior unchanged)
  assert effective_verify_req(0, stop_active=False, signal_active=False) == 0
  # Mapped stop within 120 m pre-triggers
  assert effective_verify_req(0, stop_active=True, stop_dist_m=85.0) == 1
  # Mapped stop too far (>120 m) does not pre-trigger yet
  assert effective_verify_req(0, stop_active=True, stop_dist_m=220.0) == 0
  # Mapped signal within 150 m pre-triggers
  assert effective_verify_req(0, signal_active=True, signal_dist_m=130.0) == 1
  # Stale map does not pre-trigger
  assert effective_verify_req(0, signal_active=True, signal_dist_m=50.0, map_fresh=False) == 0


def test_stoplight_map_trigger_pre_arms_on_mapped_signal_approach():
  trig = StoplightMapTrigger()
  trig.on_stop_map(10.0, True, 45.0)
  assert trig.pre_armed(10.5, speed_ms=5.0, in_drive=True)
  # Too fast -> not pre-armed
  assert not trig.pre_armed(10.5, speed_ms=20.0, in_drive=True)
  # Not in Drive -> not pre-armed
  assert not trig.pre_armed(10.5, speed_ms=5.0, in_drive=False)
  # Stale -> not pre-armed
  assert not trig.pre_armed(13.0, speed_ms=5.0, in_drive=True)
