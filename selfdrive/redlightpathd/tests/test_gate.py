"""Speed gate and map gate for the red-light-in-path experiment."""
import sqlite3

import pytest

from openpilot.selfdrive.redlightpathd import gate as g

K = 111194.9266  # metres per degree of latitude (EARTH_R_M * pi / 180)
LAT, LON = 44.9, -93.2


def ahead(m_north, m_east=0.0):
  import math
  return LAT + m_north / K, LON + m_east / (K * math.cos(math.radians(LAT)))


def make_db(path, rows, table="overhead"):
  con = sqlite3.connect(path)
  if table == "overhead":
    con.execute("CREATE TABLE overhead(id INTEGER PRIMARY KEY, lat REAL, lon REAL, kind TEXT, under_way_id INTEGER, heading_deg REAL, source TEXT)")
    for i, (la, lo, kind) in enumerate(rows):
      con.execute("INSERT INTO overhead VALUES(?,?,?,?,0,NULL,'osm')", (i, la, lo, kind))
  else:
    con.execute("CREATE TABLE traffic_signals(lat REAL, lon REAL)")
    for la, lo, _ in rows:
      con.execute("INSERT INTO traffic_signals VALUES(?,?)", (la, lo))
  con.commit()
  return con


def test_max_mph_param_default_and_clamp():
  assert g.max_ms_from_param(None) == pytest.approx(70 * g.MPH)
  assert g.max_ms_from_param(70) == pytest.approx(70 * g.MPH)
  assert g.max_ms_from_param("55") == pytest.approx(55 * g.MPH)
  assert g.max_ms_from_param("garbage") == pytest.approx(70 * g.MPH)
  assert g.max_ms_from_param(float("nan")) == pytest.approx(70 * g.MPH)
  assert g.max_ms_from_param(0) == pytest.approx(g.MIN_MAX_MPH * g.MPH)
  assert g.max_ms_from_param(900) == pytest.approx(g.MAX_MAX_MPH * g.MPH)


def test_speed_gate():
  cap = g.max_ms_from_param(70)
  assert g.speed_gate(0.0, cap) is None                        # stopped at the light: check
  assert g.speed_gate(69.9 * g.MPH, cap) is None
  assert g.speed_gate(70.0 * g.MPH, cap) is None               # at the cap still runs
  assert g.speed_gate(70.2 * g.MPH, cap) == g.SKIPPED_SPEED
  assert g.speed_gate(65.0 * g.MPH, g.max_ms_from_param(60)) == g.SKIPPED_SPEED
  assert g.speed_gate(None, cap) == g.NO_DATA
  assert g.speed_gate(float("nan"), cap) == g.NO_DATA


def test_map_range_scales_with_speed_and_has_a_floor():
  assert g.map_range_m(0.0) == 150.0
  assert g.map_range_m(10.0) == 150.0
  assert g.map_range_m(20.0) == 200.0
  assert g.map_range_m(31.3) == pytest.approx(313.0)
  assert g.map_range_m(None) == 150.0
  assert g.map_range_m(float("nan")) == 150.0


def test_signal_ahead_within_range(tmp_path):
  con = make_db(tmp_path / "o.sqlite", [(*ahead(120.0), "signal")])
  r = g.signals_ahead(con, LAT, LON, 0.0, 15.0)
  assert r.state == g.MAP_SIGNAL_AHEAD and r.signal_m == pytest.approx(120.0, abs=1.0) and r.range_m == 150.0


def test_signal_beyond_speed_range_is_none_until_faster(tmp_path):
  # 250 m ahead, plus another signal 2 km behind so the data clearly covers here.
  con = make_db(tmp_path / "o.sqlite", [(*ahead(250.0), "signal"), (*ahead(-2000.0), "signal")])
  assert g.signals_ahead(con, LAT, LON, 0.0, 10.0).state == g.MAP_NONE        # range 150 m
  assert g.signals_ahead(con, LAT, LON, 0.0, 28.0).state == g.MAP_SIGNAL_AHEAD  # range 280 m


def test_signal_behind_or_far_off_axis_does_not_count(tmp_path):
  rows = [(*ahead(-100.0), "signal"), (*ahead(100.0, 200.0), "signal")]
  con = make_db(tmp_path / "o.sqlite", rows)
  assert g.signals_ahead(con, LAT, LON, 0.0, 15.0).state == g.MAP_NONE
  # Just behind the car: still counts (inside the junction).
  con = make_db(tmp_path / "p.sqlite", [(*ahead(-8.0), "signal")])
  assert g.signals_ahead(con, LAT, LON, 0.0, 0.0).state == g.MAP_SIGNAL_AHEAD


def test_heading_east_looks_east(tmp_path):
  con = make_db(tmp_path / "o.sqlite", [(*ahead(0.0, 100.0), "signal")])
  assert g.signals_ahead(con, LAT, LON, 90.0, 15.0).state == g.MAP_SIGNAL_AHEAD
  assert g.signals_ahead(con, LAT, LON, 0.0, 15.0).state == g.MAP_NONE
  assert g.signals_ahead(con, LAT, LON, 270.0, 15.0).state == g.MAP_NONE


def test_only_signal_kind_counts(tmp_path):
  con = make_db(tmp_path / "o.sqlite", [(*ahead(100.0), "bridge"), (*ahead(80.0), "gantry")])
  assert g.signals_ahead(con, LAT, LON, 0.0, 15.0).state == g.MAP_UNKNOWN      # no signal rows near: unknown


def test_no_signal_data_nearby_keeps_checking(tmp_path):
  # Signals exist in the file, but none within 5 km: the data may not cover here.
  con = make_db(tmp_path / "o.sqlite", [(*ahead(9000.0), "signal")])
  assert g.signals_ahead(con, LAT, LON, 0.0, 15.0).state == g.MAP_UNKNOWN


def test_missing_table_or_connection_is_unknown(tmp_path):
  con = sqlite3.connect(tmp_path / "x.sqlite")
  con.execute("CREATE TABLE ways(id INTEGER)")
  assert g.signals_ahead(con, LAT, LON, 0.0, 15.0).state == g.MAP_UNKNOWN
  assert g.signals_ahead(None, LAT, LON, 0.0, 15.0).state == g.MAP_UNKNOWN
  assert g.signals_ahead(con, float("nan"), LON, 0.0, 15.0).state == g.MAP_UNKNOWN


def test_traffic_signals_table(tmp_path):
  con = make_db(tmp_path / "t.sqlite", [(*ahead(100.0), "signal")], table="traffic_signals")
  assert g.signals_ahead(con, LAT, LON, 0.0, 15.0).state == g.MAP_SIGNAL_AHEAD


def test_unknown_heading_uses_any_direction(tmp_path):
  con = make_db(tmp_path / "o.sqlite", [(*ahead(-100.0), "signal")])
  assert g.signals_ahead(con, LAT, LON, None, 0.0).state == g.MAP_SIGNAL_AHEAD
  con = make_db(tmp_path / "p.sqlite", [(*ahead(-100.0), "signal"), (*ahead(2000.0), "signal")])
  assert g.signals_ahead(con, LAT, LON, None, 0.0).state == g.MAP_SIGNAL_AHEAD
  con = make_db(tmp_path / "q.sqlite", [(*ahead(-400.0), "signal")])
  assert g.signals_ahead(con, LAT, LON, None, 0.0).state == g.MAP_NONE


def test_signalmap_reads_overlay_then_pack_and_reopens(tmp_path):
  overlay = tmp_path / "overhead_us.sqlite"
  pack = tmp_path / "speed_limits_us.sqlite"
  sm = g.SignalMap(lambda: [str(overlay), str(pack)])
  assert sm.lookup(0.0, LAT, LON, 0.0, 15.0).state == g.MAP_UNKNOWN          # no files at all
  make_db(overlay, [(*ahead(100.0), "signal")]).close()
  assert sm.lookup(1.0, LAT, LON, 0.0, 15.0).state == g.MAP_UNKNOWN          # re-check is throttled
  assert sm.lookup(20.0, LAT, LON, 0.0, 15.0).state == g.MAP_SIGNAL_AHEAD
  # A pack with signals elsewhere says none here, the overlay still wins when it has one ahead.
  make_db(pack, [(*ahead(-3000.0), "signal")]).close()
  assert sm.lookup(40.0, LAT, LON, 0.0, 15.0).state == g.MAP_SIGNAL_AHEAD
  overlay.unlink()
  assert sm.lookup(60.0, LAT, LON, 0.0, 15.0).state == g.MAP_NONE


def test_signalmap_survives_a_corrupt_file(tmp_path):
  bad = tmp_path / "overhead_us.sqlite"
  bad.write_bytes(b"not a database")
  sm = g.SignalMap(lambda: [str(bad)])
  assert sm.lookup(0.0, LAT, LON, 0.0, 15.0).state == g.MAP_UNKNOWN


def test_heading_tracker():
  h = g.Heading()
  assert not h.fresh(0.0)
  h.update(1.0, 44.9, -93.2, 90.0, 0.2, True)        # crawling: bearing is noise
  assert h.bearing is None and h.fresh(2.0)
  h.update(2.0, 44.9, -93.2, 90.0, 12.0, True)
  assert h.bearing == 90.0
  h.update(3.0, 44.9, -93.2, 250.0, 0.0, True)       # stopped: keep the last good bearing
  assert h.bearing == 90.0
  h.update(4.0, 0.0, 0.0, 10.0, 12.0, True)          # null island is not a fix
  assert h.bearing == 90.0 and h.lat == 44.9
  h.update(5.0, 44.9, -93.2, 10.0, 12.0, False)
  assert h.bearing == 90.0
  assert not h.fresh(30.0)
