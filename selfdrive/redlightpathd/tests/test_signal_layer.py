"""The red-light map gate must resolve on a car that only has the nap-dev map pack.

Regression for: redLightPathNAP mapState = unknown on every tick. The gate read
signals from overhead_us.sqlite or an overhead/traffic_signals table in the map
pack; the shipped pack has tables meta + ways only and the overlay never reached
nap-dev, so nothing ever resolved. These tests build exactly that device (a pack
with no signal table, an empty osm dir) and go through the default wiring.
"""
import json
import math
import os
import sqlite3

import pytest

from openpilot.selfdrive.redlightpathd import gate as g
from openpilot.selfdrive.redlightpathd import signal_layer as sl

K = 111194.9266


def offset(lat: float, lon: float, m_north: float, m_east: float = 0.0) -> tuple[float, float]:
  return lat + m_north / K, lon + m_east / (K * math.cos(math.radians(lat)))


@pytest.fixture
def device(tmp_path, monkeypatch):
  """A car's osm dir holding only the nap-dev map pack schema (ways, no signals)."""
  from openpilot.selfdrive.mapd import db_paths
  osm = tmp_path / "osm"
  osm.mkdir()
  pack = osm / "speed_limits_us.sqlite"
  con = sqlite3.connect(pack)
  con.execute("CREATE TABLE meta(key TEXT PRIMARY KEY, value TEXT)")
  con.execute("CREATE TABLE ways(way_id INTEGER PRIMARY KEY, lat REAL, lon REAL)")
  con.commit()
  con.close()
  monkeypatch.setattr(db_paths, "osm_dir", lambda: str(osm))
  monkeypatch.setattr(db_paths, "default_db_path", lambda: str(pack))
  monkeypatch.setattr(sl, "_seed_checked", set())
  return osm


def seed_point():
  pts = sl.read_seed()
  assert pts, "shipped seed is missing or unreadable"
  return pts[len(pts) // 2]


def test_pack_without_signals_cannot_resolve(device):
  """The root cause, pinned: the pack alone is always unknown."""
  la, lo = seed_point()
  slat, slon = offset(la, lo, -100.0)
  sm = g.SignalMap(lambda: [str(device / "speed_limits_us.sqlite")])
  assert sm.lookup(0.0, slat, slon, 0.0, 15.0).state == g.MAP_UNKNOWN


def test_default_wiring_resolves_a_known_signal(device):
  """This is the test that fails on nap-dev before the fix."""
  la, lo = seed_point()
  slat, slon = offset(la, lo, -100.0)
  res = g.SignalMap().lookup(0.0, slat, slon, 0.0, 15.0)   # default paths, default pack, heading north
  assert res.state == g.MAP_SIGNAL_AHEAD
  assert res.signal_m == pytest.approx(100.0, abs=3.0)


def test_default_wiring_says_none_between_signals_and_unknown_outside_coverage(device):
  la, lo = seed_point()
  # Driving away from the signal inside covered area: data exists, nothing ahead.
  alat, alon = offset(la, lo, -30.0)
  assert g.SignalMap().lookup(0.0, alat, alon, 180.0, 15.0).state in (g.MAP_NONE, g.MAP_SIGNAL_AHEAD)
  # Far outside every seeded state: no coverage, the camera keeps running.
  assert g.SignalMap().lookup(0.0, 34.05, -118.25, 0.0, 15.0).state == g.MAP_UNKNOWN


def test_default_paths_list_the_signal_files(device):
  paths = [os.path.basename(p) for p in g._default_paths()]
  assert sl.SEED_FILE in paths and sl.FETCHED_FILE in paths and "speed_limits_us.sqlite" in paths
  assert (device / sl.SEED_FILE).is_file()


def test_seed_codec_round_trips_to_1e4_degrees():
  pts = [(44.98123, -93.27456), (44.98129, -93.27441), (45.12, -95.04), (-33.9, 151.2), (44.98123, -93.27456)]
  back = sl.decode_seed(sl.encode_seed(pts))
  assert len(back) == 4                                    # the 1e-4 grid merges two near points
  for la, lo in pts:
    assert any(abs(a - la) <= 1e-4 and abs(b - lo) <= 1e-4 for a, b in back)
  with pytest.raises(ValueError):
    sl.decode_seed(b"not a seed")
  assert sl.read_seed("/nonexistent") == []


def test_seed_fits_the_repo_file_limit():
  assert os.path.getsize(sl.SEED_DATA) < 120 * 1024


def test_seed_is_sane():
  pts = sl.read_seed()
  assert len(pts) >= 50000
  assert len(pts) == len(set(pts))
  assert all(24.0 <= la <= 50.0 and -125.0 <= lo <= -66.0 for la, lo in pts)
  # Home area is covered (Twin Cities, Willmar, Sioux Falls).
  for la, lo in ((44.98, -93.27), (45.12, -95.04), (43.55, -96.73)):
    assert any(abs(a - la) < 0.2 and abs(b - lo) < 0.3 for a, b in pts)


def test_ensure_seed_is_idempotent_and_rebuilds_on_change(tmp_path, monkeypatch):
  monkeypatch.setattr(sl, "_seed_checked", set())
  dest = sl.ensure_seed(str(tmp_path))
  assert dest and sl.layer_meta(dest)["sha"] == sl.seed_sha()
  m1 = os.path.getmtime(dest)
  monkeypatch.setattr(sl, "_seed_checked", set())
  sl.ensure_seed(str(tmp_path))
  assert os.path.getmtime(dest) == m1                      # same seed: file untouched
  newseed = tmp_path / "seed.bin"
  newseed.write_bytes(sl.encode_seed([(44.9, -93.2)]))
  monkeypatch.setattr(sl, "_seed_checked", set())
  sl.ensure_seed(str(tmp_path), str(newseed))
  con = sqlite3.connect(dest)
  assert con.execute("SELECT COUNT(*) FROM traffic_signals").fetchone()[0] == 1
  con.close()


def test_ensure_seed_never_raises(tmp_path, monkeypatch):
  monkeypatch.setattr(sl, "_seed_checked", set())
  blocker = tmp_path / "file"
  blocker.write_text("x")
  assert sl.ensure_seed(str(blocker / "osm")) is None       # parent is a file: cannot write
  monkeypatch.setattr(sl, "_seed_checked", set())
  assert sl.ensure_seed(str(tmp_path), str(tmp_path / "nope.bin")) is None


def test_write_layer_is_atomic_and_readable_by_the_gate(tmp_path):
  p = str(tmp_path / "signals_fetched.sqlite")
  n = sl.write_layer(p, [(44.9, -93.2), (44.9, -93.2), (45.0, -93.3)], source="test")
  assert n == 2 and not os.path.exists(p + ".partial")
  con = sqlite3.connect(f"file:{p}?mode=ro", uri=True)
  res = g.signals_ahead(con, 44.9 - 100 / K, -93.2, 0.0, 15.0)
  con.close()
  assert res.state == g.MAP_SIGNAL_AHEAD


def test_fetch_tries_the_next_mirror_and_parses_nodes():
  class Resp:
    def __init__(self, body):
      self.body = body
    def __enter__(self):
      return self
    def __exit__(self, *a):
      return False
    def read(self):
      return self.body

  calls = []

  def opener(req, timeout):
    calls.append(req.full_url)
    if len(calls) == 1:
      raise OSError("boom")
    return Resp(json.dumps({"elements": [{"type": "node", "id": 1, "lat": 44.9, "lon": -93.2}, {"type": "way", "id": 2}]}).encode())

  pts, url = sl.fetch_points((44.0, -94.0, 45.0, -93.0), ("https://a/x", "https://b/x"), opener=opener)
  assert pts == [(44.9, -93.2)] and url == "https://b/x" and calls == ["https://a/x", "https://b/x"]
  with pytest.raises(RuntimeError):
    sl.fetch_points((44.0, -94.0, 45.0, -93.0), ("https://a/x",), opener=lambda req, timeout: (_ for _ in ()).throw(OSError("down")))


def test_overpass_query_asks_for_signal_nodes_only():
  q = sl.overpass_query(44.0, -94.0, 45.0, -93.0)
  assert 'node["highway"="traffic_signals"](44.0,-94.0,45.0,-93.0)' in q and "crossing" not in q
