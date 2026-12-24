"""Stop-sign map: seed codec, approach matcher, trust, learned store, learner, CLI, planner input."""
import json
import math
import os
import re
import types

import pytest

from openpilot.selfdrive.nap_stopmap import cli, seed
from openpilot.selfdrive.nap_stopmap.learn import StopLearner, Tick
from openpilot.selfdrive.nap_stopmap.seed import FLAG_ALL_WAY, FLAG_DIRECTED, FLAG_JUNCTION, Approach
from openpilot.selfdrive.nap_stopmap.store import (
  LEAD_REACH_M, LEAD_REACH_MAX_M, SRC_CAM, SRC_INTENT, SRC_OSM, TRUST_LEAD, LearnedStore, StopMap, lead_reach,
)
from openpilot.selfdrive.nap_stopmap.stopmapd import LEAD_STABLE_S, LeadGate

LAT0, LON0 = 44.95, -93.10
MY = 111320.0
MX = MY * math.cos(math.radians(LAT0))


def at(north_m: float = 0.0, east_m: float = 0.0) -> tuple[float, float]:
  return LAT0 + north_m / MY, LON0 + east_m / MX


def stop_north(d, flags=FLAG_DIRECTED, brg=0.0):
  la, lo = at(d)
  return Approach(la, lo, brg, flags)


def smap(apps, tmp_path, learned=None):
  return StopMap(seed=apps, learned=learned or LearnedStore(str(tmp_path / "learned.json")))


# --- seed ---------------------------------------------------------------------------------------

def test_seed_round_trip_and_bbox(tmp_path):
  apps = [Approach(44.95, -93.1, 90.0, FLAG_DIRECTED), Approach(45.1, -93.4, 271.4, FLAG_ALL_WAY | FLAG_JUNCTION),
          Approach(44.95, -93.1, 90.0, FLAG_DIRECTED)]  # duplicate dropped
  blob = seed.encode(apps)
  got = seed.decode(blob)
  assert len(got) == 2
  for a, b in zip(sorted(got), sorted(set(apps)), strict=True):
    assert abs(a.lat - b.lat) < 1e-5 and abs(a.lon - b.lon) < 1e-5
    assert abs((a.bearing - b.bearing + 180) % 360 - 180) <= 360 / 256
    assert a.flags == b.flags
  p = tmp_path / "stops_xx.bin"
  p.write_bytes(blob)
  bb = seed.read_bbox(str(p))
  assert bb is not None and bb[0] == pytest.approx(44.95) and bb[3] == pytest.approx(-93.1)
  with pytest.raises(ValueError):
    seed.decode(b"junk")


def test_packaged_seed_files_cover_the_states_and_stay_small():
  files = seed.seed_files()
  names = {re.match(r"stops_([a-z]+)\d*\.bin$", os.path.basename(f)).group(1) for f in files}
  assert {"mn", "sd", "nd", "ia", "wi", "il", "in", "ky"} <= names
  assert all(os.path.getsize(f) < 120_000 for f in files)
  mn = [f for f in files if os.path.basename(f) == "stops_mn.bin"][0]
  bb = seed.read_bbox(mn)
  assert bb is not None and bb[0] < 44.95 < bb[2] and bb[1] < -93.1 < bb[3]


def test_lazy_loading_decodes_only_the_files_around_the_car(tmp_path):
  m = StopMap(learned=LearnedStore(str(tmp_path / "l.json")))
  assert m.n_seed == 0
  m.ahead(LAT0, LON0, 0.0)   # St Paul: Minnesota (and nothing in Kentucky)
  assert any("stops_mn" in p for p in m.loaded) and not any("stops_ky" in p for p in m.loaded)
  assert m.n_seed > 1000


# --- matcher ------------------------------------------------------------------------------------

def test_our_approach_matches_at_the_line(tmp_path):
  m = smap([stop_north(120.0)], tmp_path).ahead(LAT0, LON0, 0.0)
  assert m is not None and m.dist_m == pytest.approx(120.0, abs=1.5) and m.source == SRC_OSM


@pytest.mark.parametrize("brg", [90.0, 270.0, 180.0])
def test_cross_street_and_opposite_approaches_do_not_count(tmp_path, brg):
  assert smap([stop_north(80.0, brg=brg)], tmp_path).ahead(LAT0, LON0, 0.0) is None


def test_behind_and_beside_do_not_count(tmp_path):
  assert smap([stop_north(-20.0)], tmp_path).ahead(LAT0, LON0, 0.0) is None
  la, lo = at(30.0, 40.0)   # a parallel road
  assert smap([Approach(la, lo, 0.0, FLAG_DIRECTED)], tmp_path).ahead(LAT0, LON0, 0.0) is None


def test_nearest_stop_ahead_wins(tmp_path):
  m = smap([stop_north(300.0), stop_north(90.0)], tmp_path).ahead(LAT0, LON0, 0.0)
  assert m.dist_m == pytest.approx(90.0, abs=1.5)


def test_non_finite_gps_never_matches(tmp_path):
  s = smap([stop_north(50.0)], tmp_path)
  assert s.ahead(LAT0, LON0, math.nan) is None and s.ahead(math.nan, LON0, 0.0) is None


def test_trust_needs_straight_geometry_and_a_resolved_direction(tmp_path):
  assert smap([stop_north(150.0)], tmp_path).ahead(LAT0, LON0, 0.0).trust == TRUST_LEAD
  # an undirected two-way OSM stop: verify-only
  assert smap([stop_north(150.0, flags=0)], tmp_path).ahead(LAT0, LON0, 0.0).trust == 0
  # a curve before the stop (bearing 30 deg off): matches, but no lead
  m = smap([stop_north(150.0, brg=30.0)], tmp_path).ahead(LAT0, LON0, 0.0)
  assert m is not None and m.trust == 0
  # beyond the lead reach at low speed
  m = smap([stop_north(400.0)], tmp_path).ahead(LAT0, LON0, 0.0, lead_m=lead_reach(10.0))
  assert m is not None and m.trust == 0
  # ... but in reach at 55 mph
  m = smap([stop_north(400.0)], tmp_path).ahead(LAT0, LON0, 0.0, lead_m=lead_reach(24.6))
  assert m.trust == TRUST_LEAD


def test_lead_reach_scales_with_speed():
  assert lead_reach(0.0) == LEAD_REACH_M and lead_reach(math.nan) == LEAD_REACH_M
  assert LEAD_REACH_M < lead_reach(20.0) < LEAD_REACH_MAX_M
  assert lead_reach(40.0) == LEAD_REACH_MAX_M


def test_lead_gate_needs_the_same_trusted_stop_for_a_while():
  g = LeadGate()
  m = types.SimpleNamespace(lat=LAT0, lon=LON0, trust=TRUST_LEAD)
  assert g.update(m, 0.0) == 0
  assert g.update(m, LEAD_STABLE_S - 0.1) == 0
  assert g.update(m, LEAD_STABLE_S + 0.1) == TRUST_LEAD
  other = types.SimpleNamespace(lat=LAT0 + 0.001, lon=LON0, trust=TRUST_LEAD)
  assert g.update(other, LEAD_STABLE_S + 0.2) == 0          # a different stop restarts the clock
  assert g.update(None, 10.0) == 0
  assert g.update(types.SimpleNamespace(lat=LAT0, lon=LON0, trust=0), 20.0) == 0


# --- learned store ------------------------------------------------------------------------------

def test_learned_store_merge_active_rules_and_persistence(tmp_path):
  p = str(tmp_path / "nap" / "learned.json")
  st = LearnedStore(p)
  la, lo = at(100.0)
  a = st.add(la, lo, 0.0, SRC_INTENT, "drive1", now=1.0)
  assert not a.active                                         # model-only is never active
  b = st.add(*at(108.0), 0.0, SRC_INTENT, "drive1", now=2.0)  # same drive again
  assert b is a and not a.active and a.hits == 2
  st.add(*at(104.0), 2.0, SRC_INTENT, "drive2", now=3.0)
  assert not a.active and len(st.items) == 1                  # two drives still a candidate
  c = st.add(*at(500.0), 0.0, SRC_CAM, "drive1", now=4.0)
  assert c.active                                             # a camera confirmation counts at once
  st.add(*at(100.0), 180.0, SRC_INTENT, "drive3")             # the opposite approach is another stop
  assert len(st.items) == 3
  assert st.save()
  st2 = LearnedStore(p)
  assert len(st2.items) == 3 and sum(s.active for s in st2.items) == 1
  # someone else clears the file: refresh sees it
  other = LearnedStore(p)
  assert other.clear() == 3 and other.save()
  os.utime(p, (st2.mtime + 5, st2.mtime + 5))
  assert st2.refresh() and st2.items == []


def test_camera_confirmation_promotes_an_intent_candidate(tmp_path):
  st = LearnedStore(str(tmp_path / "l.json"))
  for d, t in (("d1", 1.0), ("d2", 2.0)):
    st.add(*at(200.0), 0.0, SRC_INTENT, d, now=t)
  assert len(st.items) == 1 and not st.items[0].active
  cam = st.add(*at(205.0), 1.0, SRC_CAM, "d3", now=3.0)
  assert cam is st.items[0] and cam.kind == SRC_CAM and cam.active
  assert len(st.items) == 1 and cam.hits == 3 and set(cam.drives) == {"d1", "d2", "d3"}
  f = (cam.lat - LAT0) * MY
  assert abs(f - 205.0) < 1.5                                 # the camera line replaces the intent mean


def test_model_only_candidate_never_matches_or_leads(tmp_path):
  """A model-only spot, even after several drives, is log-only: no planner match, no early slowdown."""
  st = LearnedStore(str(tmp_path / "l.json"))
  for d in ("d1", "d2", "d3"):
    st.add(*at(200.0), 0.0, SRC_INTENT, d)
  assert smap([], tmp_path, learned=st).ahead(LAT0, LON0, 0.0) is None


def test_camera_confirmed_learned_stop_matches_and_leads(tmp_path):
  st = LearnedStore(str(tmp_path / "l.json"))
  st.add(*at(200.0), 0.0, SRC_CAM, "d1")
  st.add(*at(60.0), 0.0, SRC_INTENT, "d1")                    # a model-only candidate is ignored
  m = smap([], tmp_path, learned=st).ahead(LAT0, LON0, 0.0)
  assert m is not None and m.source == SRC_CAM and m.dist_m == pytest.approx(200.0, abs=1.5)
  assert m.trust == TRUST_LEAD


def test_old_two_drive_intent_file_is_no_longer_active(tmp_path):
  """A file written under the old 2-drive activation rule stays a candidate until a camera hit."""
  p = tmp_path / "l.json"
  p.write_text(json.dumps({"version": 1, "stops": [
    {"lat": LAT0 + 200 / MY, "lon": LON0, "brg": 0.0, "kind": SRC_INTENT,
     "drives": ["d1", "d2"], "hits": 2, "t": 1.0}]}))
  st = LearnedStore(str(p))
  assert len(st.items) == 1 and not st.items[0].active
  assert smap([], tmp_path, learned=st).ahead(LAT0, LON0, 0.0) is None


def test_corrupt_learned_file_is_empty_not_a_crash(tmp_path):
  p = tmp_path / "l.json"
  p.write_text("{not json")
  assert LearnedStore(str(p)).items == []


# --- learner ------------------------------------------------------------------------------------

def _drive(learner, req=7, stop_at=100.0, v0=12.0, light=False, lead=False, cam=False, stop=True, t0=0.0):
  """Drive north at LAT0 from 0 m, slowing to a stop with its front at stop_at (or a roll-through)."""
  t, x, v = t0, 0.0, v0
  a = -v0 * v0 / (2.0 * stop_at)
  while x < stop_at + 30.0 and t - t0 < 60.0:
    la, lo = at(x)
    learner.step(Tick(t=t, lat=la, lon=lo, bearing=0.0, gps_ok=True, v=v, req=req if x < stop_at + 5 else 0,
                      cam_sign=cam, cam_sign_dist=(stop_at + 2.0 - x) if cam else -1.0, light_seen=light, lead_near=lead))
    if stop and v <= 0.05:
      break
    v = max(0.0 if stop else 4.0, v + a * 0.1)
    x += v * 0.1
    t += 0.1
  learner.step(Tick(t=t + 50.0, lat=LAT0, lon=LON0, bearing=0.0, gps_ok=True, v=10.0, req=0))


def test_camera_confirmed_stop_is_learned_at_once(tmp_path):
  m = smap([], tmp_path)
  _drive(StopLearner(m, "d1"), cam=True)
  assert len(m.learned.items) == 1 and m.learned.items[0].kind == SRC_CAM and m.learned.items[0].active
  s = m.learned.items[0]
  f = (s.lat - LAT0) * MY
  assert abs(f - 102.0) < 4.0
  # that active learned stop is what the planner would use (early regen when trusted)
  hit = smap([], tmp_path, learned=m.learned).ahead(LAT0, LON0, 0.0)
  assert hit is not None and hit.source == SRC_CAM and hit.trust == TRUST_LEAD


def test_night_camera_confirmation_is_learned_the_same(tmp_path):
  """Any camera confirmation counts: learning has no daylight gate (night is a little less common)."""
  m = smap([], tmp_path)
  _drive(StopLearner(m, "night1"), cam=True)
  assert m.learned.items[0].active and m.learned.items[0].kind == SRC_CAM
  assert smap([], tmp_path, learned=m.learned).ahead(LAT0, LON0, 0.0) is not None


def test_model_intent_is_log_only_even_after_two_drives(tmp_path):
  m = smap([], tmp_path)
  _drive(StopLearner(m, "d1"))
  assert len(m.learned.items) == 1 and not m.learned.items[0].active
  _drive(StopLearner(m, "d1"), t0=500.0)
  assert not m.learned.items[0].active
  _drive(StopLearner(m, "d2"), t0=1000.0)
  assert len(m.learned.items) == 1 and m.learned.items[0].kind == SRC_INTENT
  assert not m.learned.items[0].active
  assert smap([], tmp_path, learned=m.learned).ahead(LAT0, LON0, 0.0) is None


def test_camera_promotes_a_logged_intent_and_then_it_leads(tmp_path):
  m = smap([], tmp_path)
  for d, t0 in (("d1", 0.0), ("d2", 500.0)):
    _drive(StopLearner(m, d), t0=t0)
  assert not m.learned.items[0].active
  _drive(StopLearner(m, "d3"), cam=True, t0=1000.0)
  s = m.learned.items[0]
  assert len(m.learned.items) == 1 and s.kind == SRC_CAM and s.active
  hit = smap([], tmp_path, learned=m.learned).ahead(LAT0, LON0, 0.0)
  assert hit is not None and hit.source == SRC_CAM and hit.trust == TRUST_LEAD


@pytest.mark.parametrize("kw", [{"light": True}, {"lead": True}, {"stop": False}])
def test_phantom_guards(tmp_path, kw):
  """Not learned: a light was seen, a lead was near (queueing), or the car never stopped."""
  m = smap([], tmp_path)
  for d in ("d1", "d2", "d3"):
    _drive(StopLearner(m, d), **kw)
  assert m.learned.items == []


def test_intent_at_a_mapped_stop_is_not_duplicated(tmp_path):
  m = smap([stop_north(102.0)], tmp_path)
  for d in ("d1", "d2"):
    _drive(StopLearner(m, d))
  assert m.learned.items == []


# --- CLI ----------------------------------------------------------------------------------------

def test_cli_status_learned_and_clear(tmp_path, capsys):
  p = str(tmp_path / "l.json")
  st = LearnedStore(p)
  st.add(*at(10.0), 0.0, SRC_CAM, "d1")
  st.add(*at(900.0), 0.0, SRC_INTENT, "d1")
  st.save()
  assert cli.main(["status"], path=p) == 0
  out = capsys.readouterr().out
  assert "seed:" in out and "learned: 2 (1 active, 1 candidate)" in out
  assert cli.main(["learned"], path=p) == 0
  out = capsys.readouterr().out
  assert out.count("\n") == 2 and "* active    camera" in out and "  candidate intent" in out
  assert cli.main(["clear-learned"], path=p) == 0
  assert "cleared 2" in capsys.readouterr().out
  with open(p) as fh:
    assert json.load(fh)["stops"] == []
  assert cli.main(["learned"], path=p) == 0 and "no learned stops" in capsys.readouterr().out
  assert cli.main(["bogus"], path=p) == 2


# --- planner input ------------------------------------------------------------------------------

class _SM(dict):
  def __init__(self, msg, age_s=0.1, seen=True):
    super().__init__(stopMapNAP=msg)
    self.seen = {"stopMapNAP": seen}
    self.logMonoTime = {"modelV2": int(10e9), "stopMapNAP": int(10e9 - age_s * 1e9)}


def test_planner_stop_map_input():
  from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
  from openpilot.selfdrive.controls.lib.nap_model_speed import NODE_STOP, STOPLINE_M
  f = LongitudinalPlanner._stop_map_input
  msg = types.SimpleNamespace(active=True, distM=85.0, trust=TRUST_LEAD)
  assert f(_SM(msg)) == {"node_kind": NODE_STOP, "node_dist": 85.0 + STOPLINE_M, "map_lead": True}
  assert f(_SM(types.SimpleNamespace(active=True, distM=85.0, trust=0)))["map_lead"] is False
  assert f(_SM(msg, age_s=2.0)) == {}                                             # stale
  assert f(_SM(msg, seen=False)) == {}
  assert f(_SM(types.SimpleNamespace(active=False, distM=-1.0, trust=0))) == {}
  assert f(_SM(types.SimpleNamespace(active=True, distM=math.nan, trust=1))) == {}


def test_texas_seed_files_exist_compact_and_cover_south_texas():
  tx_files = [p for p in seed.seed_files() if os.path.basename(p).startswith("stops_tx")]
  assert tx_files
  for p in tx_files:
    assert os.path.getsize(p) < 120_000
  apps = [a for p in tx_files for a in seed.load_file(p)]
  assert len(apps) > 50_000
  south_tx = [a for a in apps if 27.6 <= a.lat <= 28.2 and -97.7 <= a.lon <= -97.2]
  assert len(south_tx) > 100
