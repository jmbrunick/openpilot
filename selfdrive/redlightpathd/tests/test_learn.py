"""Unmapped surroundings: 2 s scan, escalation, commit by head distance, and learning signals."""
import math
import os
import sqlite3

import pytest

from openpilot.selfdrive.redlightpathd import gate as g
from openpilot.selfdrive.redlightpathd import redlightpathd as rd
from openpilot.selfdrive.redlightpathd import signal_layer as sl
from openpilot.selfdrive.redlightpathd.tests.test_daemon import NONE, RED, UNKNOWN, Frames, frame, step

K = 111194.9266
LAT, LON = 44.9, -93.2


def test_unknown_map_scans_every_two_seconds_not_every_tick():
  core = rd.RedLightPath()
  fr = Frames(frame())
  gates = [step(core, fr, now=float(t), speed=20.0, map_res=UNKNOWN)["gate"] for t in range(10)]
  assert gates.count(g.CHECKED) == 5 and fr.calls == 5
  assert gates[0] == g.CHECKED and gates[1] == g.NO_DATA


def test_mapped_signal_ahead_still_scans_every_tick():
  core = rd.RedLightPath()
  fr = Frames(frame())
  for t in range(6):
    step(core, fr, now=float(t), speed=10.0, map_res=g.MapResult(g.MAP_SIGNAL_AHEAD, 120.0, 150.0))
  assert fr.calls == 6


def test_detection_escalates_to_every_tick_then_falls_back():
  core = rd.RedLightPath()
  green = Frames(frame())
  assert step(core, Frames(RED), now=0.0, speed=10.0, map_res=UNKNOWN)["redInPath"]       # found on a low-rate scan
  for t in (1.0, 2.0, 3.0, 4.0):
    assert step(core, green, now=t, speed=10.0, map_res=UNKNOWN)["gate"] == g.CHECKED     # escalated: every tick
  assert core.escalate_until == pytest.approx(rd.ESCALATE_S)
  assert step(core, green, now=7.0, speed=10.0, map_res=UNKNOWN)["gate"] == g.CHECKED
  assert step(core, green, now=8.0, speed=10.0, map_res=UNKNOWN)["frameReason"] == "low_rate"   # back to every 2 s
  assert step(core, green, now=9.0, speed=10.0, map_res=UNKNOWN)["gate"] == g.CHECKED


def test_escalation_also_applies_where_the_map_says_none():
  core = rd.RedLightPath()
  assert step(core, Frames(RED), now=0.0, speed=10.0, map_res=NONE)["redInPath"]
  out = step(core, Frames(RED), now=1.0, speed=10.0, map_res=NONE)
  assert out["gate"] == g.CHECKED and out["redInPath"] and out["streak"] == 2


def test_unmapped_late_red_is_not_reacted_to_but_is_reported_to_the_learner():
  core = rd.RedLightPath()
  fr = Frames(RED)                                  # head at 60 m, car at 20 m/s: 3.0 s out
  out = step(core, fr, now=0.0, speed=20.0, map_res=UNKNOWN)
  assert out["frameReason"] == "committed" and not out["redInPath"] and out["streak"] == 0
  assert core.sighting and core.sighting["suppressed"] and core.sighting["dist_m"] == pytest.approx(60.0, rel=0.15)
  assert core.escalate_until < 0                    # no escalation for a suppressed first sighting


def test_unmapped_red_seen_early_is_reacted_to_and_stays_checked_when_close():
  core = rd.RedLightPath()
  out = step(core, Frames(frame([(60.0, 0.2, 5.3)])), now=0.0, speed=10.0, map_res=UNKNOWN)   # 6 s out
  assert out["redInPath"] and not core.sighting["suppressed"]
  out = step(core, Frames(frame([(30.0, 0.2, 5.3)])), now=1.0, speed=12.0, map_res=UNKNOWN)   # 2.5 s: stop in progress
  assert out["redInPath"] and out["frameReason"] == ""


def test_sighting_is_none_for_mapped_signals_and_empty_ticks():
  core = rd.RedLightPath()
  step(core, Frames(RED), now=0.0, speed=10.0, map_res=g.MapResult(g.MAP_SIGNAL_AHEAD, 120.0, 150.0))
  assert core.sighting is None
  step(core, Frames(frame()), now=0.0, speed=10.0, map_res=UNKNOWN)
  assert core.sighting is None


# ---------------------------------------------------------------- learned store

def at(dn=0.0, de=0.0):
  return LAT + dn / K, LON + de / (K * math.cos(math.radians(LAT)))


def test_three_separate_passes_promote_a_signal(tmp_path):
  p = str(tmp_path / sl.LEARNED_FILE)
  assert sl.record_pass(p, *at(), 1000.0) == "new"
  assert sl.record_pass(p, *at(12, 8), 1000.0 + 700.0) == "confirmed"
  assert sl.learned_summary(p)["signals"] == []                      # two passes: still a candidate
  assert sl.record_pass(p, *at(-10, 5), 1000.0 + 1500.0) == "promoted"
  s = sl.learned_summary(p)
  assert len(s["signals"]) == 1 and s["signals"][0][2] == 3 and s["candidates"] == []
  la, lo, _ = s["signals"][0]
  assert math.hypot((la - LAT) * K, (lo - LON) * K * math.cos(math.radians(LAT))) < 15.0
  assert sl.record_pass(p, *at(5, 5), 9000.0) == "known"


def test_same_queue_does_not_count_twice_and_far_sightings_are_separate(tmp_path):
  p = str(tmp_path / sl.LEARNED_FILE)
  sl.record_pass(p, *at(), 1000.0)
  assert sl.record_pass(p, *at(3, 3), 1100.0) == "same_pass"        # 100 s later: same queue
  assert sl.record_pass(p, *at(500, 0), 5000.0) == "new"            # 500 m away: another place
  assert len(sl.learned_summary(p)["candidates"]) == 2


def test_candidates_are_not_read_by_the_gate_but_promoted_signals_are(tmp_path):
  p = str(tmp_path / sl.LEARNED_FILE)
  sl.record_pass(p, *at(), 1000.0)
  sm = g.SignalMap(lambda: [p])
  lat0, lon0 = at(-100)
  assert sm.lookup(0.0, lat0, lon0, 0.0, 15.0).state == g.MAP_UNKNOWN          # candidate only
  sl.record_pass(p, *at(), 2000.0)
  sl.record_pass(p, *at(), 3000.0)
  assert sm.lookup(30.0, lat0, lon0, 0.0, 15.0).state == g.MAP_SIGNAL_AHEAD    # promoted


def test_a_learned_signal_never_makes_its_surroundings_look_mapped(tmp_path):
  """Learned file says 'signal ahead' or nothing: a car 2 km from it still scans the camera (unknown)."""
  p = str(tmp_path / sl.LEARNED_FILE)
  for t in (1000.0, 2000.0, 3000.0):
    sl.record_pass(p, *at(), t)
  sm = g.SignalMap(lambda: [p])
  lat2, lon2 = at(-2000)
  assert sm.lookup(0.0, lat2, lon2, 0.0, 15.0).state == g.MAP_UNKNOWN          # not "none"
  lat3, lon3 = at(-60, 300)
  assert sm.lookup(30.0, lat3, lon3, 0.0, 15.0).state == g.MAP_UNKNOWN


def test_learned_file_is_in_the_default_paths_and_clear_removes_it(tmp_path):
  osm = str(tmp_path)
  assert os.path.basename(sl.layer_paths(osm)[-1]) == sl.LEARNED_FILE
  p = os.path.join(osm, sl.LEARNED_FILE)
  sl.record_pass(p, *at(), 1000.0)
  assert sl.clear_learned(osm) is True and not os.path.exists(p)
  assert sl.clear_learned(osm) is False
  assert sl.learned_summary(p) == {"signals": [], "candidates": []}


# ---------------------------------------------------------------- tracker

class Fix:
  def __init__(self, bearing=0.0):
    self.lat, self.lon, self.bearing = LAT, LON, bearing


def make_tracker(tmp_path, mapped_signals=()):
  osm = tmp_path / "osm"
  osm.mkdir(parents=True, exist_ok=True)
  pack = osm / "traffic.sqlite"
  con = sqlite3.connect(pack)
  con.execute("CREATE TABLE traffic_signals(lat REAL, lon REAL)")
  con.executemany("INSERT INTO traffic_signals VALUES(?,?)", list(mapped_signals))
  con.commit()
  con.close()
  tr = sl.LearnTracker(lambda: str(osm), paths_fn=lambda: [str(pack), str(osm / sl.LEARNED_FILE)])
  return tr, str(osm / sl.LEARNED_FILE)


def sight(d, conf=0.8):
  return {"dist_m": d, "conf": conf, "suppressed": False}


def drive_pass(tr, t0, dists=(90.0, 70.0, 50.0, 30.0), conf=0.8, bearing=0.0):
  for i, d in enumerate(dists):
    la, lo = at(-d + 100.0)                      # car moves toward a head at (100 m north of LAT)
    tr.update(t0 + i, sight(d, conf), la, lo, bearing, True)
  tr.update(t0 + len(dists) + sl.PASS_END_S + 1.0, None, la, lo, bearing, True)   # pass ends


def test_tracker_places_the_signal_from_the_closest_good_tick(tmp_path):
  tr, path = make_tracker(tmp_path)
  drive_pass(tr, 0.0)
  assert tr.events and tr.events[0][0] == "new"
  la, lo = tr.events[0][1], tr.events[0][2]
  assert math.hypot((la - at(100.0)[0]) * K, (lo - LON) * K * 0.7) < 3.0
  assert sl.learned_summary(path)["candidates"]


def test_tracker_promotes_after_three_passes_and_ignores_weak_or_mapped(tmp_path):
  tr, path = make_tracker(tmp_path)
  for t0 in (0.0, 1000.0, 2000.0):
    drive_pass(tr, t0)
  assert [e[0] for e in tr.events] == ["new", "confirmed", "promoted"]
  assert len(sl.learned_summary(path)["signals"]) == 1
  tr2, path2 = make_tracker(tmp_path / "b", mapped_signals=[at(100.0)])        # a mapped signal explains it
  drive_pass(tr2, 0.0)
  assert [e[0] for e in tr2.events] == ["mapped"] and not os.path.exists(path2)
  tr3, path3 = make_tracker(tmp_path / "c")
  drive_pass(tr3, 0.0, conf=0.2)                                               # weak sightings are not learned
  drive_pass(tr3, 500.0, dists=(5.0, 8.0))                                     # too close to place
  assert tr3.events == [] and not os.path.exists(path3)


def test_tracker_needs_a_fresh_heading(tmp_path):
  tr, _ = make_tracker(tmp_path)
  la, lo = at()
  tr.update(0.0, sight(60.0), la, lo, 0.0, False)
  tr.update(30.0, None, la, lo, 0.0, False)
  assert tr.events == []


def test_cli_learned_and_clear(tmp_path, monkeypatch, capsys):
  from openpilot.selfdrive.mapd import db_paths
  monkeypatch.setattr(db_paths, "osm_dir", lambda: str(tmp_path))
  assert sl.main(["learned"]) == 0 and "0 learned signals" in capsys.readouterr().out
  for t in (1000.0, 2000.0):
    sl.record_pass(str(tmp_path / sl.LEARNED_FILE), *at(), t)
  assert sl.main(["learned"]) == 0
  out = capsys.readouterr().out
  assert "0 learned signals" in out and "1 candidates" in out and "seen on 2 passes" in out
  monkeypatch.setattr(sl, "_seed_checked", set())
  assert sl.main(["status"]) == 0 and "1 candidates waiting for 3 passes" in capsys.readouterr().out
  assert sl.main(["clear-learned"]) == 0 and "Cleared" in capsys.readouterr().out
  assert sl.main(["clear-learned"]) == 0 and "Nothing learned" in capsys.readouterr().out
