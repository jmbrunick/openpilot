"""Unit tests for the startup one-shot scan (low priority + CPU headroom) and in-motion reboot latch."""
from __future__ import annotations

import json
import os
import stat
from pathlib import Path

from openpilot.selfdrive.ev.driver_profiles.controller import (
  STATE_EMPTY,
  STATE_IDENTIFIED,
  STATE_IDENTIFYING,
  DriverProfileController,
)
from openpilot.selfdrive.ev.driver_profiles.cpu_gate import CpuHeadroomGate, set_low_priority
from openpilot.selfdrive.ev.driver_profiles.face_features import extract_descriptor
from openpilot.selfdrive.ev.driver_profiles.presence import (
  GTW_DRIVER_PRESENT_MASK,
  GTW_STATUS_ADDR,
  DriverPresenceTracker,
)
from openpilot.selfdrive.ev.driver_profiles.store import DriverProfileStore, latch_path
from openpilot.selfdrive.ev.driver_profiles.tests.test_driver_profiles import FakeParams, _render_synthetic_face

PRESENT = [(GTW_STATUS_ADDR, bytes([GTW_DRIVER_PRESENT_MASK]))]
EMPTY = [(GTW_STATUS_ADDR, bytes([0x00]))]


def _desc(person: str):
  img, bbox = _render_synthetic_face(person)
  d = extract_descriptor(img, bbox, now=1.0)
  assert d is not None
  return d


class Capture:
  def __init__(self, desc):
    self.desc = desc
    self.calls = 0

  def __call__(self, _now):
    self.calls += 1
    return self.desc


class Clock:
  def __init__(self, t=1_000_000.0):
    self.t = t

  def __call__(self):
    return self.t


def _seed_two_drivers(tmp_path: Path):
  store = DriverProfileStore(base_dir=tmp_path)
  store.create_profile(_desc("A"), {"EVFollowDistanceCity": 2, "EVQuietChimesLevel": 1}, now=1.0)
  store.create_profile(_desc("B"), {"EVFollowDistanceCity": 6, "EVQuietChimesLevel": 3}, now=2.0)
  store.active_profile_id = None
  store.save()
  return store


# ---------------------------------------------------------------------------
# Startup one-shot scan: cold boot while already rolling + CPU headroom gate
# ---------------------------------------------------------------------------

def test_cold_boot_while_rolling_waits_for_cpu_headroom_then_scans_once(tmp_path: Path):
  _seed_two_drivers(tmp_path)
  load = {"v": 3.0}  # heavy boot load
  gate = CpuHeadroomGate(load_reader=lambda: load["v"], max_load_per_cpu=0.7, timeout_s=120.0)
  store = DriverProfileStore(base_dir=tmp_path)
  ctrl = DriverProfileController(store=store, headroom_gate=gate)
  params = FakeParams({"EVFollowDistanceCity": 4, "EVQuietChimesLevel": 1})
  cap = Capture(_desc("A"))

  events = []
  for t in (10.0, 11.0, 12.0, 13.0):
    r = ctrl.step(now=t, params=params, onroad=True, v_ego=15.0, face_detected=True, capture_fn=cap, can_frames=PRESENT)
    events.append(r.event)
  assert ctrl.session_state == STATE_IDENTIFYING
  assert cap.calls == 0, "must wait while CPU load is high"
  assert not ctrl.needs_camera, "camera stays closed while waiting for headroom"

  load["v"] = 0.3  # load settled
  r = ctrl.step(now=14.5, params=params, onroad=True, v_ego=15.0, face_detected=True, capture_fn=cap, can_frames=PRESENT)
  assert r.event == "profile_applied", r.event
  assert r.active_profile_id == "driver_1"
  assert ctrl.session_state == STATE_IDENTIFIED
  assert params.get("EVFollowDistanceCity") == 2
  assert cap.calls == 1

  # Locked for the rest of the drive: no further camera scans in motion
  for t in (16.0, 20.0, 60.0, 120.0):
    ctrl.step(now=t, params=params, onroad=True, v_ego=20.0, face_detected=True, capture_fn=cap, can_frames=PRESENT)
  assert cap.calls == 1


def test_headroom_gate_generous_timeout_and_unreadable_load():
  gate = CpuHeadroomGate(load_reader=lambda: 5.0, timeout_s=30.0)
  assert not gate.ready(0.0)
  assert not gate.ready(29.0)
  assert gate.ready(30.0), "after the generous timeout the scan proceeds"
  gate2 = CpuHeadroomGate(load_reader=lambda: None)
  assert gate2.ready(0.0)
  set_low_priority()  # best-effort; must never raise
  assert os.nice(0) >= 0


def test_startup_timeout_does_not_count_time_waiting_for_headroom(tmp_path: Path):
  _seed_two_drivers(tmp_path)
  load = {"v": 3.0}
  gate = CpuHeadroomGate(load_reader=lambda: load["v"], timeout_s=600.0)
  ctrl = DriverProfileController(store=DriverProfileStore(base_dir=tmp_path), headroom_gate=gate)
  params = FakeParams({"EVFollowDistanceCity": 4})
  cap = Capture(None)
  for i in range(200):
    ctrl.step(now=10.0 + i, params=params, onroad=True, v_ego=12.0, face_detected=False, capture_fn=cap, can_frames=PRESENT)
  assert cap.calls == 0
  load["v"] = 0.1
  cap.desc = _desc("B")
  r = ctrl.step(now=215.0, params=params, onroad=True, v_ego=12.0, face_detected=True, capture_fn=cap, can_frames=PRESENT)
  assert r.event == "profile_applied" and r.active_profile_id == "driver_2"


def test_only_initial_startup_scan_may_run_in_motion(tmp_path: Path):
  _seed_two_drivers(tmp_path)
  ctrl = DriverProfileController(store=DriverProfileStore(base_dir=tmp_path))
  params = FakeParams({"EVFollowDistanceCity": 4})
  cap = Capture(_desc("A"))
  # First (startup) session completes in motion
  r = ctrl.step(now=10.0, params=params, onroad=True, v_ego=10.0, face_detected=True, capture_fn=cap, can_frames=PRESENT)
  assert r.event == "profile_applied" and cap.calls == 1
  # Seat exit while parked
  ctrl.step(now=20.0, params=params, onroad=True, v_ego=0.0, face_detected=False, capture_fn=cap, can_frames=EMPTY)
  r = ctrl.step(now=24.5, params=params, onroad=True, v_ego=0.0, face_detected=False, capture_fn=cap, can_frames=EMPTY)
  assert r.event == "session_reset"
  # Later seat entry while moving (not startup) -> no in-motion scan
  for t in (30.0, 31.0, 32.0):
    ctrl.step(now=t, params=params, onroad=True, v_ego=8.0, face_detected=True, capture_fn=cap, can_frames=PRESENT)
  assert ctrl.session_state == STATE_IDENTIFYING
  assert cap.calls == 1
  # Once stopped, the normal parked scan runs
  cap.desc = _desc("B")
  r = ctrl.step(now=40.0, params=params, onroad=True, v_ego=0.0, face_detected=True, capture_fn=cap, can_frames=PRESENT)
  assert r.event == "profile_applied" and r.active_profile_id == "driver_2" and cap.calls == 2


def test_fallback_presence_allows_startup_entry_in_motion_only_once():
  tr = DriverPresenceTracker(fallback_delay_s=1.5)
  assert not tr.step(now=1.0, onroad=True, v_ego=14.0, face_detected=True).seat_entered
  ev = tr.step(now=2.6, onroad=True, v_ego=14.0, face_detected=True)
  assert ev.seated and ev.seat_entered and ev.source == "fallback"
  # Offroad resets; a later in-motion entry without startup is not allowed
  tr.step(now=5.0, onroad=False, v_ego=0.0, face_detected=False)
  tr.step(now=6.0, onroad=True, v_ego=14.0, face_detected=True)
  ev = tr.step(now=8.0, onroad=True, v_ego=14.0, face_detected=True)
  assert not ev.seated and not ev.seat_entered


# ---------------------------------------------------------------------------
# In-motion reboot latch
# ---------------------------------------------------------------------------

def test_in_motion_reboot_latch_resumes_same_driver_without_scan(tmp_path: Path):
  _seed_two_drivers(tmp_path)
  clock = Clock()
  lp = latch_path(tmp_path)

  # Session 1: Person B sits parked, identified as Driver 2, then drives
  ctrl = DriverProfileController(store=DriverProfileStore(base_dir=tmp_path), wall_clock=clock)
  params = FakeParams({"EVFollowDistanceCity": 4, "EVQuietChimesLevel": 1})
  cap = Capture(_desc("B"))
  r = ctrl.step(now=10.0, params=params, onroad=True, v_ego=0.0, face_detected=True, capture_fn=cap, can_frames=PRESENT)
  assert r.active_profile_id == "driver_2" and ctrl.session_state == STATE_IDENTIFIED
  assert not lp.exists(), "no latch while parked"
  ctrl.step(now=12.0, params=params, onroad=True, v_ego=12.0, face_detected=True, capture_fn=cap, can_frames=PRESENT)
  assert lp.exists()
  data = json.loads(lp.read_text())
  assert data["active_profile_id"] == "driver_2" and data["in_motion"] is True
  assert stat.S_IMODE(os.stat(lp).st_mode) == 0o600

  # Throttled refresh: at most once per ~30 s while in motion
  # Compare the persisted latch stamp (not filesystem mtime, whose resolution can
  # make two quick writes look identical) to detect whether the latch was rewritten.
  def _stamp():
    return json.loads(lp.read_text())["updated_wall_s"]

  s0 = _stamp()
  for i in range(10):
    clock.t += 1.0
    ctrl.step(now=13.0 + i, params=params, onroad=True, v_ego=12.0, face_detected=True, capture_fn=cap, can_frames=PRESENT)
  assert _stamp() == s0, "latch must not spam disk writes"
  clock.t += 31.0
  ctrl.step(now=30.0, params=params, onroad=True, v_ego=12.0, face_detected=True, capture_fn=cap, can_frames=PRESENT)
  assert _stamp() == round(clock.t, 3) and _stamp() != s0

  # Reboot while driving: SIGTERM -> latch refreshed
  clock.t += 5.0
  ctrl.on_shutdown(12.0)
  assert json.loads(lp.read_text())["updated_wall_s"] == round(clock.t, 3)

  # Session 2: daemon restarts 60 s later, car already rolling, GTW reports present
  clock.t += 60.0
  ctrl2 = DriverProfileController(store=DriverProfileStore(base_dir=tmp_path), wall_clock=clock)
  assert ctrl2.resumed_profile_id == "driver_2"
  assert ctrl2.session_state == STATE_IDENTIFIED
  params2 = FakeParams({"EVFollowDistanceCity": 6, "EVQuietChimesLevel": 3})
  cap2 = Capture(_desc("A"))  # even if camera saw someone else, it must not be used
  # brief offroad reading during boot must not drop the resumed driver or clear the latch
  ctrl2.step(now=100.0, params=params2, onroad=False, v_ego=0.0, face_detected=False, capture_fn=cap2)
  assert ctrl2.session_state == STATE_IDENTIFIED and lp.exists()
  r = ctrl2.step(now=101.0, params=params2, onroad=True, v_ego=14.0, face_detected=True, capture_fn=cap2, can_frames=PRESENT)
  assert r.event == "resumed_after_reboot"
  for t in (102.0, 103.0, 110.0):
    ctrl2.step(now=t, params=params2, onroad=True, v_ego=14.0, face_detected=True, capture_fn=cap2, can_frames=PRESENT)
  assert cap2.calls == 0, "latched resume must skip the camera scan completely"
  assert ctrl2.session_state == STATE_IDENTIFIED and ctrl2.active_profile_id == "driver_2"

  # Mid-drive setting edit saves to the latched driver
  params2.put("EVFollowDistanceCity", 5)
  clock.t += 1.0
  r = ctrl2.step(now=112.0, params=params2, onroad=True, v_ego=14.0, face_detected=True, capture_fn=cap2, can_frames=PRESENT)
  assert r.event == "profile_updated_in_motion"
  store = DriverProfileStore(base_dir=tmp_path)
  assert store.profiles["driver_2"].settings["EVFollowDistanceCity"] == 5
  assert store.profiles["driver_1"].settings["EVFollowDistanceCity"] == 2
  assert cap2.calls == 0

  # Park + leave seat -> latch cleared, session reset; next driver scanned fresh
  ctrl2.step(now=200.0, params=params2, onroad=True, v_ego=0.0, face_detected=False, capture_fn=cap2, can_frames=EMPTY)
  r = ctrl2.step(now=204.5, params=params2, onroad=True, v_ego=0.0, face_detected=False, capture_fn=cap2, can_frames=EMPTY)
  assert r.event == "session_reset" and ctrl2.session_state == STATE_EMPTY
  assert not lp.exists()
  cap2.desc = _desc("A")
  r = ctrl2.step(now=210.0, params=params2, onroad=True, v_ego=0.0, face_detected=True, capture_fn=cap2, can_frames=PRESENT)
  assert r.event == "profile_applied" and r.active_profile_id == "driver_1" and cap2.calls == 1


def test_fallback_resume_after_in_motion_reboot_without_gtw(tmp_path: Path):
  _seed_two_drivers(tmp_path)
  clock = Clock()
  store = DriverProfileStore(base_dir=tmp_path)
  store.active_profile_id = "driver_1"
  from openpilot.selfdrive.ev.driver_profiles.store import atomic_write_json
  atomic_write_json(latch_path(tmp_path), {"active_profile_id": "driver_1", "in_motion": True, "updated_wall_s": clock.t})
  clock.t += 45.0
  ctrl = DriverProfileController(store=DriverProfileStore(base_dir=tmp_path), wall_clock=clock)
  params = FakeParams({"EVFollowDistanceCity": 2})
  cap = Capture(_desc("B"))
  for t in (1.0, 3.0, 5.0, 8.0):
    ctrl.step(now=t, params=params, onroad=True, v_ego=16.0, face_detected=True, capture_fn=cap)
  assert ctrl.session_state == STATE_IDENTIFIED and ctrl.active_profile_id == "driver_1"
  assert ctrl.presence.seated
  assert cap.calls == 0


def test_parked_shutdown_clears_latch(tmp_path: Path):
  _seed_two_drivers(tmp_path)
  clock = Clock()
  lp = latch_path(tmp_path)
  ctrl = DriverProfileController(store=DriverProfileStore(base_dir=tmp_path), wall_clock=clock)
  params = FakeParams({"EVFollowDistanceCity": 4})
  cap = Capture(_desc("A"))
  ctrl.step(now=10.0, params=params, onroad=True, v_ego=0.0, face_detected=True, capture_fn=cap, can_frames=PRESENT)
  ctrl.step(now=12.0, params=params, onroad=True, v_ego=10.0, face_detected=True, capture_fn=cap, can_frames=PRESENT)
  assert lp.exists()
  # Parked, still seated, ignition off -> parked offroad clears latch
  ctrl.step(now=60.0, params=params, onroad=True, v_ego=0.0, face_detected=True, capture_fn=cap, can_frames=PRESENT)
  assert lp.exists(), "parked but still seated and onroad keeps latch until offroad/seat exit"
  ctrl.step(now=61.0, params=params, onroad=False, v_ego=0.0, face_detected=False, capture_fn=cap, can_frames=PRESENT)
  assert not lp.exists()
  ctrl.on_shutdown(0.0)
  assert not lp.exists()

  # Next boot: no latch -> normal fresh scan
  ctrl2 = DriverProfileController(store=DriverProfileStore(base_dir=tmp_path), wall_clock=clock)
  assert ctrl2.resumed_profile_id is None
  cap2 = Capture(_desc("B"))
  r = ctrl2.step(now=70.0, params=params, onroad=True, v_ego=0.0, face_detected=True, capture_fn=cap2, can_frames=PRESENT)
  assert r.event == "profile_applied" and r.active_profile_id == "driver_2" and cap2.calls == 1


def test_in_motion_offroad_keeps_latch_for_reboot(tmp_path: Path):
  _seed_two_drivers(tmp_path)
  clock = Clock()
  lp = latch_path(tmp_path)
  ctrl = DriverProfileController(store=DriverProfileStore(base_dir=tmp_path), wall_clock=clock)
  params = FakeParams({"EVFollowDistanceCity": 4})
  cap = Capture(_desc("A"))
  ctrl.step(now=10.0, params=params, onroad=True, v_ego=0.0, face_detected=True, capture_fn=cap, can_frames=PRESENT)
  ctrl.step(now=12.0, params=params, onroad=True, v_ego=10.0, face_detected=True, capture_fn=cap, can_frames=PRESENT)
  assert lp.exists()
  ctrl.step(now=13.0, params=params, onroad=False, v_ego=10.0, face_detected=True, capture_fn=cap, can_frames=PRESENT)
  assert lp.exists(), "going offroad while still moving (reboot) keeps the latch"


def test_stale_latch_does_not_skip_scan(tmp_path: Path):
  _seed_two_drivers(tmp_path)
  clock = Clock()
  from openpilot.selfdrive.ev.driver_profiles.store import atomic_write_json
  atomic_write_json(latch_path(tmp_path), {"active_profile_id": "driver_1", "in_motion": True, "updated_wall_s": clock.t})
  clock.t += 301.0
  ctrl = DriverProfileController(store=DriverProfileStore(base_dir=tmp_path), wall_clock=clock)
  assert ctrl.resumed_profile_id is None
  assert ctrl.session_state == STATE_EMPTY
  assert not latch_path(tmp_path).exists()
  params = FakeParams({"EVFollowDistanceCity": 4})
  cap = Capture(_desc("B"))
  r = ctrl.step(now=10.0, params=params, onroad=True, v_ego=0.0, face_detected=True, capture_fn=cap, can_frames=PRESENT)
  assert r.event == "profile_applied" and r.active_profile_id == "driver_2" and cap.calls == 1


def test_latch_for_missing_profile_is_ignored(tmp_path: Path):
  _seed_two_drivers(tmp_path)
  clock = Clock()
  from openpilot.selfdrive.ev.driver_profiles.store import atomic_write_json
  atomic_write_json(latch_path(tmp_path), {"active_profile_id": "driver_9", "in_motion": True, "updated_wall_s": clock.t})
  ctrl = DriverProfileController(store=DriverProfileStore(base_dir=tmp_path), wall_clock=clock)
  assert ctrl.resumed_profile_id is None
  assert not latch_path(tmp_path).exists()
