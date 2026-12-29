"""Unit tests for dual-occlusion (sunglasses + mask/scarf) detection and the gentle low-priority retry."""
from __future__ import annotations

import cv2
import numpy as np
from pathlib import Path

from openpilot.selfdrive.ev.driver_profiles.controller import (
  RETRY_INTERVAL_S,
  STATE_EMPTY,
  STATE_IDENTIFIED,
  STATE_IDENTIFYING,
  STATE_UNRECOGNIZED,
  DriverProfileController,
)
from openpilot.selfdrive.ev.driver_profiles.cpu_gate import CpuHeadroomGate
from openpilot.selfdrive.ev.driver_profiles.face_features import (
  FaceDescriptor,
  UnusableFace,
  extract_descriptor,
  extract_face_reading,
)
from openpilot.selfdrive.ev.driver_profiles.presence import (
  GTW_DRIVER_PRESENT_MASK,
  GTW_STATUS_ADDR,
)
from openpilot.selfdrive.ev.driver_profiles.store import DriverProfileStore
from openpilot.selfdrive.ev.driver_profiles.tests.test_driver_profiles import FakeParams, _render_synthetic_face

PRESENT = [(GTW_STATUS_ADDR, bytes([GTW_DRIVER_PRESENT_MASK]))]
EMPTY = [(GTW_STATUS_ADDR, bytes([0x00]))]


def _with_mask(img: np.ndarray, bbox: tuple[int, int, int, int]) -> np.ndarray:
  """Cover the nose/mouth with a plain mask (low texture lower band)."""
  out = img.copy()
  x0, y0, x1, y1 = bbox
  cx = (x0 + x1) // 2
  cy = (y0 + y1) // 2
  cv2.rectangle(out, (cx - 78, cy + 6), (cx + 78, y1 + 5), (205, 205, 205), -1)
  return out


def _reading(person: str, sunglasses: bool = False, mask: bool = False, lighting: str = "day"):
  img, bbox = _render_synthetic_face(person, sunglasses=sunglasses, lighting=lighting)
  if mask:
    img = _with_mask(img, bbox)
  return extract_face_reading(img, bbox, sunglasses_prob=0.9 if sunglasses else 0.0, now=1.0)


def _desc(person: str) -> FaceDescriptor:
  r = _reading(person)
  assert isinstance(r, FaceDescriptor)
  return r


class Face:
  """Capture stub returning whatever the 'current' cabin view produces; counts calls."""

  def __init__(self, reading):
    self.reading = reading
    self.calls = 0
    self.call_times: list[float] = []

  def __call__(self, now):
    self.calls += 1
    self.call_times.append(float(now))
    return self.reading


def _seed_two_drivers(tmp_path: Path) -> DriverProfileStore:
  store = DriverProfileStore(base_dir=tmp_path)
  store.create_profile(_desc("A"), {"EVFollowDistanceCity": 2, "EVQuietChimesLevel": 1}, now=1.0)
  store.create_profile(_desc("B"), {"EVFollowDistanceCity": 6, "EVQuietChimesLevel": 3}, now=2.0)
  store.active_profile_id = None
  store.save()
  return store


def _run(ctrl, params, face, t0, t1, dt=1.0, v_ego=0.0, onroad=True, frames=PRESENT):
  events = []
  t = t0
  while t <= t1 + 1e-9:
    r = ctrl.step(now=t, params=params, onroad=onroad, v_ego=v_ego, face_detected=True, capture_fn=face, can_frames=frames)
    events.append((round(t, 3), r.event, ctrl.needs_camera))
    t += dt
  return events


# ---------------------------------------------------------------------------
# Detection
# ---------------------------------------------------------------------------

def test_dual_occluded_face_is_unusable_but_single_occlusion_is_usable():
  for person in ("A", "B"):
    for lighting in ("day", "night"):
      dual = _reading(person, sunglasses=True, mask=True, lighting=lighting)
      assert isinstance(dual, UnusableFace), (person, lighting, type(dual))
      assert dual.reason == "dual_occluded"
      # Legacy helper never hands back a noisy descriptor for a dual-occluded face
      img, bbox = _render_synthetic_face(person, sunglasses=True, lighting=lighting)
      assert extract_descriptor(_with_mask(img, bbox), bbox, sunglasses_prob=0.9) is None

      assert isinstance(_reading(person, sunglasses=True, lighting=lighting), FaceDescriptor)
      assert isinstance(_reading(person, mask=True, lighting=lighting), FaceDescriptor)
      assert isinstance(_reading(person, lighting=lighting), FaceDescriptor)


# ---------------------------------------------------------------------------
# Controller: defer, release camera, retry gently, identify later while moving
# ---------------------------------------------------------------------------

def test_dual_occlusion_defers_without_profile_or_lockout_then_identifies_late_in_motion(tmp_path: Path):
  _seed_two_drivers(tmp_path)
  store = DriverProfileStore(base_dir=tmp_path)
  ctrl = DriverProfileController(store=store)
  params = FakeParams({"EVFollowDistanceCity": 4, "EVQuietChimesLevel": 1})
  face = Face(_reading("B", sunglasses=True, mask=True))

  # Seat entry while parked, face covered by sunglasses + mask
  r = ctrl.step(now=10.0, params=params, onroad=True, v_ego=0.0, face_detected=True, capture_fn=face, can_frames=PRESENT)
  assert r.event == "face_occluded_retry"
  assert ctrl.session_state == STATE_IDENTIFYING
  assert ctrl.retry_backoff
  assert not ctrl.needs_camera, "camera released during backoff"
  assert len(store.profiles) == 2 and store.profiles["driver_1"].settings["EVFollowDistanceCity"] == 2

  # Pull away still covered; keep retrying gently well past the 20 s / 90 s windows
  face.calls = 0
  ev = _run(ctrl, params, face, 11.0, 200.0, dt=1.0, v_ego=14.0)
  assert ctrl.session_state == STATE_IDENTIFYING, "must not lock as UNRECOGNIZED or give up"
  assert ctrl.session_state != STATE_UNRECOGNIZED
  assert len(DriverProfileStore(base_dir=tmp_path).profiles) == 2, "no bad profile created"
  assert ctrl.active_profile_id is None

  # Retries are spaced ~RETRY_INTERVAL_S apart and the camera is released between them
  gaps = [b - a for a, b in zip(face.call_times, face.call_times[1:], strict=False)]
  assert gaps and all(g >= RETRY_INTERVAL_S - 1e-6 for g in gaps), gaps
  assert 12.0 <= RETRY_INTERVAL_S <= 15.0
  assert face.calls <= (200 - 11) / RETRY_INTERVAL_S + 2
  camera_on = [e for e in ev if e[2]]
  assert len(camera_on) <= face.calls
  assert sum(1 for e in ev if not e[2]) > 0.8 * len(ev), "camera mostly released between checks"

  # > 90 s into the drive, still moving: mask/glasses removed -> identify, apply, lock
  face.reading = _desc("B")
  applied_at = None
  for t in np.arange(201.0, 230.0, 1.0):
    r = ctrl.step(now=float(t), params=params, onroad=True, v_ego=14.0, face_detected=True, capture_fn=face, can_frames=PRESENT)
    if r.event == "profile_applied":
      applied_at = float(t)
      break
  assert applied_at is not None and applied_at > 100.0
  assert ctrl.session_state == STATE_IDENTIFIED
  assert ctrl.active_profile_id == "driver_2"
  assert params.get("EVFollowDistanceCity") == 6
  assert params.get("EVQuietChimesLevel") == 3
  assert not ctrl.needs_camera

  # Locked for the rest of the drive: no further camera checks
  calls_after = face.calls
  _run(ctrl, params, face, applied_at + 1.0, applied_at + 120.0, dt=1.0, v_ego=16.0)
  assert face.calls == calls_after
  assert ctrl.session_state == STATE_IDENTIFIED


def test_obscured_face_none_past_initial_window_defers_and_retries(tmp_path: Path):
  _seed_two_drivers(tmp_path)
  ctrl = DriverProfileController(store=DriverProfileStore(base_dir=tmp_path))
  params = FakeParams({"EVFollowDistanceCity": 4})
  face = Face(None)  # face temporarily obscured

  ev = _run(ctrl, params, face, 10.0, 110.0, dt=1.0, v_ego=0.0)  # startup session window is 90 s
  assert any(e[1] == "identify_deferred_retry" for e in ev)
  assert ctrl.session_state == STATE_IDENTIFYING
  assert ctrl.retry_backoff and not ctrl.needs_camera

  face.calls = 0
  _run(ctrl, params, face, 111.0, 200.0, dt=1.0, v_ego=0.0)
  assert face.calls <= ((200 - 111) / RETRY_INTERVAL_S + 2) * 4  # None keeps a short ~2.5 s attempt window open
  assert ctrl.session_state == STATE_IDENTIFYING

  face.reading = _desc("A")
  got = None
  for t in np.arange(201.0, 220.0, 1.0):
    r = ctrl.step(now=float(t), params=params, onroad=True, v_ego=0.0, face_detected=True, capture_fn=face, can_frames=PRESENT)
    if r.event == "profile_applied":
      got = r
      break
  assert got is not None and got.active_profile_id == "driver_1"


def test_retry_respects_cpu_headroom(tmp_path: Path):
  _seed_two_drivers(tmp_path)
  load = {"v": 0.2}
  gate = CpuHeadroomGate(load_reader=lambda: load["v"], max_load_per_cpu=0.7)
  ctrl = DriverProfileController(store=DriverProfileStore(base_dir=tmp_path), headroom_gate=gate)
  params = FakeParams({"EVFollowDistanceCity": 4})
  face = Face(_reading("A", sunglasses=True, mask=True))

  ctrl.step(now=10.0, params=params, onroad=True, v_ego=0.0, face_detected=True, capture_fn=face, can_frames=PRESENT)
  assert ctrl.retry_backoff
  face.calls = 0

  # CPU busy: due retries must not open the camera or capture
  load["v"] = 3.0
  _run(ctrl, params, face, 11.0, 60.0, dt=1.0, v_ego=10.0)
  assert face.calls == 0
  assert not ctrl.needs_camera

  # Load settles: gentle retry resumes
  load["v"] = 0.2
  face.reading = _desc("A")
  got = None
  for t in np.arange(61.0, 64.0, 1.0):
    r = ctrl.step(now=float(t), params=params, onroad=True, v_ego=10.0, face_detected=True, capture_fn=face, can_frames=PRESENT)
    if r.event == "profile_applied":
      got = r
      break
  assert got is not None and got.active_profile_id == "driver_1"
  assert face.calls == 1


def test_backoff_resets_on_seat_exit_and_offroad(tmp_path: Path):
  _seed_two_drivers(tmp_path)
  for leave in ("seat", "offroad"):
    ctrl = DriverProfileController(store=DriverProfileStore(base_dir=tmp_path))
    params = FakeParams({"EVFollowDistanceCity": 4})
    face = Face(_reading("A", sunglasses=True, mask=True))
    ctrl.step(now=10.0, params=params, onroad=True, v_ego=0.0, face_detected=True, capture_fn=face, can_frames=PRESENT)
    assert ctrl.retry_backoff
    if leave == "seat":
      ctrl.step(now=12.0, params=params, onroad=True, v_ego=0.0, face_detected=False, capture_fn=face, can_frames=EMPTY)
      r = ctrl.step(now=16.5, params=params, onroad=True, v_ego=0.0, face_detected=False, capture_fn=face, can_frames=EMPTY)
    else:
      r = ctrl.step(now=12.0, params=params, onroad=False, v_ego=0.0, face_detected=False, capture_fn=face, can_frames=PRESENT)
    assert r.event == "session_reset"
    assert ctrl.session_state == STATE_EMPTY
    assert not ctrl.retry_backoff and not ctrl.needs_camera

    # Next driver sits down with a clear face -> normal one-shot identify
    face.reading = _desc("B")
    r = ctrl.step(now=30.0, params=params, onroad=True, v_ego=0.0, face_detected=True, capture_fn=face, can_frames=PRESENT)
    assert r.event == "profile_applied" and r.active_profile_id == "driver_2"


def test_setting_change_during_backoff_does_not_create_profile_from_covered_face(tmp_path: Path):
  _seed_two_drivers(tmp_path)
  store = DriverProfileStore(base_dir=tmp_path)
  ctrl = DriverProfileController(store=store)
  params = FakeParams({"EVFollowDistanceCity": 4})
  face = Face(_reading("B", sunglasses=True, mask=True))
  ctrl.step(now=10.0, params=params, onroad=True, v_ego=0.0, face_detected=True, capture_fn=face, can_frames=PRESENT)
  assert ctrl.retry_backoff
  params.put("EVFollowDistanceCity", 5)
  _run(ctrl, params, face, 11.0, 20.0, dt=1.0, v_ego=0.0)
  assert len(store.profiles) == 2
  assert ctrl.session_state == STATE_IDENTIFYING
  assert store.profiles["driver_1"].settings["EVFollowDistanceCity"] == 2
  assert store.profiles["driver_2"].settings["EVFollowDistanceCity"] == 6
