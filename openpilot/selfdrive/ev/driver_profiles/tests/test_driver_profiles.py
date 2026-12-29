"""Comprehensive unit tests for Auto Driver-Profile Recognition (selfdrive/ev/driver_profiles)."""
from __future__ import annotations

import os
import stat
import time
from pathlib import Path
from typing import Any

import cv2
import numpy as np
import pytest

from openpilot.selfdrive.ev.driver_profiles.controller import (
  STATE_EMPTY,
  STATE_IDENTIFIED,
  STATE_UNRECOGNIZED,
  DriverProfileController,
)
from openpilot.selfdrive.ev.driver_profiles.face_features import (
  FaceDescriptor,
  adaptive_band_weights,
  compare_descriptors,
  crop_central_face,
  extract_descriptor,
  extract_y_plane_from_nv12,
  face_bbox_from_driver_state,
)
from openpilot.selfdrive.ev.driver_profiles.params_allowlist import (
  apply_tracked_settings,
  filter_allowed_settings,
  is_allowed_param,
  snapshot_tracked_settings,
)
from openpilot.selfdrive.ev.driver_profiles.presence import (
  GTW_DRIVER_IS_LEAVING_MASK,
  GTW_DRIVER_PRESENT_MASK,
  GTW_STATUS_ADDR,
  DriverPresenceTracker,
  decode_gtw_status,
)
from openpilot.selfdrive.ev.driver_profiles.store import DriverProfileStore
from openpilot.selfdrive.nap_dash.driver_profiles_api import (
  DriverProfilesError,
  handle_driver_profiles,
  read_driver_profiles,
)


class FakeParams:
  """In-memory openpilot Params double supporting bool/int/float/string keys."""

  def __init__(self, initial: dict[str, Any] | None = None) -> None:
    self.data: dict[str, Any] = dict(initial or {})
    self.writes: list[tuple[str, Any]] = []

  def get(self, key: str) -> Any:
    return self.data.get(key)

  def get_bool(self, key: str) -> bool:
    v = self.data.get(key)
    if isinstance(v, bool):
      return v
    if isinstance(v, (int, float)):
      return bool(v)
    return str(v or "").strip().lower() in ("1", "true", "yes", "on")

  def put(self, key: str, value: Any) -> None:
    self.data[key] = value
    self.writes.append((key, value))

  def put_bool(self, key: str, value: bool) -> None:
    self.data[key] = bool(value)
    self.writes.append((key, bool(value)))


def _render_synthetic_face(
  person: str = "A",
  hat: bool = False,
  sunglasses: bool = False,
  lighting: str = "day",
  shift_xy: tuple[int, int] = (0, 0),
) -> tuple[np.ndarray, tuple[int, int, int, int]]:
  """Render a deterministic grayscale cabin frame (480x360) with a synthetic face.

  Person A vs Person B have distinct eye spacing/shape, brow ridge, nose width/length,
  philtrum, mouth shape, and facial structure so descriptors meaningfully test
  identity separation, hat invariance, day/night lighting, and sunglasses occlusion.
  """
  h, w = 360, 480
  bg = 135 if lighting == "day" else 55
  img = np.full((h, w), bg, dtype=np.uint8)

  # Subtle background texture
  yy, xx = np.mgrid[0:h, 0:w]
  img = np.clip(img.astype(np.int32) + ((xx // 16 + yy // 16) % 2) * 8, 0, 255).astype(np.uint8)

  dx, dy = shift_xy
  x0, y0, x1, y1 = 140 + dx, 60 + dy, 340 + dx, 300 + dy
  cx = (x0 + x1) // 2
  cy = (y0 + y1) // 2

  skin = 185 if lighting == "day" else 110
  dark = 35 if lighting == "day" else 18
  mid = 120 if lighting == "day" else 68

  if person == "A":
    # Oval face, narrow nose bridge, wide smile, high arched brows
    cv2.ellipse(img, (cx, cy), (76, 102), 0, 0, 360, skin, -1)
    # Brows
    cv2.ellipse(img, (cx - 28, cy - 30), (18, 5), -8, 180, 360, dark, 4)
    cv2.ellipse(img, (cx + 28, cy - 30), (18, 5), 8, 180, 360, dark, 4)
    # Eyes
    cv2.ellipse(img, (cx - 28, cy - 16), (13, 7), 0, 0, 360, 235 if lighting == "day" else 155, -1)
    cv2.ellipse(img, (cx + 28, cy - 16), (13, 7), 0, 0, 360, 235 if lighting == "day" else 155, -1)
    cv2.circle(img, (cx - 28, cy - 16), 5, dark, -1)
    cv2.circle(img, (cx + 28, cy - 16), 5, dark, -1)
    # Narrow nose + small nostrils
    cv2.line(img, (cx, cy - 12), (cx, cy + 20), mid, 3)
    cv2.ellipse(img, (cx, cy + 22), (11, 6), 0, 0, 180, dark, 2)
    cv2.circle(img, (cx - 6, cy + 21), 2, dark, -1)
    cv2.circle(img, (cx + 6, cy + 21), 2, dark, -1)
    # Wide smiling mouth + cheek dimples
    cv2.ellipse(img, (cx, cy + 48), (30, 10), 0, 10, 170, dark, 4)
    cv2.line(img, (cx - 28, cy + 48), (cx + 28, cy + 48), mid, 2)
    cv2.circle(img, (cx - 38, cy + 44), 3, mid, -1)
    cv2.circle(img, (cx + 38, cy + 44), 3, mid, -1)
  else:
    # Wider square jaw, close-set thick straight brows, broad nose, small straight mouth + goatee/mustache
    cv2.rectangle(img, (cx - 72, cy - 92), (cx + 72, cy + 92), skin, -1)
    # Thick straight brows
    cv2.line(img, (cx - 42, cy - 26), (cx - 8, cy - 26), dark, 6)
    cv2.line(img, (cx + 8, cy - 26), (cx + 42, cy - 26), dark, 6)
    # Close-set eyes
    cv2.ellipse(img, (cx - 20, cy - 12), (10, 6), 0, 0, 360, 220 if lighting == "day" else 145, -1)
    cv2.ellipse(img, (cx + 20, cy - 12), (10, 6), 0, 0, 360, 220 if lighting == "day" else 145, -1)
    cv2.circle(img, (cx - 20, cy - 12), 4, dark, -1)
    cv2.circle(img, (cx + 20, cy - 12), 4, dark, -1)
    # Broad nose + prominent nostrils
    cv2.rectangle(img, (cx - 10, cy - 10), (cx + 10, cy + 26), mid, -1)
    cv2.ellipse(img, (cx, cy + 27), (22, 9), 0, 0, 360, mid, -1)
    cv2.circle(img, (cx - 11, cy + 29), 4, dark, -1)
    cv2.circle(img, (cx + 11, cy + 29), 4, dark, -1)
    # Prominent mustache + short flat mouth + vertical chin cleft
    cv2.rectangle(img, (cx - 26, cy + 39), (cx + 26, cy + 45), dark, -1)
    cv2.line(img, (cx - 18, cy + 54), (cx + 18, cy + 54), dark, 5)
    cv2.line(img, (cx, cy + 60), (cx, cy + 76), dark, 3)

  if hat:
    # Draw a dark baseball cap / beanie covering the top 20% of the face box + hair sides
    cv2.rectangle(img, (x0 - 20, y0 - 20), (x1 + 20, y0 + int(0.20 * (y1 - y0))), 15, -1)
    cv2.rectangle(img, (x0 - 20, y0), (x0 + int(0.10 * (x1 - x0)), y1), 20, -1)
    cv2.rectangle(img, (x1 - int(0.10 * (x1 - x0)), y0), (x1 + 20, y1), 20, -1)

  if sunglasses:
    # Dark aviator sunglasses covering the eye band
    cv2.rectangle(img, (cx - 56, cy - 32), (cx - 4, cy + 2), 12, -1)
    cv2.rectangle(img, (cx + 4, cy - 32), (cx + 56, cy + 2), 12, -1)
    cv2.line(img, (cx - 6, cy - 18), (cx + 6, cy - 18), 12, 4)

  if lighting == "night":
    # Add mild IR sensor noise & lower contrast
    img = cv2.GaussianBlur(img, (3, 3), 0.6)

  return img, (x0, y0, x1, y1)


# ---------------------------------------------------------------------------
# 1. Central-face cropping, hat invariance, sunglasses weighting, separation
# ---------------------------------------------------------------------------

def test_hat_invariance_central_face_crop():
  img_bare, bbox = _render_synthetic_face("A", hat=False)
  img_hat, _ = _render_synthetic_face("A", hat=True)

  c_bare = crop_central_face(img_bare, bbox)
  c_hat = crop_central_face(img_hat, bbox)
  assert c_bare is not None and c_hat is not None
  # Because top 22% and side 12% are trimmed, the hat does not enter the central crop
  assert float(np.mean(np.abs(c_bare.astype(np.float32) - c_hat.astype(np.float32)))) < 1.0

  d_bare = extract_descriptor(img_bare, bbox, now=1.0)
  d_hat = extract_descriptor(img_hat, bbox, now=2.0)
  assert d_bare is not None and d_hat is not None
  assert compare_descriptors(d_bare, d_hat) > 0.98


def test_day_vs_night_illumination_invariance():
  img_day, bbox = _render_synthetic_face("A", lighting="day")
  img_night, _ = _render_synthetic_face("A", lighting="night")
  d_day = extract_descriptor(img_day, bbox, now=1.0)
  d_night = extract_descriptor(img_night, bbox, now=2.0)
  assert d_day is not None and d_night is not None
  assert compare_descriptors(d_day, d_night) > 0.80


def test_sunglasses_occlusion_weighting_and_matching():
  img_a_clear, bbox = _render_synthetic_face("A", sunglasses=False)
  img_a_sg, _ = _render_synthetic_face("A", sunglasses=True)
  img_b_sg, _ = _render_synthetic_face("B", sunglasses=True)

  d_a_clear = extract_descriptor(img_a_clear, bbox, sunglasses_prob=0.02, now=1.0)
  # Test BOTH model sunglasses_prob AND pure dark-band image heuristic (sunglasses_prob=0.0)
  d_a_sg_model = extract_descriptor(img_a_sg, bbox, sunglasses_prob=0.92, now=2.0)
  d_a_sg_heur = extract_descriptor(img_a_sg, bbox, sunglasses_prob=0.0, now=3.0)
  d_b_sg = extract_descriptor(img_b_sg, bbox, sunglasses_prob=0.92, now=4.0)

  assert d_a_clear is not None and d_a_sg_model is not None and d_a_sg_heur is not None and d_b_sg is not None
  assert d_a_clear.eye_occlusion < 0.25
  assert d_a_sg_model.eye_occlusion >= 0.90
  assert d_a_sg_heur.eye_occlusion >= 0.50

  # Verify adaptive weights shift heavily onto nose/mouth when sunglasses are present
  w_u_clear, w_l_clear = adaptive_band_weights(d_a_clear.eye_occlusion)
  w_u_sg, w_l_sg = adaptive_band_weights(d_a_sg_model.eye_occlusion)
  assert w_u_clear > 0.40 and w_l_clear > 0.50
  assert w_u_sg < 0.12 and w_l_sg > 0.88

  # Same person with sunglasses still matches via nose/mouth!
  sim_same_sg = compare_descriptors(d_a_clear, d_a_sg_model)
  sim_same_heur = compare_descriptors(d_a_clear, d_a_sg_heur)
  sim_diff_sg = compare_descriptors(d_a_clear, d_b_sg)
  assert sim_same_sg > 0.80, f"expected same-person sunglasses match, got {sim_same_sg}"
  assert sim_same_heur > 0.78, f"expected heuristic sunglasses match, got {sim_same_heur}"
  assert sim_same_sg - sim_diff_sg > 0.25, f"expected clear separation: same={sim_same_sg}, diff={sim_diff_sg}"


def test_multi_driver_separation_and_rolling_exemplars(tmp_path: Path):
  img_a, bbox = _render_synthetic_face("A")
  img_a_shift, bbox_shift = _render_synthetic_face("A", shift_xy=(3, -2))
  img_b, _ = _render_synthetic_face("B")

  d_a = extract_descriptor(img_a, bbox, now=1.0)
  d_a2 = extract_descriptor(img_a_shift, bbox_shift, now=2.0)
  d_b = extract_descriptor(img_b, bbox, now=3.0)
  assert d_a is not None and d_a2 is not None and d_b is not None

  assert compare_descriptors(d_a, d_a2) > 0.85
  assert compare_descriptors(d_a, d_b) < 0.60

  store = DriverProfileStore(base_dir=tmp_path, max_exemplars=4)
  p1 = store.create_profile(d_a, {"EVFollowDistanceCity": 3}, now=1.0)
  # Add 6 exemplars including occluded ones -> cap stays at 4 and keeps occluded diversity
  img_a_sg, _ = _render_synthetic_face("A", sunglasses=True)
  d_a_sg = extract_descriptor(img_a_sg, bbox, sunglasses_prob=0.9, now=4.0)
  assert d_a_sg is not None
  p1.add_exemplar(d_a_sg, max_exemplars=4)
  for i in range(5):
    desc = extract_descriptor(img_a, bbox, now=10.0 + i)
    assert desc is not None
    p1.add_exemplar(desc, max_exemplars=4)
  assert len(p1.exemplars) == 4
  assert any(e.eye_occlusion >= 0.5 for e in p1.exemplars), "should retain sunglasses exemplar for diversity"

  matched, score, _ = store.match(d_a2)
  assert matched is not None and matched.id == p1.id and score > 0.85
  not_matched, score_b, _ = store.match(d_b)
  assert not_matched is None and score_b < store.match_threshold


def test_nv12_y_plane_and_driver_state_bbox():
  class FakeBuf:
    width = 1928
    height = 1208
    stride = 1984
    data = bytes([128] * (1208 * 1984 + 604 * 1984))

  y = extract_y_plane_from_nv12(FakeBuf())
  assert y is not None and y.shape == (1208, 1928)

  class FakeDriverData:
    faceProb = 0.95
    faceOrientation = [0.05, -0.04, 0.0]
    faceOrientationStd = [0.05, 0.06, 0.05]
    facePosition = [0.10, 0.15]

  bbox = face_bbox_from_driver_state(FakeDriverData(), 1928, 1208)
  assert bbox is not None
  x0, y0, x1, y1 = bbox
  assert 0 <= x0 < x1 <= 1928 and 0 <= y0 < y1 <= 1208

  # Turned-away face should be rejected
  FakeDriverData.faceOrientation = [0.0, 0.85, 0.0]
  assert face_bbox_from_driver_state(FakeDriverData(), 1928, 1208) is None


# ---------------------------------------------------------------------------
# 2. Safe param allowlist / denylist
# ---------------------------------------------------------------------------

def test_param_allowlist_and_denylist():
  assert is_allowed_param("EVFollowDistanceCity")
  assert is_allowed_param("EVFollowDistanceHwy")
  assert is_allowed_param("LongitudinalPersonality")
  assert is_allowed_param("EVCurveSpeedScale")
  assert is_allowed_param("EVNavTurnSlowEnabled")

  forbidden = [
    "NAPPedalCalibFactor",
    "NAPPedalEnabled",
    "NAPRadarDonorVin",
    "NAPRadarOffset",
    "NAPForcePreAP",
    "NAPiBoosterEnabled",
    "NAPBrakeFactor",
    "CarVin",
    "CarParams",
    "CarParamsPersistent",
    "CalibrationParams",
    "LiveTorqueParameters",
    "AccessToken",
    "DongleId",
    "EVTeslaNavEnabled",
    "EVDriverProfilesEnabled",
    "EVOnePedalLong",
    "GithubSshKeys",
    "CustomOAuthSecret",
  ]
  for key in forbidden:
    assert not is_allowed_param(key), f"{key} must NEVER be allowed in driver profiles"

  params = FakeParams({
    "EVFollowDistanceCity": 3,
    "EVQuietChimes": True,
    "NAPPedalCalibFactor": 1.05,
    "CarVin": "5YJSA1H10EFP00001",
    "AccessToken": "super-secret-token",
    "EVTeslaNavEnabled": True,
  })
  snap = snapshot_tracked_settings(params)
  assert snap == {"EVFollowDistanceCity": 3, "EVQuietChimes": True}

  # Attempting to apply forbidden keys must silently ignore them
  applied = apply_tracked_settings(params, {
    "EVFollowDistanceCity": 5,
    "NAPPedalCalibFactor": 9.99,
    "CarVin": "HACKED",
    "AccessToken": "stolen",
  })
  assert applied == ["EVFollowDistanceCity"]
  assert params.get("EVFollowDistanceCity") == 5
  assert params.get("NAPPedalCalibFactor") == 1.05
  assert params.get("CarVin") == "5YJSA1H10EFP00001"
  assert params.get("AccessToken") == "super-secret-token"
  assert filter_allowed_settings({"CarVin": "X", "EVFollowDistanceHwy": "6"}) == {"EVFollowDistanceHwy": 6}


# ---------------------------------------------------------------------------
# 3. GTW_driverPresent CAN decoding & non-Pre-AP fallback
# ---------------------------------------------------------------------------

def test_gtw_driver_present_and_debounce():
  assert decode_gtw_status(bytes([0x00, 0, 0, 0, 0, 0, 0, 0])) == (False, False)
  assert decode_gtw_status(bytes([GTW_DRIVER_PRESENT_MASK, 0, 0, 0, 0, 0, 0, 0])) == (True, False)
  assert decode_gtw_status(bytes([GTW_DRIVER_IS_LEAVING_MASK, 0, 0, 0, 0, 0, 0, 0])) == (False, True)
  assert decode_gtw_status(bytes([GTW_DRIVER_PRESENT_MASK | GTW_DRIVER_IS_LEAVING_MASK])) == (True, True)

  tracker = DriverPresenceTracker(leave_debounce_s=4.0)
  # Rising edge: driver sits down
  tracker.update_can_frame(GTW_STATUS_ADDR, bytes([GTW_DRIVER_PRESENT_MASK]), now=10.0)
  ev = tracker.step(now=10.0, onroad=True, v_ego=0.0, face_detected=True)
  assert ev.seated and ev.seat_entered and not ev.seat_left and ev.source == "gtw"

  # Brief 2s flicker False -> True must NOT reset session
  tracker.update_can_frame(GTW_STATUS_ADDR, bytes([0x00]), now=12.0)
  ev = tracker.step(now=12.0, onroad=True, v_ego=0.0, face_detected=True)
  assert ev.seated and not ev.seat_left
  ev = tracker.step(now=14.0, onroad=True, v_ego=0.0, face_detected=True)
  assert ev.seated and not ev.seat_left
  tracker.update_can_frame(GTW_STATUS_ADDR, bytes([GTW_DRIVER_PRESENT_MASK]), now=14.5)
  ev = tracker.step(now=14.5, onroad=True, v_ego=0.0, face_detected=True)
  assert ev.seated and not ev.seat_entered and not ev.seat_left

  # Sustained False >= 4.0s -> seat_left resets session
  tracker.update_can_frame(GTW_STATUS_ADDR, bytes([0x00]), now=20.0)
  assert not tracker.step(now=20.0, onroad=True, v_ego=0.0, face_detected=False).seat_left
  assert not tracker.step(now=23.9, onroad=True, v_ego=0.0, face_detected=False).seat_left
  ev_leave = tracker.step(now=24.1, onroad=True, v_ego=0.0, face_detected=False)
  assert not ev_leave.seated and ev_leave.seat_left


def test_non_preap_fallback_presence():
  tracker = DriverPresenceTracker(fallback_delay_s=1.5)
  # No GTW_status frames arrive -> waits fallback_delay_s, then triggers once parked + face
  ev0 = tracker.step(now=1.0, onroad=True, v_ego=0.0, face_detected=True)
  assert not ev0.seated and not ev0.seat_entered
  ev1 = tracker.step(now=2.6, onroad=True, v_ego=0.0, face_detected=True)
  assert ev1.seated and ev1.seat_entered and ev1.source == "fallback"
  # Going offroad resets session
  ev2 = tracker.step(now=10.0, onroad=False, v_ego=0.0, face_detected=False)
  assert not ev2.seated and ev2.seat_left


# ---------------------------------------------------------------------------
# 4. Full session state machine (t1924u + t1925u)
# ---------------------------------------------------------------------------

def test_full_driver_session_lifecycle_t1924u_and_t1925u(tmp_path: Path):
  img_a, bbox = _render_synthetic_face("A")
  img_b, _ = _render_synthetic_face("B")
  desc_a = extract_descriptor(img_a, bbox, now=1.0)
  desc_b = extract_descriptor(img_b, bbox, now=2.0)
  assert desc_a is not None and desc_b is not None

  store = DriverProfileStore(base_dir=tmp_path)
  ctrl = DriverProfileController(store=store, presence=DriverPresenceTracker(leave_debounce_s=4.0))
  params = FakeParams({
    "EVFollowDistanceCity": 4,
    "EVFollowDistanceHwy": 4,
    "EVQuietChimesLevel": 1,
    "EVCurveSpeedScale": 1.12,
  })

  capture_calls = 0
  current_desc: FaceDescriptor | None = desc_a

  def capture_fn(_now: float) -> FaceDescriptor | None:
    nonlocal capture_calls
    capture_calls += 1
    return current_desc

  gtw_present = [(GTW_STATUS_ADDR, bytes([GTW_DRIVER_PRESENT_MASK]))]
  gtw_empty = [(GTW_STATUS_ADDR, bytes([0x00]))]

  # 1. Person A sits down -> no profiles exist -> Driver 1 auto-created with baseline settings
  res = ctrl.step(now=10.0, params=params, onroad=True, v_ego=0.0, face_detected=True, capture_fn=capture_fn, can_frames=gtw_present)
  assert res.event == "baseline_created"
  assert res.session_state == STATE_IDENTIFIED
  assert res.active_profile_id == "driver_1"
  assert len(store.profiles) == 1
  assert store.profiles["driver_1"].settings["EVFollowDistanceCity"] == 4
  assert capture_calls == 1

  # 2. Person A drives away (v_ego = 18 m/s) -> ZERO camera re-checks in motion!
  #    Mid-drive stalk bump changes EVFollowDistanceCity 4 -> 2 -> saved directly to Driver 1!
  params.put("EVFollowDistanceCity", 2)
  res = ctrl.step(now=20.0, params=params, onroad=True, v_ego=18.0, face_detected=True, capture_fn=capture_fn, can_frames=gtw_present)
  assert res.event == "profile_updated_in_motion"
  assert capture_calls == 1, "must NEVER re-run camera/face recognition once identified or in motion"
  assert store.profiles["driver_1"].settings["EVFollowDistanceCity"] == 2

  # More driving ticks -> still zero camera calls
  for t in (21.0, 22.0, 25.0):
    ctrl.step(now=t, params=params, onroad=True, v_ego=22.0, face_detected=True, capture_fn=capture_fn, can_frames=gtw_present)
  assert capture_calls == 1

  # 3. Person A leaves the seat -> after 4s debounce, session resets
  ctrl.step(now=30.0, params=params, onroad=True, v_ego=0.0, face_detected=False, capture_fn=capture_fn, can_frames=gtw_empty)
  res = ctrl.step(now=34.5, params=params, onroad=True, v_ego=0.0, face_detected=False, capture_fn=capture_fn, can_frames=gtw_empty)
  assert res.event == "session_reset"
  assert res.session_state == STATE_EMPTY
  assert res.active_profile_id is None

  # 4. Unrecognized guest (Person B) sits down, drives, changes NO settings -> NO junk profile created!
  current_desc = desc_b
  res = ctrl.step(now=40.0, params=params, onroad=True, v_ego=0.0, face_detected=True, capture_fn=capture_fn, can_frames=gtw_present)
  assert res.event == "unrecognized_held"
  assert res.session_state == STATE_UNRECOGNIZED
  assert len(store.profiles) == 1, "unrecognized guest must NOT create a profile before changing settings"
  assert capture_calls == 2
  # Guest drives -> zero extra camera calls
  ctrl.step(now=45.0, params=params, onroad=True, v_ego=15.0, face_detected=True, capture_fn=capture_fn, can_frames=gtw_present)
  assert capture_calls == 2
  # Guest leaves -> still only Driver 1
  ctrl.step(now=50.0, params=params, onroad=True, v_ego=0.0, face_detected=False, capture_fn=capture_fn, can_frames=gtw_empty)
  res = ctrl.step(now=54.5, params=params, onroad=True, v_ego=0.0, face_detected=False, capture_fn=capture_fn, can_frames=gtw_empty)
  assert res.event == "session_reset"
  assert len(store.profiles) == 1

  # 5. Person B sits down again -> held as UNRECOGNIZED -> Person B changes settings -> Driver 2 auto-created!
  #    Driver 1's settings (EVFollowDistanceCity=2) MUST stay completely untouched!
  res = ctrl.step(now=60.0, params=params, onroad=True, v_ego=0.0, face_detected=True, capture_fn=capture_fn, can_frames=gtw_present)
  assert res.event == "unrecognized_held"
  assert capture_calls == 3

  params.put("EVFollowDistanceCity", 6)
  params.put("EVQuietChimesLevel", 3)
  res = ctrl.step(now=62.0, params=params, onroad=True, v_ego=0.0, face_detected=True, capture_fn=capture_fn, can_frames=gtw_present)
  assert res.event == "new_profile_created"
  assert res.active_profile_id == "driver_2"
  assert res.session_state == STATE_IDENTIFIED
  assert len(store.profiles) == 2
  assert store.profiles["driver_1"].settings["EVFollowDistanceCity"] == 2, "Driver 1 must stay untouched"
  assert store.profiles["driver_1"].settings["EVQuietChimesLevel"] == 1
  assert store.profiles["driver_2"].settings["EVFollowDistanceCity"] == 6
  assert store.profiles["driver_2"].settings["EVQuietChimesLevel"] == 3

  # 6. Person B leaves -> Person A sits back down -> Driver 1 automatically restored!
  ctrl.step(now=70.0, params=params, onroad=True, v_ego=0.0, face_detected=False, capture_fn=capture_fn, can_frames=gtw_empty)
  ctrl.step(now=74.5, params=params, onroad=True, v_ego=0.0, face_detected=False, capture_fn=capture_fn, can_frames=gtw_empty)

  current_desc = desc_a
  writes_before = len(params.writes)
  res = ctrl.step(now=80.0, params=params, onroad=True, v_ego=0.0, face_detected=True, capture_fn=capture_fn, can_frames=gtw_present)
  assert res.event == "profile_applied"
  assert res.active_profile_id == "driver_1"
  assert set(res.applied_keys) == {"EVFollowDistanceCity", "EVQuietChimesLevel"}
  assert params.get("EVFollowDistanceCity") == 2
  assert params.get("EVQuietChimesLevel") == 1
  assert len(params.writes) == writes_before + 2

  # Anti-feedback-loop guard: immediately stepping after apply does NOT re-trigger learning
  res_next = ctrl.step(now=80.5, params=params, onroad=True, v_ego=0.0, face_detected=True, capture_fn=capture_fn, can_frames=gtw_present)
  assert res_next.event == "idle"
  res_after = ctrl.step(now=84.0, params=params, onroad=True, v_ego=0.0, face_detected=True, capture_fn=capture_fn, can_frames=gtw_present)
  assert res_after.event == "idle"


# ---------------------------------------------------------------------------
# 5. Atomic 0600 persistence & optional nap_dash API
# ---------------------------------------------------------------------------

def test_atomic_0600_persistence_and_nap_dash_api(tmp_path: Path):
  img_a, bbox = _render_synthetic_face("A")
  d_a = extract_descriptor(img_a, bbox, now=1.0)
  assert d_a is not None

  store = DriverProfileStore(base_dir=tmp_path)
  p1 = store.create_profile(d_a, {"EVFollowDistanceCity": 3}, now=100.0)
  assert store.file_path.exists()

  file_mode = stat.S_IMODE(os.stat(store.file_path).st_mode)
  dir_mode = stat.S_IMODE(os.stat(tmp_path).st_mode)
  assert file_mode == 0o600, f"expected 0600 file permissions, got {oct(file_mode)}"
  assert dir_mode == 0o700, f"expected 0700 dir permissions, got {oct(dir_mode)}"

  # Reload from disk (simulating fork switch / reboot)
  store2 = DriverProfileStore(base_dir=tmp_path)
  assert p1.id in store2.profiles
  assert store2.profiles[p1.id].settings == {"EVFollowDistanceCity": 3}

  # Optional nap_dash API: read, rename, delete, reset
  params = FakeParams({"EVDriverProfilesEnabled": True})
  snap = read_driver_profiles(params=params, base_dir=tmp_path)
  assert snap["enabled"] is True
  assert len(snap["profiles"]) == 1
  assert "exemplars" not in snap["profiles"][0], "raw feature vectors must not leak in public summary"

  renamed = handle_driver_profiles({"action": "rename", "id": p1.id, "name": "Justin"}, params=params, base_dir=tmp_path)
  assert renamed["profiles"][0]["name"] == "Justin"

  with pytest.raises(DriverProfilesError):
    handle_driver_profiles({"action": "reset"}, params=params, base_dir=tmp_path)

  deleted = handle_driver_profiles({"action": "delete", "id": p1.id}, params=params, base_dir=tmp_path)
  assert deleted["profiles"] == []

  # Reset with confirm=True succeeds cleanly
  store3 = DriverProfileStore(base_dir=tmp_path)
  store3.create_profile(d_a, {"EVFollowDistanceCity": 5}, now=200.0)
  wiped = handle_driver_profiles({"action": "reset", "confirm": True}, params=params, base_dir=tmp_path)
  assert wiped["profiles"] == []


# ---------------------------------------------------------------------------
# 6. Lightweight ARM64-friendly performance sanity check
# ---------------------------------------------------------------------------

def test_descriptor_extraction_is_fast():
  img_a, bbox = _render_synthetic_face("A")
  t0 = time.perf_counter()
  for _ in range(10):
    desc = extract_descriptor(img_a, bbox, now=1.0)
    assert desc is not None
  elapsed_ms = (time.perf_counter() - t0) * 1000.0 / 10.0
  assert elapsed_ms < 50.0, f"expected lightweight extraction (<50ms), took {elapsed_ms:.1f}ms"
