"""Automatic zero-setup driver profile recognition for Endless Voyage (EV).

Uses cabin camera central-face features (eyes, nose, mouth) with hat and
sunglasses resilience, triggered once per seat session via GTW_driverPresent
(or ignition/onroad fallback on non-Pre-AP vehicles).
"""
from openpilot.selfdrive.ev.driver_profiles.controller import DriverProfileController
from openpilot.selfdrive.ev.driver_profiles.face_features import (
  FaceDescriptor,
  compare_descriptors,
  crop_central_face,
  extract_descriptor,
)
from openpilot.selfdrive.ev.driver_profiles.params_allowlist import (
  TRACKED_PROFILE_PARAMS,
  apply_tracked_settings,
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

__all__ = [
  "DriverPresenceTracker",
  "DriverProfileController",
  "DriverProfileStore",
  "FaceDescriptor",
  "GTW_DRIVER_IS_LEAVING_MASK",
  "GTW_DRIVER_PRESENT_MASK",
  "GTW_STATUS_ADDR",
  "TRACKED_PROFILE_PARAMS",
  "apply_tracked_settings",
  "compare_descriptors",
  "crop_central_face",
  "decode_gtw_status",
  "extract_descriptor",
  "is_allowed_param",
  "snapshot_tracked_settings",
]
