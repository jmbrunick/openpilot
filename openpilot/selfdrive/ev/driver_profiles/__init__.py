"""Automatic zero-setup driver profile recognition for Endless Voyage (EV).

Uses cabin camera central-face features (eyes, nose, mouth) with hat and
sunglasses resilience, triggered once per seat session via GTW_driverPresent
(or ignition/onroad fallback on non-Pre-AP vehicles).
"""
# Keep package import lightweight: importing a submodule (e.g. release_visibility
# from Settings -> EV, or store from nap_dash) must not pull in the controller or
# face feature code. Public names are resolved lazily on first attribute access.
from importlib import import_module

_EXPORTS = {
  "DriverProfileController": "controller",
  "FaceDescriptor": "face_features",
  "compare_descriptors": "face_features",
  "crop_central_face": "face_features",
  "extract_descriptor": "face_features",
  "TRACKED_PROFILE_PARAMS": "params_allowlist",
  "apply_tracked_settings": "params_allowlist",
  "is_allowed_param": "params_allowlist",
  "snapshot_tracked_settings": "params_allowlist",
  "GTW_DRIVER_IS_LEAVING_MASK": "presence",
  "GTW_DRIVER_PRESENT_MASK": "presence",
  "GTW_STATUS_ADDR": "presence",
  "DriverPresenceTracker": "presence",
  "decode_gtw_status": "presence",
  "DriverProfileStore": "store",
}


def __getattr__(name: str):
  module = _EXPORTS.get(name)
  if module is None:
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")
  value = getattr(import_module(f"{__name__}.{module}"), name)
  globals()[name] = value
  return value


def __dir__():
  return sorted(set(globals()) | set(_EXPORTS))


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
