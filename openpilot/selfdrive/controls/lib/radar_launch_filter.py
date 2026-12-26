"""Visibility-gated filter for unconfirmed radar-only stationary returns after brake release.

Prevents awkward 1-2 mph creep when launching from a stop after brake release if
radar flickers an unconfirmed stationary ground/sign/curb return while vision
sees an open lane (e.g., Dec 26, 2026 11:11:55-11:12:14 AM).

Safety guardrail:
- ONLY ignores an unconfirmed radar-only stationary return when camera
  visibility is reasonably clear (daylight exposure, non-saturated grey
  fraction, valid road model).
- In poor or unknown visibility (night, dark, fog, glare, obscured camera, or
  missing camera state), ALWAYS keeps trusting radar so the car never
  accelerates into something the camera could not see.
- If vision confirms a stopped vehicle near the radar return, ALWAYS keeps
  holding.
"""
from __future__ import annotations

import math

# Camera visibility thresholds (ox03c10 road cameras on comma 3X).
# Daylight: exposureValPercent ~0.01-0.30, integLines ~5-300, grey ~0.2-0.7.
# Dusk/night/dark: exposureValPercent >= 0.65, integLines >= 800.
MAX_CLEAR_EXPOSURE_PCT = 0.55
MAX_CLEAR_INTEG_LINES = 600
MIN_CLEAR_GREY_FRAC = 0.08
MAX_CLEAR_GREY_FRAC = 0.90

# Post-brake-release launch window.
LAUNCH_ARM_V_EGO_MPS = 1.0      # brake released at or below ~2.2 mph
LAUNCH_CLEAR_V_EGO_MPS = 3.5    # once rolling past ~7.8 mph, launch filter disarms
LAUNCH_WINDOW_MAX_S = 20.0      # safety timeout

# Unconfirmed radar-only stationary criteria.
STATIONARY_V_LEAD_MPS = 0.6     # |vLead| < 0.6 m/s (~1.3 mph)
STATIONARY_MAX_D_REL_M = 16.0   # close clutter range
VISION_CONFIRM_PROB = 0.25      # modelProb threshold for vision confirmation
VISION_MATCH_DIST_M = 4.0       # vision lead within 4 m of radar dRel confirms immediately
VISION_SUSTAIN_S = 0.60         # otherwise require sustained modelProb >= 0.25


def _single_cam_clear(cam) -> bool | None:
  """Evaluate one roadCameraState message. Returns None if unavailable."""
  if cam is None:
    return None
  try:
    exp = float(getattr(cam, "exposureValPercent", float("nan")))
  except Exception:
    exp = float("nan")
  if not math.isfinite(exp) or exp < 0.0:
    return None
  if exp > MAX_CLEAR_EXPOSURE_PCT:
    return False
  try:
    integ = int(getattr(cam, "integLines", 0) or 0)
  except Exception:
    integ = 0
  if integ > MAX_CLEAR_INTEG_LINES:
    return False
  try:
    grey = float(getattr(cam, "measuredGreyFraction", -1.0))
  except Exception:
    grey = -1.0
  if math.isfinite(grey) and grey > 0.0:
    if grey < MIN_CLEAR_GREY_FRAC or grey > MAX_CLEAR_GREY_FRAC:
      return False
  return True


def camera_visibility_clear(wide_cam=None, narrow_cam=None, *, model_valid: bool = True) -> bool:
  """True only when at least one live road camera proves clear visibility.

  Fail-safe: returns False when camera state is missing, dark, glare-saturated,
  or road model is invalid.
  """
  if not model_valid:
    return False
  results = []
  for cam in (wide_cam, narrow_cam):
    r = _single_cam_clear(cam)
    if r is not None:
      results.append(r)
  if not results:
    return False
  # Require all available road cameras to agree visibility is clear.
  return all(results)


def camera_visibility_from_sm(sm) -> bool:
  """Read road camera visibility from a SubMaster (fail-safe False if missing)."""
  try:
    model_valid = True
    if "modelV2" in sm.valid:
      model_valid = bool(sm.valid["modelV2"]) and bool(sm.seen.get("modelV2", True))
    wide_cam = None
    if sm.seen.get("wideRoadCameraState", False):
      wide_cam = sm["wideRoadCameraState"]
    narrow_cam = None
    if sm.seen.get("narrowRoadCameraState", False):
      narrow_cam = sm["narrowRoadCameraState"]
    return camera_visibility_clear(wide_cam, narrow_cam, model_valid=model_valid)
  except Exception:
    return False


def vision_lead_near_radar(sm_or_model, d_rel: float) -> bool:
  """True if modelV2.leadsV3[0] confirms a vehicle within VISION_MATCH_DIST_M of d_rel."""
  try:
    model = sm_or_model["modelV2"] if hasattr(sm_or_model, "__getitem__") else sm_or_model
    if model is None or not hasattr(model, "leadsV3") or len(model.leadsV3) == 0:
      return False
    lead0 = model.leadsV3[0]
    if float(lead0.prob) < VISION_CONFIRM_PROB:
      return False
    if len(lead0.x) == 0:
      return False
    return abs(float(lead0.x[0]) - float(d_rel)) <= VISION_MATCH_DIST_M
  except Exception:
    return False


class UnconfirmedRadarLaunchFilter:
  """Ignores unconfirmed radar-only stationary clutter after brake release in clear visibility."""

  def __init__(self) -> None:
    self.reset()

  def reset(self) -> None:
    self._prev_brake = False
    self._active = False
    self._elapsed_s = 0.0
    self._vision_confirm_s = 0.0

  @property
  def active(self) -> bool:
    return self._active

  def should_ignore(self, *, dt: float, brake_pressed: bool, v_ego: float,
                    lead_present: bool, radar: bool, v_lead: float, d_rel: float,
                    model_prob: float, visibility_clear: bool,
                    vision_matches_dist: bool = False) -> bool:
    """Update filter state and return True iff this radar-only stationary hit should be ignored."""
    step_dt = max(0.0, float(dt))
    brake = bool(brake_pressed)
    v_e = max(0.0, float(v_ego))

    if brake:
      self._active = False
      self._elapsed_s = 0.0
      self._vision_confirm_s = 0.0
      self._prev_brake = True
      return False

    # Arm on brake release from a stop.
    if self._prev_brake and not brake and v_e <= LAUNCH_ARM_V_EGO_MPS:
      self._active = True
      self._elapsed_s = 0.0
      self._vision_confirm_s = 0.0
    self._prev_brake = False

    if not self._active:
      return False

    self._elapsed_s += step_dt
    if v_e >= LAUNCH_CLEAR_V_EGO_MPS or self._elapsed_s > LAUNCH_WINDOW_MAX_S:
      self._active = False
      self._vision_confirm_s = 0.0
      return False

    if not lead_present:
      self._vision_confirm_s = max(0.0, self._vision_confirm_s - step_dt)
      return False

    # Track vision confirmation. A vision lead at the matching distance confirms immediately;
    # otherwise require sustained modelProb >= VISION_CONFIRM_PROB to reject 1-frame flickers.
    if vision_matches_dist and float(model_prob) >= VISION_CONFIRM_PROB:
      self._vision_confirm_s = VISION_SUSTAIN_S
    elif float(model_prob) >= VISION_CONFIRM_PROB:
      self._vision_confirm_s = min(VISION_SUSTAIN_S, self._vision_confirm_s + step_dt)
    else:
      self._vision_confirm_s = max(0.0, self._vision_confirm_s - 2.0 * step_dt)

    vision_confirmed = self._vision_confirm_s >= VISION_SUSTAIN_S - 1e-9
    is_radar_only_stationary = (
      bool(radar)
      and not vision_confirmed
      and abs(float(v_lead)) < STATIONARY_V_LEAD_MPS
      and 0.0 < float(d_rel) < STATIONARY_MAX_D_REL_M
    )
    if not is_radar_only_stationary:
      return False

    # Safety guardrail: only ignore when camera visibility is reasonably clear.
    return bool(visibility_clear)
