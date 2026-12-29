"""Estimate where a confirmed flashing red light is, ahead of the car."""

from __future__ import annotations

import math
import statistics
from types import SimpleNamespace

FALLBACK_M = 15.0  # typical distance to an overhead light when confirmed at low speed
MIN_M = 3.0
MAX_M = 160.0


def _valid(d) -> bool:
  return d is not None and math.isfinite(float(d)) and MIN_M <= float(d) <= MAX_M


def estimate_distance(params, det) -> tuple[float, str]:
  """(metres, source). Uses the calibrated camera when possible, then the lamp's apparent size."""
  try:
    from openpilot.selfdrive.nap_stopverify import pathregion as PR

    cam = PR.camera_for_width(int(round(float(det.frame_width))))
    if cam is None:
      return FALLBACK_M, "fallback"

    calib = None
    try:
      if params.get("CalibrationParams"):
        from openpilot.selfdrive.nap_stopverify.stopverifyd import calib_from_params

        calib = calib_from_params(params)
    except Exception:
      calib = None

    # Every head that confirms the same beacon; the median reduces noise from alternating heads.
    live = [tr for tr in det.tracks if tr.flashing_t == det.confirmed_t and tr.size > 0]
    lamps = [(tr.lit_x, tr.lit_y, tr.size) for tr in live]
    if not lamps and det.last_x >= 0:
      lamps = [(getattr(det, "lit_x", det.last_x), getattr(det, "lit_y", det.last_y), det.last_size)]

    heights, sizes = [], []
    for x, y, size in lamps:
      d_size = cam.focal * PR.LENS_M / float(size) if size and size > 0 else None
      if d_size is not None and _valid(d_size):
        sizes.append(float(d_size))
      if calib is not None:
        hit = PR.locate_lamp(SimpleNamespace(x=float(x), y=float(y), size=float(size)), PR.straight_path(calib[3]), cam, PR.view_from_calib(*calib[:3]))
        if hit is not None and _valid(hit.dist_m):
          # Reject a height estimate that is wildly inconsistent with the apparent size.
          if d_size is None or not _valid(d_size) or 0.25 <= hit.dist_m / d_size <= 4.0:
            heights.append(float(hit.dist_m))
    if heights:
      return float(statistics.median(heights)), "camera_height"
    if sizes:
      return float(statistics.median(sizes)), "camera_size"
  except Exception:
    pass
  return FALLBACK_M, "fallback"


def place_light(lat: float, lon: float, heading: float, distance_m: float) -> tuple[float, float]:
  from openpilot.selfdrive.ev.learn_stops.geometry import project_observed_position

  d = float(distance_m)
  if not _valid(d):
    d = FALLBACK_M
  return project_observed_position(float(lat), float(lon), float(heading), d, 0.0)
