"""Observed-position projection and weighted-median clustering for learned stops/lights.

Every learned stop sign or traffic signal is placed at its OBSERVED position
projected from the car's GPS at each frame using forward distance and lateral
offset — never at the car's own position.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from openpilot.selfdrive.ev.map_bundle import local_xy

COMPASS_8 = ("N", "NE", "E", "SE", "S", "SW", "W", "NW")
MAX_CLUSTER_SPREAD_M = 10.0
SIGNAL_STOP_LINE_BACK_M = 12.0


def _m_per_deg(lat: float) -> tuple[float, float]:
  return 111320.0, 111320.0 * math.cos(math.radians(lat))


def project_observed_position(
  car_lat: float,
  car_lon: float,
  heading_deg: float,
  forward_m: float,
  lateral_m: float,
) -> tuple[float, float]:
  """Project an observed object (forward_m ahead, lateral_m right) to (lat, lon)."""
  my, mx = _m_per_deg(car_lat)
  r = math.radians(heading_deg)
  # forward unit vector = (cos r, sin r) in (north, east)
  # right unit vector   = (-sin r, cos r) in (north, east)
  dn = forward_m * math.cos(r) - lateral_m * math.sin(r)
  de = forward_m * math.sin(r) + lateral_m * math.cos(r)
  return car_lat + dn / my, car_lon + de / max(mx, 1e-6)


def derive_signal_stop_line(
  sig_lat: float,
  sig_lon: float,
  heading_deg: float,
  *,
  back_m: float = SIGNAL_STOP_LINE_BACK_M,
) -> tuple[float, float]:
  """Derive a traffic signal's stop line back_m meters before the signal along approach heading."""
  return project_observed_position(sig_lat, sig_lon, heading_deg, -abs(back_m), 0.0)


@dataclass(frozen=True)
class ProjectedObs:
  lat: float
  lon: float
  forward_m: float
  score: float
  color: str = ""
  thumb_path: str = ""

  @property
  def weight(self) -> float:
    # Closer and higher-confidence detections receive higher weight.
    return max(0.05, float(self.score)) / max(float(self.forward_m), 4.0)


def _weighted_median(values: list[tuple[float, float]]) -> float:
  ordered = sorted(values, key=lambda x: x[0])
  total_w = sum(w for _, w in ordered)
  half = total_w * 0.5
  acc = 0.0
  for val, w in ordered:
    acc += w
    if acc >= half:
      return val
  return ordered[-1][0]


def weighted_median_position(
  obs: list[ProjectedObs],
  *,
  min_consistent: int = 2,
  max_spread_m: float = MAX_CLUSTER_SPREAD_M,
) -> tuple[float, float, float, float, str] | None:
  """Return (lat, lon, max_spread_m, best_score, best_thumb) from consistent frames, else None."""
  if len(obs) < min_consistent:
    return None

  med_lat = _weighted_median([(o.lat, o.weight) for o in obs])
  med_lon = _weighted_median([(o.lon, o.weight) for o in obs])

  inliers: list[tuple[ProjectedObs, float]] = []
  for o in obs:
    f, r = local_xy(med_lat, med_lon, 0.0, o.lat, o.lon)
    d = math.hypot(f, r)
    if d <= max_spread_m:
      inliers.append((o, d))

  if len(inliers) < min_consistent:
    return None

  final_lat = _weighted_median([(o.lat, o.weight) for o, _ in inliers])
  final_lon = _weighted_median([(o.lon, o.weight) for o, _ in inliers])
  spread = max(math.hypot(*local_xy(final_lat, final_lon, 0.0, o.lat, o.lon)) for o, _ in inliers)
  best = max((o for o, _ in inliers), key=lambda o: (o.score, -o.forward_m))
  return final_lat, final_lon, spread, best.score, best.thumb_path


def compass_dir(heading_deg: float) -> str:
  idx = int(round((heading_deg % 360.0) / 45.0)) % 8
  return COMPASS_8[idx]
