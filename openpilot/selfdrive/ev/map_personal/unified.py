"""UnifiedMapReader: reads the schema v6 OSM bundle plus map_user.sqlite as one map.

Preserves the exact existing priority order:
  Speed limit: personal speed_overrides -> personal tesla_learned -> live Tesla -> OSM bundle.
  Stops/signals: personal active learned_controls merged with OSM bundle tiles
                 (personal wins within 25 m / 40 deg; tombstoned controls are hidden).
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from openpilot.selfdrive.ev.map_bundle import ControlHit, SharedMapReader, angle_diff, local_xy
from openpilot.selfdrive.ev.map_personal.store import CONTROL_MERGE_DEG, CONTROL_MERGE_M, PersonalMapStore


@dataclass(frozen=True)
class UnifiedSpeedMatch:
  limit_val: float
  metric: bool
  source: str     # "override" | "tesla_learned" | "tesla_live" | "osm"
  match_kind: str # "way_id" | "spatial" | "live" | "osm"


class UnifiedMapReader:
  def __init__(
    self,
    bundle_reader: SharedMapReader | None = None,
    personal_store: PersonalMapStore | None = None,
  ) -> None:
    self.bundle = bundle_reader if bundle_reader is not None else SharedMapReader()
    self.personal = personal_store if personal_store is not None else PersonalMapStore()

  def close(self) -> None:
    self.bundle.close()
    self.personal.close()

  def controls_ahead(
    self,
    lat: float,
    lon: float,
    bearing_deg: float,
    *,
    kind: int | None = None,
    max_dist_m: float = 600.0,
    max_bearing_deg: float = 40.0,
    max_lat_m: float = 30.0,
  ) -> list[ControlHit]:
    personal_hits = self.personal.controls_ahead(
      lat, lon, bearing_deg, kind=kind, active_only=True,
      max_dist_m=max_dist_m, max_bearing_deg=max_bearing_deg, max_lat_m=max_lat_m,
    )
    bundle_hits = self.bundle.controls_ahead(
      lat, lon, bearing_deg, kind=kind,
      max_dist_m=max_dist_m, max_bearing_deg=max_bearing_deg, max_lat_m=max_lat_m,
    )

    merged: list[ControlHit] = list(personal_hits)
    for bh in bundle_hits:
      if self.personal.is_tombstoned("learned_control", lat=bh.lat, lon=bh.lon, heading=bh.bearing):
        continue
      dup = False
      for ph in personal_hits:
        if ph.kind == bh.kind and angle_diff(ph.bearing, bh.bearing) <= CONTROL_MERGE_DEG:
          f, r = local_xy(ph.lat, ph.lon, ph.bearing, bh.lat, bh.lon)
          if math.hypot(f, r) <= CONTROL_MERGE_M:
            dup = True
            break
      if not dup:
        merged.append(bh)

    merged.sort(key=lambda h: h.forward_m)
    return merged

  def resolve_speed_limit(
    self,
    *,
    way_id: int | None,
    bin_idx: int | None,
    lat: float,
    lon: float,
    heading: float,
    tesla_live_val: float | None = None,
    osm_val: float | None = None,
    metric: bool = False,
    coords=None,
    db=None,
  ) -> UnifiedSpeedMatch | None:
    """Resolve speed limit across personal + live Tesla + OSM with unchanged priority.
    Personal overrides follow the live sign rules (speed_overrides.py); pass the matched
    way's coords (or the map db) so sign sections and the never-behind-the-sign cut apply."""
    ov = self.personal.find_speed_override(way_id, lat, lon, heading, coords=coords, db=db)
    if ov is not None:
      return UnifiedSpeedMatch(float(ov["mph"]), bool(ov["metric"]), "override", ov["match"])

    tl = self.personal.find_tesla_learned(way_id, bin_idx, lat=lat, lon=lon, heading=heading)
    if tl is not None:
      return UnifiedSpeedMatch(float(tl["limit_val"]), bool(tl["metric"]), "tesla_learned", tl["match"])

    if tesla_live_val is not None and tesla_live_val > 0:
      return UnifiedSpeedMatch(float(tesla_live_val), metric, "tesla_live", "live")

    if osm_val is not None and osm_val > 0:
      return UnifiedSpeedMatch(float(osm_val), metric, "osm", "osm")

    return None
