"""Recognize a turn onto another road while the Tesla speed limit is blank.

Releasing the held Tesla value returns the current limit to mapd's existing
selection: saved overrides and confirmed signs > learned section > the new
road's OSM limit (tagged, or the road-type default stored in the map pack).
"""
from __future__ import annotations

import math
from dataclasses import dataclass

TURN_DEG = 45.0
NO_BEARING_DEBOUNCE_S = 0.5   # one mapd cycle (2 Hz) when only map geometry shows the turn


def _valid(v) -> bool:
  return v is not None and math.isfinite(float(v))


def _delta(a: float, b: float) -> float:
  d = abs(float(a) - float(b)) % 360.0
  return min(d, 360.0 - d)


def _axis(a: float, b: float) -> float:
  """Angle between two road lines, whichever way the OSM ways were digitized."""
  d = _delta(a, b)
  return min(d, 180.0 - d)


def _directed(heading: float | None, ref: float | None) -> float | None:
  """Travel direction along the road line, or None when the direction is unknown."""
  if heading is None or ref is None:
    return ref
  return heading % 360.0 if _delta(heading, ref) <= 90.0 else (heading + 180.0) % 360.0


@dataclass
class _Road:
  way_id: int
  name: str
  heading: float | None       # road line from the map
  bearing: float | None       # travel direction along that road


def _road(context) -> _Road:
  from openpilot.selfdrive.mapd.osm_db import _point_to_polyline_m
  from openpilot.selfdrive.mapd.tesla_limit import road_key

  match, lat, lon, bearing, db = context
  coords = match.coords or (db.way_coords(int(match.way_id)) if db is not None else ())
  heading = None
  if coords and len(coords) >= 2 and _valid(lat) and _valid(lon):
    _, heading = _point_to_polyline_m(float(lat), float(lon), list(coords))
  car = float(bearing) % 360.0 if _valid(bearing) else None
  return _Road(int(match.way_id), road_key(match.road_name), heading, car)


class RoadChange:
  def __init__(self) -> None:
    self.reset()

  def reset(self) -> None:
    self.anchor: _Road | None = None
    self.pending_t: float | None = None
    self.released = False

  def remember(self, context) -> None:
    road = _road(context)
    road.bearing = _directed(road.heading, road.bearing)
    self.anchor = road
    self.pending_t = None

  def turned(self, context, now: float) -> bool:
    cur = _road(context)
    prev = self.anchor
    if prev is None or prev.heading is None:
      self.remember(context)
      return False
    if cur.heading is None:
      self.pending_t = None
      return False

    changed = cur.way_id != prev.way_id or bool(cur.name and prev.name and cur.name != prev.name)
    same_name = bool(cur.name and prev.name and cur.name == prev.name)
    axis = _axis(prev.heading, cur.heading)
    if not changed or same_name or axis < TURN_DEG:
      # Same road, a way split, or a straight continuation (even a renamed one).
      # Follow gradual curves so they never add up to a false turn.
      if prev.bearing is not None and axis < TURN_DEG:
        ref = prev.bearing
        # A U-turn on the same road reverses the direction of travel.
        if cur.bearing is not None and _delta(prev.bearing, cur.bearing) >= 180.0 - TURN_DEG:
          ref = cur.bearing
      else:
        ref = cur.bearing if cur.bearing is not None else prev.bearing
      cur.bearing = _directed(cur.heading, ref)
      if cur.bearing is None:
        cur.bearing = prev.bearing
      if not cur.name and prev.name:
        cur.name = prev.name      # unnamed short piece along a named road
      self.anchor = cur
      self.pending_t = None
      return False

    # A different road line. A map match snapping onto a cross street while the
    # car goes straight must not release: the car itself has to have turned.
    if cur.bearing is not None:
      if prev.bearing is not None:
        car_turn = _delta(prev.bearing, cur.bearing)
      else:
        car_turn = _axis(prev.heading, cur.bearing)
      self.pending_t = None
      return car_turn >= TURN_DEG

    # No usable car heading (stopped): the new road must still match on the next cycle.
    if self.pending_t is None:
      self.pending_t = now
      return False
    return now - self.pending_t >= NO_BEARING_DEBOUNCE_S
