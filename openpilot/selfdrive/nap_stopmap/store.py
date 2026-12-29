"""Stop-sign map: the OSM seed plus learned stops, looked up by position and heading.

A stop counts only when it applies to the approach the car is on: the record's
approach bearing within BEARING_TOL_DEG of the car's heading, ahead of the car,
and within a lateral band around the straight line ahead. Seed records are already
resolved to the road and direction they apply to (scripts/nap/build_stop_seed.py),
so a stop on a cross street (approach bearing ~90 deg off) never matches.
"""
from __future__ import annotations

import math
import os
import time
from dataclasses import dataclass, field

from openpilot.selfdrive.ev.map_backup import durable_load_json, durable_write_json, load_latest_snapshot_file, log_trim
from openpilot.selfdrive.nap_stopmap.seed import FLAG_ALL_WAY, FLAG_DIRECTED, Approach, load_file, read_bbox, seed_files

CELL_DEG = 0.01
MAX_AHEAD_M = 600.0
BEHIND_M = 3.0
BEARING_TOL_DEG = 40.0      # curved approaches: the record holds the last 15 m before the line
LAT_BASE_M = 7.0
LAT_PER_M = 0.25            # the band widens ahead so a curving approach still matches
MERGE_M = 25.0              # a learned stop this close (same approach) to another is the same stop
MAX_LEARNED = 2000

SRC_NONE = 0
SRC_OSM = 1
SRC_CAM = 2                 # learned: a camera confirmation (day or night) where the car then stopped; active
SRC_INTENT = 3              # learned: model-only stop (log-only candidate until a camera confirmation)

TRUST_LEAD = 1              # good enough to start the regen approach before the model's own stop intent:
LEAD_REACH_M = 250.0        # within lead_reach(v) (this, longer at speed so a regen-only approach can start
LEAD_REACH_MAX_M = 600.0    #     in time from 55 mph), ...
LEAD_BEARING_DEG = 15.0     # ... nearly straight ahead (a curve or a turn before the stop often means
LEAD_LAT_BASE_M = 4.0       #     another road), from a learned stop or a direction-resolved OSM stop.
LEAD_LAT_PER_M = 0.05       #     stopmapd also needs the same stop for LEAD_STABLE_S.
LEAD_LAT_MAX_M = 15.0
LEAD_REACH_A = 0.45         # m/s^2: reach = the distance to slow from v at about this, plus a margin
LEAD_REACH_PAD_M = 40.0

LEARNED_PATH = "/data/media/0/ev/stop_signs_learned.json"


def lead_reach(v: float) -> float:
  v = max(0.0, float(v)) if math.isfinite(v) else 0.0
  return min(LEAD_REACH_MAX_M, max(LEAD_REACH_M, v * v / (2.0 * LEAD_REACH_A) + LEAD_REACH_PAD_M))


def _m_per_deg(lat: float) -> tuple[float, float]:
  return 111320.0, 111320.0 * math.cos(math.radians(lat))


def angle_diff(a: float, b: float) -> float:
  return abs((a - b + 180.0) % 360.0 - 180.0)


def local(lat0: float, lon0: float, brg: float, lat: float, lon: float) -> tuple[float, float]:
  """(forward, right) metres of (lat, lon) from (lat0, lon0) for a car heading brg."""
  my, mx = _m_per_deg(lat0)
  n, e = (lat - lat0) * my, (lon - lon0) * mx
  r = math.radians(brg)
  return n * math.cos(r) + e * math.sin(r), -n * math.sin(r) + e * math.cos(r)


@dataclass
class Learned:
  lat: float
  lon: float
  bearing: float
  kind: int                         # SRC_CAM / SRC_INTENT
  drives: list = field(default_factory=list)
  hits: int = 0
  last_t: float = 0.0

  @property
  def active(self) -> bool:
    """The planner only uses a camera-confirmed stop (day or night). Model-only stays a candidate."""
    return self.kind == SRC_CAM and self.hits >= 1

  def to_json(self) -> dict:
    return {"lat": round(self.lat, 6), "lon": round(self.lon, 6), "brg": round(self.bearing, 1), "kind": self.kind,
            "drives": list(self.drives)[-8:], "hits": self.hits, "t": round(self.last_t)}

  @staticmethod
  def from_json(d: dict) -> Learned:
    return Learned(float(d["lat"]), float(d["lon"]), float(d["brg"]), int(d["kind"]), list(d.get("drives", [])),
                   int(d.get("hits", 0)), float(d.get("t", 0.0)))


@dataclass
class Match:
  dist_m: float                     # along the heading to the stop line
  lateral_m: float
  source: int
  flags: int
  trust: int
  bearing_diff: float
  lat: float = 0.0
  lon: float = 0.0


class LearnedStore:
  def __init__(self, path: str = LEARNED_PATH) -> None:
    self.path = path
    self.items: list[Learned] = []
    self.dirty = False
    self.mtime = 0.0
    self._corrupt_unrecoverable = False
    self.load()

  def _file_mtime(self) -> float:
    try:
      return os.path.getmtime(self.path)
    except OSError:
      return 0.0

  def refresh(self) -> bool:
    """Reload when someone else (the CLI's clear-learned) rewrote the file. True if reloaded."""
    if self._file_mtime() != self.mtime:
      self.load()
      self.dirty = False
      return True
    return False

  def load(self) -> None:
    self.mtime = self._file_mtime()
    raw, source = durable_load_json(
      self.path,
      validator=lambda d: isinstance(d, dict) and isinstance(d.get("stops", []), list),
      snapshot_loader=lambda: load_latest_snapshot_file(
        os.path.basename(self.path), ev_dir=os.path.dirname(self.path) or None
      ),
    )
    if source == "corrupt":
      self._corrupt_unrecoverable = True
      return
    self._corrupt_unrecoverable = False
    if raw is None:
      self.items = []
      return
    try:
      self.items = [Learned.from_json(d) for d in raw.get("stops", [])]
    except (KeyError, TypeError, ValueError):
      self._corrupt_unrecoverable = True

  def save(self) -> bool:
    if self._corrupt_unrecoverable and not self.items:
      return False
    payload = {"version": 1, "stops": [s.to_json() for s in self.items]}
    if durable_write_json(self.path, payload, compact=True):
      self._corrupt_unrecoverable = False
      self.dirty = False
      self.mtime = self._file_mtime()
      try:
        from openpilot.selfdrive.ev.map_personal.sync import mirror_stops
        mirror_stops(self.path)
      except Exception:
        pass
      return True
    return False

  def clear(self) -> int:
    n = len(self.items)
    self.items = []
    self.dirty = True
    return n

  def near(self, lat: float, lon: float, brg: float, kind: int | None = None) -> Learned | None:
    best, best_d = None, MERGE_M
    for s in self.items:
      if kind is not None and s.kind != kind:
        continue
      if angle_diff(s.bearing, brg) > BEARING_TOL_DEG:
        continue
      f, r = local(lat, lon, brg, s.lat, s.lon)
      d = math.hypot(f, r)
      if d < best_d:
        best, best_d = s, d
    return best

  def add(self, lat: float, lon: float, brg: float, kind: int, drive: str, now: float | None = None) -> Learned:
    now = time.time() if now is None else now  # noqa: TID251  wall clock: last_t persists across boots
    s = self.near(lat, lon, brg)  # any kind: a camera confirmation promotes a model-only candidate
    if s is None:
      s = Learned(lat, lon, brg % 360.0, kind)
      self.items.append(s)
      if len(self.items) > MAX_LEARNED:
        self.items.sort(key=lambda x: x.last_t)
        dropped = len(self.items) - MAX_LEARNED
        del self.items[:dropped]
        log_trim("stop_signs_learned", dropped, len(self.items), MAX_LEARNED)
    elif kind == SRC_CAM:
      s.lat, s.lon, s.kind = lat, lon, SRC_CAM  # the camera line is the better position
    elif s.kind != SRC_CAM:
      k = s.hits + 1
      s.lat += (lat - s.lat) / k
      s.lon += (lon - s.lon) / k
    s.hits += 1
    if drive not in s.drives:
      s.drives.append(drive)
    s.last_t = now
    self.dirty = True
    return s


BBOX_PAD_DEG = 0.1


class StopMap:
  """seed=None: the packaged state files, each decoded only once the car is inside its box."""

  def __init__(self, seed: list[Approach] | None = None, learned: LearnedStore | None = None) -> None:
    self.learned = learned if learned is not None else LearnedStore()
    self.grid: dict[tuple[int, int], list[Approach]] = {}
    self.n_seed = 0
    self.files: list[tuple[str, tuple[float, float, float, float]]] = []
    self.loaded: set[str] = set()
    if seed is None:
      for p in seed_files():
        bb = read_bbox(p)
        if bb is not None:
          self.files.append((p, bb))
    else:
      self._index(seed)

  def _index(self, apps: list[Approach]) -> None:
    for a in apps:
      self.grid.setdefault((int(math.floor(a.lat / CELL_DEG)), int(math.floor(a.lon / CELL_DEG))), []).append(a)
    self.n_seed += len(apps)

  def ensure(self, lat: float, lon: float) -> None:
    for p, (la0, lo0, la1, lo1) in self.files:
      if p not in self.loaded and la0 - BBOX_PAD_DEG <= lat <= la1 + BBOX_PAD_DEG and lo0 - BBOX_PAD_DEG <= lon <= lo1 + BBOX_PAD_DEG:
        self.loaded.add(p)
        self._index(load_file(p))

  def _cells(self, lat: float, lon: float, brg: float, reach: float):
    my, mx = _m_per_deg(lat)
    r = math.radians(brg)
    pts = [(lat, lon), (lat + reach / 2 * math.cos(r) / my, lon + reach / 2 * math.sin(r) / mx),
           (lat + reach * math.cos(r) / my, lon + reach * math.sin(r) / mx)]
    seen = set()
    for la, lo in pts:
      ci, cj = int(math.floor(la / CELL_DEG)), int(math.floor(lo / CELL_DEG))
      for di in (-1, 0, 1):
        for dj in (-1, 0, 1):
          seen.add((ci + di, cj + dj))
    return seen

  def candidates(self, lat: float, lon: float, brg: float, reach: float = MAX_AHEAD_M):
    for c in self._cells(lat, lon, brg, reach):
      for a in self.grid.get(c, ()):
        yield a.lat, a.lon, a.bearing, a.flags, SRC_OSM
    for s in self.learned.items:
      if s.active:
        yield s.lat, s.lon, s.bearing, 0, s.kind

  def ahead(self, lat: float, lon: float, brg: float, reach: float = MAX_AHEAD_M,
            lead_m: float = LEAD_REACH_M) -> Match | None:
    """The nearest stop line ahead that applies to this approach, or None."""
    if not all(math.isfinite(x) for x in (lat, lon, brg)):
      return None
    self.ensure(lat, lon)
    best: Match | None = None
    for la, lo, b, flags, src in self.candidates(lat, lon, brg, reach):
      bd = angle_diff(b, brg)
      if bd > BEARING_TOL_DEG:
        continue
      f, r = local(lat, lon, brg, la, lo)
      if not (-BEHIND_M <= f <= reach) or abs(r) > LAT_BASE_M + LAT_PER_M * max(f, 0.0):
        continue
      lat_ok = abs(r) <= min(LEAD_LAT_BASE_M + LEAD_LAT_PER_M * max(f, 0.0), LEAD_LAT_MAX_M)
      straight = f <= lead_m and bd <= LEAD_BEARING_DEG and lat_ok
      resolved = src != SRC_OSM or bool(flags & (FLAG_DIRECTED | FLAG_ALL_WAY))
      trust = TRUST_LEAD if (straight and resolved) else 0
      if best is None or f < best.dist_m:
        best = Match(f, r, src, flags, trust, bd, la, lo)
    return best
