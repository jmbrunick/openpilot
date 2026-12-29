"""Positions for Tesla-learned speed-limit sections, and their re-anchoring after map updates.

Learned rows keep their compact list layout. Index 11 holds:
  [lat, lon, heading, start_lat, start_lon, end_lat, end_lon, before_m, after_m, source]
Section start and end are ordered in the direction of the saved heading.
An old row that cannot get a position carries "unavailable" there and otherwise stays as stored.
Re-anchoring changes only an in-memory view; the saved row keeps its original place unless a new
learned row needs that key (then the old row moves to a free key and is always placed by position).
"""
from __future__ import annotations

import logging
import math
import os
import sys

from openpilot.selfdrive.mapd import position_anchor as pa

log = logging.getLogger(__name__)

POS = 11
UNAVAILABLE = "unavailable"
BIN_M = 100.0
SECTION_TOL_M = 5.0


def _so():
  from openpilot.selfdrive.mapd import speed_overrides
  return sys.modules.get(speed_overrides.__name__, speed_overrides)


def position(r) -> list | None:
  if r is None or len(r) <= POS:
    return None
  p = r[POS]
  return p if valid_position(p) else None


def valid_position(p) -> bool:
  if not isinstance(p, (list, tuple)) or len(p) < 10:
    return False
  try:
    lat, lon = float(p[0]), float(p[1])
    if not (math.isfinite(lat) and math.isfinite(lon) and -90 <= lat <= 90 and -180 <= lon <= 180):
      return False
    if p[2] is not None and not math.isfinite(float(p[2])):
      return False
    if p[3] is not None:
      return all(x is not None and math.isfinite(float(x)) for x in p[3:9])
    return all(x is None for x in p[3:9])
  except (TypeError, ValueError):
    return False


def set_position(r: list, p) -> None:
  if len(r) == 10:
    r.append(0)
  if len(r) == POS:
    r.append(p)
  else:
    r[POS] = p


def _r(x):
  return round(float(x), 6)


def _dist(so, a, b) -> float:
  return math.hypot(*so._xy(float(a[0]), float(a[1]), float(b[0]), float(b[1])))


def _point(so, coords, s: float):
  return so._point_at(coords, float(s))


def _heading(so, coords, s: float) -> float:
  acc = 0.0
  last = 0.0
  for i in range(len(coords) - 1):
    seg = _dist(so, coords[i], coords[i + 1])
    if seg <= 1e-6:
      continue
    last = so._bearing(coords[i], coords[i + 1])
    if acc + seg >= s - 1e-6:
      return last
    acc += seg
  return last


def make_position(db, way_id: int, s: float, lat, lon, bearing, source: str = "car") -> list | None:
  """Position of the car (or of a backfilled section) plus the boundaries of its 100 m section."""
  so = _so()
  try:
    if lat is None or lon is None:
      return None
    lat, lon = float(lat), float(lon)
    if not (math.isfinite(lat) and math.isfinite(lon)) or (abs(lat) < 1e-6 and abs(lon) < 1e-6):
      return None
    if not (-90 <= lat <= 90 and -180 <= lon <= 180):
      return None
    h = None
    if bearing is not None and math.isfinite(float(bearing)):
      h = float(bearing) % 360.0
    coords = db.way_coords(int(way_id)) if db is not None and hasattr(db, "way_coords") else []
    if not coords or len(coords) < 2:
      return [_r(lat), _r(lon), None if h is None else round(h, 1), None, None, None, None, None, None, source]
    length = so._poly_len(coords)
    b = max(0, int(float(s) // BIN_M))
    lo = b * BIN_M
    hi = min((b + 1) * BIN_M, length)
    if source == "backfill" and lo > length + 0.5:
      return None
    lo = min(lo, length)
    hi = max(lo, hi)
    a = max(lo, min(float(s), hi))
    # Interior point gives a stable road direction at either end of the section.
    probe = a
    if hi - lo > 0.2:
      probe = min(max(a, lo + 0.1), hi - 0.1)
    road_h = _heading(so, coords, probe)
    if h is None:
      h = road_h
    if so.heading_delta(h, road_h) <= 90.0:
      start_s, end_s = lo, hi
      before, after = a - lo, hi - a
    else:
      start_s, end_s = hi, lo
      before, after = hi - a, a - lo
    start, end = _point(so, coords, start_s), _point(so, coords, end_s)
    return [_r(lat), _r(lon), round(h, 1), _r(start[0]), _r(start[1]), _r(end[0]), _r(end[1]),
            round(before, 1), round(after, 1), source]
  except Exception:
    log.exception("mapd: learned Tesla position could not be recorded")
    return None


def backfill_position(db, r: list) -> list | None:
  so = _so()
  info = db.way_info(int(r[0])) if db is not None and hasattr(db, "way_info") else None
  if not info or len(info.get("coords") or []) < 2:
    return None
  coords = info["coords"]
  length = so._poly_len(coords)
  lo = int(r[1]) * BIN_M
  if lo < 0 or lo > length + 0.5 or length <= 0:
    return None
  lo = min(lo, length)
  hi = max(lo, min(lo + BIN_M, length))
  mid = (lo + hi) / 2.0
  p = position(r)
  if p is not None:
    # A car position saved without a map: add the section boundaries from the same way.
    proj = so.along_way(float(p[0]), float(p[1]), coords)
    if proj is None:
      return None
    return make_position(db, int(r[0]), proj[0], p[0], p[1], p[2], source=str(p[9] or "car"))
  lat, lon = _point(so, coords, mid)
  return make_position(db, int(r[0]), mid, lat, lon, _heading(so, coords, mid), source="backfill")


def _leave_heading(so, coords, forward: bool) -> float:
  pts = list(reversed(coords)) if not forward else list(coords)
  end = pts[-1]
  for p in reversed(pts[:-1]):
    if _dist(so, p, end) > 1e-6:
      return so._bearing(p, end)
  return 0.0


def _enter_forward(so, coords, end) -> bool:
  return _dist(so, coords[0], end) <= _dist(so, coords[-1], end)


def _continuation(so, db, info: dict, coords, d: int, seen: set, target, remaining: float):
  if db is None or not hasattr(db, "ways_at"):
    return None
  end = coords[-1] if d > 0 else coords[0]
  h_in = _leave_heading(so, coords, d > 0)
  candidates = []
  for w in db.ways_at(end[0], end[1], so.JOIN_TOL_M):
    wid = int(w["way_id"])
    c = w.get("coords") or []
    if wid in seen or len(c) < 2:
      continue
    forward = _enter_forward(so, c, end)
    length = so._poly_len(c)
    probe_d = min(length, max(1.0, min(20.0, remaining)))
    start = c[0] if forward else c[-1]
    probe = _point(so, c, probe_d if forward else length - probe_d)
    if _dist(so, start, probe) <= 1e-6:
      continue
    out_h = so._bearing(start, probe)
    turn = so.heading_delta(out_h, h_in)
    if turn > 60.0:
      continue
    same = so._same_road(info.get("name", ""), info.get("highway", ""), w, info.get("ref", ""))
    if not same and turn > so.STRAIGHT_DEG:
      continue
    to_target = _dist(so, probe, target) if target is not None else turn
    candidates.append(((0 if same else 1), to_target, turn, w, 1 if forward else -1))
  if not candidates:
    return None
  candidates.sort(key=lambda x: (x[0], x[1], x[2]))
  return candidates[0][3], candidates[0][4]


def _walk(so, db, way_id: int, s: float, d: int, distance: float, target) -> list[tuple[int, float, float, bool, bool]]:
  """(way, lo, hi, include lo, include hi) pieces along the road."""
  info = db.way_info(int(way_id))
  if not info or len(info.get("coords") or []) < 2:
    return []
  coords = info["coords"]
  seen = {int(way_id)}
  remaining = max(0.0, float(distance))
  out = []
  while True:
    length = so._poly_len(coords)
    s = max(0.0, min(float(s), length))
    avail = (length - s) if d > 0 else s
    take = min(remaining, max(0.0, avail))
    ns = s + d * take
    lo, hi = min(s, ns), max(s, ns)
    out.append((int(way_id), lo, hi, True, True))
    remaining -= take
    if remaining <= 0.05:
      break
    nxt = _continuation(so, db, info, coords, d, seen, target, remaining)
    if nxt is None:
      break
    info, d = nxt
    way_id = int(info["way_id"])
    coords = info["coords"]
    seen.add(way_id)
    s = 0.0 if d > 0 else so._poly_len(coords)
  return out


class LearnedReanchorCache(pa.ReanchorCache):
  """Same snap, radius, heading and ambiguity rules as saved signs; only the section shape differs."""

  def _log(self, e, msg, args) -> None:
    # Learned sections can number in the thousands; LearnedAnchors logs one summary per map.
    pass

  def _row_matches(self, so, e: dict, db) -> bool:
    if e.get("relocated"):
      return False
    if not pa.row_matches_map(so, e, db):
      return False
    p = e.get("position")
    if p is None:
      return True
    info = db.way_info(int(e["way_id"]))
    if not info or len(info.get("coords") or []) < 2:
      return True
    coords = info["coords"]
    length = so._poly_len(coords)
    b = int(e["bin"])
    lo = b * BIN_M
    if p[3] is None:
      r = pa._dist_to_way(so, float(p[0]), float(p[1]), coords)
      if r is None:
        return True
      return lo - pa.ANCHOR_RADIUS_M <= r[1] <= min(lo + BIN_M, length) + pa.ANCHOR_RADIUS_M
    hi = min(lo + BIN_M, length)
    saved_len = float(p[7]) + float(p[8])
    if lo > length + SECTION_TOL_M or abs((hi - lo) - saved_len) > SECTION_TOL_M:
      return False
    a, z = _point(so, coords, lo), _point(so, coords, max(lo, hi))
    start, end = (p[3], p[4]), (p[5], p[6])
    return ((_dist(so, a, start) <= SECTION_TOL_M and _dist(so, z, end) <= SECTION_TOL_M) or
            (_dist(so, a, end) <= SECTION_TOL_M and _dist(so, z, start) <= SECTION_TOL_M))

  def _rebuild(self, so, e: dict, db, way: dict, s: float) -> dict | None:
    p = e["position"]
    coords = way["coords"]
    length = so._poly_len(coords)
    s = max(0.0, min(float(s), length))
    road_h = _heading(so, coords, s)
    heading = p[2]
    if heading is None:
      heading = road_h
    d = 1 if so.heading_delta(float(heading), float(road_h)) <= 90.0 else -1
    if p[3] is not None:
      before, after = float(p[7]), float(p[8])
      start, end = (p[3], p[4]), (p[5], p[6])
      if _dist(so, start, end) > 1.0:
        ahead = _point(so, coords, min(length, s + 2.0))
        behind = _point(so, coords, max(0.0, s - 2.0))
        if _dist(so, ahead, behind) > 0.1:
          local = so._bearing(behind, ahead)
          d = 1 if so.heading_delta(float(heading), local) <= 90.0 else -1
    else:
      before = float(e.get("offset", BIN_M / 2.0))
      before = max(0.0, min(BIN_M, before))
      after = BIN_M - before
      start = end = None
    wid = int(way["way_id"])
    spans = _walk(so, db, wid, s, -d, before, start) + _walk(so, db, wid, s, d, after, end)
    merged: list[list] = []
    for w, lo, hi, _, _ in spans:
      for m in merged:
        if m[0] == w and lo <= m[2] + 0.1 and hi >= m[1] - 0.1:
          m[1], m[2] = min(m[1], lo), max(m[2], hi)
          break
      else:
        merged.append([w, lo, hi])
    if not merged:
      return None
    n = dict(e)
    n["way_id"] = wid
    n["reanchored_from"] = int(e["way_id"])
    n["spans"] = [tuple(m) for m in merged]
    return n


class LearnedAnchors:
  def __init__(self, store) -> None:
    self.store = store
    self.db = None
    self.key = None
    self.cache = LearnedReanchorCache()
    self.displaced: set[tuple[int, int]] = set()
    self.spans: dict[tuple[int, int], list] = {}
    self.by_way: dict[int, list[tuple[int, int]]] = {}

  def bind(self, db) -> None:
    if db is None or not getattr(db, "loaded", False):
      if self.db is not None and db is not None and not getattr(db, "loaded", False):
        self.db = None
        self.key = None
        self._clear()
      return
    try:
      st = os.stat(db.path)
      sig = (st.st_mtime_ns, st.st_size, st.st_ino)
    except (OSError, AttributeError, TypeError):
      sig = None
    key = (id(db), getattr(db, "path", None), sig)
    if key == self.key:
      return
    self.db = db
    self.key = key
    self.cache = LearnedReanchorCache()
    self._clear()
    changed = False
    for r in self.store.rows.values():
      p = position(r)
      if p is not None and p[3] is not None:
        continue
      try:
        new = backfill_position(db, r)
      except Exception:
        log.exception("mapd: learned Tesla backfill failed")
        new = None
      if new is not None:
        set_position(r, new)
        changed = True
      elif p is None and (len(r) <= POS or r[POS] != UNAVAILABLE):
        # Keep every original value. Retry on a later map or when the car relearns this section.
        set_position(r, UNAVAILABLE)
        changed = True
    so = _so()
    for k in self.store.rows:
      self.update(k, so=so)
    if self.displaced:
      log.warning("mapd: learned Tesla limits: %d sections re-anchored by position, %d skipped",
                  len(self.spans), len(self.displaced) - len(self.spans))
    if changed:
      self.store.dirty = True
      previous = self.store._save_t
      self.store.save(0.0, force=True)
      self.store._save_t = previous

  def _clear(self) -> None:
    self.displaced = set()
    self.spans = {}
    self.by_way = {}

  def remove(self, k: tuple[int, int]) -> None:
    self.displaced.discard(k)
    old = self.spans.pop(k, None)
    if old:
      for w in {int(sp[0]) for sp in old}:
        lst = self.by_way.get(w)
        if lst is not None:
          lst[:] = [x for x in lst if x != k]
          if not lst:
            del self.by_way[w]

  def update(self, k: tuple[int, int], so=None) -> None:
    if self.db is None:
      return
    self.remove(k)
    r = self.store.rows.get(k)
    p = position(r)
    if p is None:
      return
    so = so or _so()
    e = {"way_id": int(k[0]), "bin": int(k[1]), "lat": p[0], "lon": p[1], "heading": p[2],
         "mph": r[2], "t": r[5], "position": p, "relocated": len(p) > 10 and bool(p[10])}
    n = self.cache._resolve(so, e, self.db)
    if n is None:
      self.displaced.add(k)       # ambiguous: keep stored, apply nowhere
      return
    if n is e:
      if e["relocated"]:
        self.displaced.add(k)
      return
    spans = list(n["spans"])
    self.displaced.add(k)
    self.spans[k] = spans
    for w in {int(sp[0]) for sp in spans}:
      self.by_way.setdefault(w, []).append(k)

  def covering(self, way_id: int, s: float) -> list[tuple[int, int]]:
    out = []
    for k in self.by_way.get(int(way_id), ()):
      for w, lo, hi in self.spans.get(k, ()):
        if w == int(way_id) and lo - 0.01 <= s <= hi + 0.01:
          out.append(k)
          break
    return out

  def all_covering(self, way_id: int, s: float) -> list[tuple[int, int]]:
    raw = (int(way_id), max(0, int(float(s) // BIN_M)))
    out = self.covering(way_id, float(s))
    if raw in self.store.rows and raw not in self.displaced:
      out.append(raw)
    return out

  def choose(self, way_id: int, s: float, active_only: bool = False):
    keys = self.all_covering(way_id, s)
    rows = self.store.rows
    if active_only:
      keys = [k for k in keys if rows.get(k) is not None and rows[k][8]]
    keys = [k for k in keys if k in rows]
    if not keys:
      return None

    def score(k):
      r = rows[k]
      interior = True
      if k in self.spans:
        interior = any(w == int(way_id) and lo + 0.05 < s < hi - 0.05 for w, lo, hi in self.spans[k])
      return (int(bool(r[8])), int(interior), int(r[6]), int(k not in self.displaced))

    return max(keys, key=score)

  def free_key(self, k: tuple[int, int]):
    """Move a displaced row away from k so a newly learned section can use k."""
    rows = self.store.rows
    r = rows.get(k)
    p = position(r)
    if r is None or p is None:
      return False
    for w, lo, hi in self.spans.get(k, ()):
      mid = (float(lo) + float(hi)) / 2.0
      first = max(0, int(mid // BIN_M))
      candidates = [first] + list(range(max(0, int(float(lo) // BIN_M)), max(0, int(float(hi) // BIN_M)) + 1))
      for b in candidates:
        nk = (int(w), int(b))
        if nk != k and nk not in rows:
          moved = list(r)
          moved[0], moved[1] = nk
          pp = list(p[:10]) + [1]
          set_position(moved, pp)
          self.remove(k)
          rows[nk] = moved
          self.update(nk)
          return True
    return False
