"""Re-anchor saved speed-limit rows by position when an OSM update renumbers their ways.

Saved rows (confirmed signs, manual / stalk overrides, opposite-direction resume rows) are keyed
to OSM way ids. An OSM map update can renumber a road, and the row then stops matching. Each row
also stores where its sign (or anchor) is (lat / lon) and the heading it was saved with, so the
row can be found again by position:

  * A row is checked against the current map. It still matches when every way in its chain (or
    its way) exists and the saved position lies on the row's own way within ANCHOR_RADIUS_M.
  * Otherwise the saved position is snapped to the nearest road within ANCHOR_RADIUS_M whose
    direction is within ANCHOR_HEADING_DEG of the saved heading (either way along the road).
  * Roads that touch (same junction) count as one road. If two separate roads both fit and the
    second is not clearly farther (within ANCHOR_MARGIN_M of the nearest), the match is ambiguous:
    the row is skipped and logged, never applied to a road it may not belong to.
  * The row's chain is rebuilt on the new way ids from the snapped point with the same builders
    the row was written with (sign chain, forward-only stalk chain, manual stretch, resume chain
    behind the sign), and cut to the saved section length.

Only in-memory copies are changed; the JSON file keeps the original rows. Results are cached per
row and map, so a lookup at 2 Hz costs nothing after the first check.
"""
from __future__ import annotations

import logging
import math
import os

log = logging.getLogger(__name__)

ANCHOR_RADIUS_M = 25.0     # saved position must be within this of the road
ANCHOR_HEADING_DEG = 45.0  # road direction vs saved heading (either direction along the road)
ANCHOR_MARGIN_M = 8.0      # a second, separate road this close to the nearest one = ambiguous
JOIN_M = 5.0


def _dist_to_way(so, lat, lon, coords) -> tuple[float, float, float] | None:
  """(distance m, s along way, segment bearing) of the closest point on the polyline."""
  if not coords or len(coords) < 2:
    return None
  best = None
  s = 0.0
  for i in range(len(coords) - 1):
    ax, ay = so._xy(coords[i][0], coords[i][1], lat, lon)
    bx, by = so._xy(coords[i + 1][0], coords[i + 1][1], lat, lon)
    abx, aby = bx - ax, by - ay
    ab2 = abx * abx + aby * aby
    seg = math.sqrt(ab2)
    t = 0.0 if ab2 < 1e-6 else max(0.0, min(1.0, (-ax * abx - ay * aby) / ab2))
    d = math.hypot(ax + t * abx, ay + t * aby)
    if best is None or d < best[0]:
      best = (d, s + t * seg, so._bearing(coords[i], coords[i + 1]))
    s += seg
  return best


def _ways_near(db, lat: float, lon: float, radius_m: float) -> list[dict]:
  if db is None or not hasattr(db, "_candidates"):
    return []
  pad = radius_m / 111000.0 * 1.5 + 1e-5
  out = []
  try:
    rows = db._candidates(lat, lon, pad_deg=pad)
  except Exception:
    return []
  from openpilot.selfdrive.mapd.osm_db import _is_non_road_highway, _unpack_coords
  for row in rows:
    try:
      c = _unpack_coords(row["coords"]) if row["coords"] else []
    except (IndexError, KeyError, TypeError):
      continue
    if len(c) < 2 or _is_non_road_highway(row["highway"]):
      continue
    out.append({"way_id": int(row["way_id"]), "name": row["name"] or "", "highway": row["highway"] or "",
                "coords": c})
  return out


def _axis_delta(so, seg_h: float, heading: float) -> float:
  return min(so.heading_delta(seg_h, heading), so.heading_delta(seg_h + 180.0, heading))


def _touch(so, a: dict, b: dict) -> bool:
  ca, cb = a["coords"], b["coords"]
  for p in (ca[0], ca[-1]):
    for q in (cb[0], cb[-1]):
      if so._near(p, q, JOIN_M):
        return True
  # A road split at a point mid-way (T or crossing end) : an end of one on the other.
  for p in (ca[0], ca[-1]):
    r = _dist_to_way(so, p[0], p[1], cb)
    if r is not None and r[0] <= JOIN_M:
      return True
  for q in (cb[0], cb[-1]):
    r = _dist_to_way(so, q[0], q[1], ca)
    if r is not None and r[0] <= JOIN_M:
      return True
  return False


def snap(so, db, lat: float, lon: float, heading: float | None):
  """Snap (lat, lon, heading) to the current map.
  Returns ("ok", way, s, dist) | ("ambiguous", None, None, None) | ("none", None, None, None)."""
  cands = []
  for w in _ways_near(db, lat, lon, ANCHOR_RADIUS_M):
    r = _dist_to_way(so, lat, lon, w["coords"])
    if r is None or r[0] > ANCHOR_RADIUS_M:
      continue
    if heading is not None and _axis_delta(so, r[2], float(heading)) > ANCHOR_HEADING_DEG:
      continue
    cands.append((r[0], w, r[1]))
  if not cands:
    return "none", None, None, None
  cands.sort(key=lambda c: c[0])
  # cluster touching ways into roads
  parent = list(range(len(cands)))

  def root(i):
    while parent[i] != i:
      parent[i] = parent[parent[i]]
      i = parent[i]
    return i
  for i in range(len(cands)):
    for j in range(i + 1, len(cands)):
      if _touch(so, cands[i][1], cands[j][1]):
        parent[root(i)] = root(j)
  best_cluster = root(0)
  best_d = cands[0][0]
  for k in range(1, len(cands)):
    if root(k) != best_cluster and cands[k][0] <= best_d + ANCHOR_MARGIN_M:
      return "ambiguous", None, None, None
  d, w, s = cands[0]
  return "ok", w, s, d


def _row_ways(e: dict) -> list[int]:
  if e.get("chain"):
    return [int(sp[0]) for sp in e["chain"]]
  return [int(e["way_id"])]


def row_matches_map(so, e: dict, db) -> bool:
  """True when the row's stored ways still exist and its saved position is on its own way."""
  ways = _row_ways(e)
  infos = {}
  for w in set(ways):
    info = db.way_info(w) if hasattr(db, "way_info") else None
    if info is None:
      return False
    infos[w] = info
  lat, lon = e.get("lat"), e.get("lon")
  if lat is None or lon is None:
    return True   # no position to check against: trust the way id
  own = int(e["way_id"]) if int(e["way_id"]) in infos else ways[0]
  r = _dist_to_way(so, float(lat), float(lon), infos[own]["coords"])
  if r is None:
    return True
  if r[0] <= ANCHOR_RADIUS_M:
    return True
  # The saved position can sit on another piece of the same chain (sign moved to the next way).
  for info in infos.values():
    rr = _dist_to_way(so, float(lat), float(lon), info["coords"])
    if rr is not None and rr[0] <= ANCHOR_RADIUS_M:
      return True
  return False


def _clip_end(chain, length: float):
  out = []
  for sp in chain:
    w, s0, s1, a0, a1 = int(sp[0]), float(sp[1]), float(sp[2]), float(sp[3]), float(sp[4])
    lo, hi = min(a0, a1), max(a0, a1)
    if lo >= length - 0.05:
      continue
    if hi > length:
      f = (length - a0) / (a1 - a0) if abs(a1 - a0) > 1e-6 else 0.0
      sc = s0 + f * (s1 - s0)
      if a1 > a0:
        s1, a1 = sc, length
      else:
        s1, a1 = sc, length
    out.append([w, round(s0, 1), round(s1, 1), round(a0, 1), round(a1, 1)])
  return out


def rebuild_row(so, e: dict, db, way: dict, s: float) -> dict | None:
  """Copy of row e re-keyed to the snapped way / position on the current map."""
  from openpilot.selfdrive.mapd import speed_overrides as sov
  heading = float(e.get("heading", 0.0))
  coords = way["coords"]
  pos = sov.along_way(float(e["lat"]), float(e["lon"]), coords)
  seg_h = pos[1] if pos is not None else 0.0
  d = 1 if sov.heading_delta(heading, seg_h) <= 90.0 else -1
  n = dict(e)
  n["_orig"] = e
  n["way_id"] = int(way["way_id"])
  n["from_s"] = round(float(s), 1)
  n["dir"] = d
  n["reanchored_from"] = int(e["way_id"])
  if not e.get("chain"):
    return n
  old_len = sov._chain_len(e["chain"])
  src = str(e.get("source", ""))
  sign_at = e.get("sign_at")
  if sov.is_resume(e):
    chain = sov.build_chain(int(way["way_id"]), float(s), d, coords, db, carry_m=-1.0)
  elif src == sov.STALK_SOURCE or sign_at == "manual_forward":
    chain = sov.build_chain(int(way["way_id"]), float(s), d, coords, db, carry_m=-1.0, mph=int(e["mph"]))
  elif sign_at == "manual_stretch":
    # saved position is the stretch start (previous map change behind the car): build forward
    chain = sov.build_chain(int(way["way_id"]), float(s), d, coords, db, carry_m=-1.0)
  else:
    chain = sov.build_chain(int(way["way_id"]), float(s), d, coords, db, mph=int(e["mph"]))
  if not chain:
    return None
  if old_len > 0.0:
    chain = _clip_end(chain, old_len + 1.0)
  n["chain"] = [[int(sp[0])] + [round(float(x), 1) for x in sp[1:]] for sp in chain]
  return n


class ReanchorCache:
  def __init__(self) -> None:
    self.key = None
    self.rows: dict[int, dict | None] = {}
    self.logged: set = set()

  def entries_for(self, so, entries: list[dict], db) -> list[dict]:
    if db is None or not getattr(db, "loaded", False):
      return entries
    try:
      dm = os.path.getmtime(db.path)
    except (OSError, AttributeError, TypeError):
      dm = None
    key = (id(db), dm, id(entries), len(entries), getattr(so, "_rev", 0))
    if key != self.key:
      self.key = key
      self.rows = {}
    out = []
    for e in entries:
      k = id(e)
      if k not in self.rows:
        self.rows[k] = self._resolve(so, e, db)
      r = self.rows[k]
      if r is not None:
        out.append(r)
    return out

  def _resolve(self, so, e: dict, db) -> dict | None:
    try:
      if self._row_matches(so, e, db):
        return e
      lat, lon = e.get("lat"), e.get("lon")
      if lat is None or lon is None:
        return e
      status, way, s, _d = snap(so, db, float(lat), float(lon), e.get("heading"))
      if status == "ok":
        n = self._rebuild(so, e, db, way, s)
        if n is not None:
          self._log(e, "re-anchored %s mph from way %s to way %s by position", (e.get("mph"), e.get("way_id"), n["way_id"]))
          return n
        return None
      if status == "ambiguous":
        self._log(e, "saved limit %s mph (way %s) not re-anchored: more than one road fits its position; skipped",
                  (e.get("mph"), e.get("way_id")))
        return None
      # No road within the radius: keep the row as stored (it matches nothing unless its way returns).
      return e
    except Exception:
      log.exception("speed override re-anchor failed")
      return e

  def _row_matches(self, so, e: dict, db) -> bool:
    return row_matches_map(so, e, db)

  def _rebuild(self, so, e: dict, db, way: dict, s: float) -> dict | None:
    return rebuild_row(so, e, db, way, s)

  def _log(self, e, msg, args) -> None:
    k = (e.get("way_id"), e.get("t"), e.get("mph"), msg)
    if k in self.logged:
      return
    self.logged.add(k)
    log.warning("mapd: " + msg, *args)
