"""Speed zones shorter than 100 yards are written out (Justin, Dec 30 2026).

A posted-limit zone shorter than SHORT_SEG_M (100 yd, ~91 m) is not published, whatever the
size of the jump (Justin, Dec 30: "If that speed zone is less than 100 yards should not
apply"). Small misses where saved sections overlap leave slivers, e.g. a 60 for ~40 m
between a 55 and a 40 on County Road 41. The previous limit holds across the short zone,
and when the following real zone differs the car goes straight to it. The lookahead
publishes that next real zone, so a lower zone after a sliver still slows the car early.
Several short zones in a row are skipped together.

Applied to the final resolved values mapd publishes (sign sections > Tesla-learned >
Tesla > OSM; temp limits still beat it), both the current limit and the lookahead.

Causality. A segment's length is only known ahead of time from map geometry:
  * geometric sources (sign sections, learned sections, OSM -- anything the lookahead
    profile can see): at the change point the profile gives the distance to the next
    change, so a short zone is recognized the moment it starts and held through, rises
    and drops alike, for any jump (geometry-backed, both ends known). A zone is short
    only when its end is known: if the profile ends before any change is seen, the
    zone is not treated as short;
  * live Tesla (no lookahead): unchanged for jumps over 15 mph. A rise of more than 15 mph
    is held until it has lasted SHORT_SEG_M of travel (delaying a rise is safe). A DROP is
    applied at once -- never delayed on a guess -- and if the previous limit comes back
    within SHORT_SEG_M the drop is ended at once (no rise hold).
    A live change of 15 mph or less uses saved / learned geometry when the profile agrees
    with the live value: if that zone is shorter than 100 yd it is held out. Without
    agreeing geometry the small live change still applies at once.
"""
from __future__ import annotations

import math

from openpilot.selfdrive.mapd import speed_overrides as so
from openpilot.selfdrive.nap import speed_units

SHORT_SEG_M = 91.44            # 100 yd
SHORT_JUMP_MPH = 15.0
SHORT_JUMP_MS = SHORT_JUMP_MPH * so.MPH_TO_MS + 0.05
EPS_MS = 0.3
PROFILE_MAX_M = 400.0
NEXT_MATCH_M = 40.0            # nxt (lead-adjusted) vs profile change distance
PROFILE_STEP_M = 5.0           # same step as the lookahead (NEXT_STEP_M)
BOUNDARY_EPS_M = 0.05          # sample just past a saved-section edge so a sliver of a few meters is seen
GEOMETRIC = (None, "sign", "tesla_learned", "osm", "osm_default", "osm_fallback")
YES_FRESH_S = 30.0             # a driver Yes is never written out for this long (Nov 1 2026)
YES_PASSED_M = -5.0            # car at / past the Yes sign point along the heading (GNSS slack)


class FreshYes:
  """The last driver Yes (Nov 1 2026, 1e0_041 / 1ea_108 on US 12).

  For YES_FRESH_S after a Yes, once the car is at or past the sign point the Yes reported, the
  Yes value beats an older confirmed section still covering the road there (1ea: an older 50
  covered the start of way 1557241351 for ~3 s after a Yes 60), and ShortSegmentHold never
  holds it back (1e0: the confirmed 60 was held as a "short" jump for ~95 m). Before the sign
  point the section rules are unchanged (the limit still starts at the sign)."""

  def __init__(self) -> None:
    self.clear()

  def clear(self) -> None:
    self.ms: float | None = None
    self.t = 0.0
    self.sign_ll: tuple[float, float] | None = None
    self.heading: float | None = None

  def start(self, mph: int, now: float, sign_lat=None, sign_lon=None, heading=None, limit_ms: float | None = None) -> None:
    self.ms = int(mph) * so.MPH_TO_MS if limit_ms is None else float(limit_ms)
    self.t = float(now)
    self.sign_ll = (float(sign_lat), float(sign_lon)) if sign_lat is not None and sign_lon is not None else None
    self.heading = float(heading) if heading is not None else None

  def fresh(self, now: float) -> bool:
    if self.ms is None:
      return False
    if now - self.t > YES_FRESH_S:
      self.clear()
      return False
    return True

  def passed_sign(self, lat, lon) -> bool:
    """Car at / past the sign point (unknown sign point or heading: treated as passed)."""
    if self.sign_ll is None or self.heading is None or lat is None or lon is None:
      return True
    x, y = so._xy(float(lat), float(lon), self.sign_ll[0], self.sign_ll[1])
    h = math.radians(self.heading)
    return x * math.sin(h) + y * math.cos(h) >= YES_PASSED_M

  def current(self, now: float, lat, lon) -> float | None:
    """Yes limit (m/s) that should be published now, else None."""
    if not self.fresh(now) or not self.passed_sign(lat, lon):
      return None
    return self.ms


def _entries_by_way(entries) -> dict[int, list]:
  """way_id -> the entries whose chain touches that way, in the original order.
  chain_at only looks at chain spans on the queried way, so this gives the same answer
  as scanning every entry."""
  by_way: dict[int, list] = {}
  for e in entries:
    seen = set()
    for sp in e.get("chain") or ():
      wid = int(sp[0])
      if wid not in seen:
        seen.add(wid)
        by_way.setdefault(wid, []).append(e)
  return by_way


def _travel_bearing(coords, s: float, d: int) -> float | None:
  """Bearing of travel at s along the way, moving in direction d (+1 toward the last node)."""
  if not coords or len(coords) < 2:
    return None
  acc = 0.0
  for i in range(len(coords) - 1):
    seg = math.hypot(*so._xy(coords[i + 1][0], coords[i + 1][1], coords[i][0], coords[i][1]))
    if s <= acc + seg or i == len(coords) - 2:
      h = so._bearing(coords[i], coords[i + 1])
      return h if d > 0 else (h + 180.0) % 360.0
    acc += seg
  return None


def _piece_samples(s_from: float, s_to: float, d: int, way_entries, way_id: int) -> list[float]:
  """Positions along a piece: every PROFILE_STEP_M, plus both sides of each saved-section edge."""
  lo, hi = min(s_from, s_to), max(s_from, s_to)
  n = int((hi - lo) // PROFILE_STEP_M)
  pts = {s_from + d * k * PROFILE_STEP_M for k in range(n + 1)}
  pts.add(s_to)
  for e in way_entries:
    for sp in e.get("chain") or ():
      if int(sp[0]) != int(way_id):
        continue
      for edge in (float(sp[1]), float(sp[2])):
        for x in (edge - BOUNDARY_EPS_M, edge + BOUNDARY_EPS_M):
          if lo <= x <= hi:
            pts.add(x)
  return sorted(pts, reverse=(d < 0))


def limit_profile(entries, db, way_id: int, coords, lat: float, lon: float, bearing: float | None,
                  learned=None, max_m: float = PROFILE_MAX_M) -> tuple[list[tuple[float, float]], float]:
  """([(start_m, ms), ...] change points from here, first at 0), walked meters. Same priority as the
  lookahead: confirmed section > learned section > OSM way maxspeed. ([], 0) when unknown."""
  if bearing is None or db is None or not coords:
    return [], 0.0
  try:
    chain_ways = {int(sp[0]) for e in entries for sp in (e.get("chain") or ())}
    pieces = so.route_ahead(db, int(way_id), coords, lat, lon, float(bearing), max_m=max_m, chain_ways=chain_ways)
  except Exception:
    return [], 0.0
  by_way = _entries_by_way(entries) if chain_ways else {}
  out: list[tuple[float, float]] = []
  walked = 0.0
  for i, (w, s_from, s_to, d, dist0) in enumerate(pieces):
    osm_ms = float(w.get("maxspeed_ms") or 0.0)
    wid = int(w["way_id"])
    way_entries = by_way.get(wid, [])
    for s in _piece_samples(s_from, s_to, d, way_entries, wid):
      # On the piece under the car use the car's bearing; further ahead use that piece's
      # own direction of travel, which can differ after a curve.
      brg = bearing
      if i > 0:
        tb = _travel_bearing(w.get("coords"), s, d)
        brg = bearing if tb is None else tb
      e = so.chain_at(way_entries, wid, s, bearing=brg) if way_entries else None
      if e is not None:
        ms = speed_units.record_ms(e)
      else:
        lm = learned(wid, s) if learned is not None else None
        ms = float(lm) if lm is not None else osm_ms
      dist = dist0 + abs(s - s_from)
      if ms <= 0.0:
        return out, walked    # unknown limit ahead: stop the profile
      walked = max(walked, dist)
      if not out or abs(ms - out[-1][1]) > EPS_MS:
        out.append((dist, ms))
  return out, walked


def _segments(prof, walked: float) -> list[tuple[float, float, float | None]]:
  """[(start_m, ms, end_m or None when it runs past the walk)] from a profile."""
  out = []
  for i, (start, ms) in enumerate(prof):
    end = prof[i + 1][0] if i + 1 < len(prof) else None
    out.append((start, ms, end))
  return out


def _is_short(start: float, end: float | None) -> bool:
  return end is not None and end - start < SHORT_SEG_M


def _next_real(prof, walked: float, i0: int = 1) -> tuple[float, float] | None:
  """First change at or after index i0 whose zone is not shorter than SHORT_SEG_M.
  Short zones (any jump) are skipped, including several in a row. None when every
  remaining zone is short or nothing changes."""
  for start, ms, end in _segments(prof, walked)[i0:]:
    if not _is_short(start, end):
      return start, ms
  return None


def _filtered_changes(held_ms: float, prof, walked: float) -> list[tuple[float, float]]:
  """The first real zone ahead that differs from the held limit, after zones shorter than
  100 yd are written out. Real zones equal to the held limit (held, sliver, held, then a
  different real zone) are scanned past, so a later lower zone is still published."""
  for start, ms, end in _segments(prof, walked)[1:]:
    if _is_short(start, end) or abs(ms - float(held_ms)) <= EPS_MS:
      continue
    return [(start, ms)]
  return []


def filter_next(held_ms: float, nxt, prof, walked: float):
  """Lookahead with short zones written out. Unchanged unless the profile sees nxt's change."""
  if nxt is None or len(prof) < 2:
    return nxt
  c1 = prof[1]
  if abs(c1[1] - float(nxt[0])) > EPS_MS or abs(c1[0] - float(nxt[1])) > NEXT_MATCH_M + so.NEXT_STEP_M:
    return nxt                 # the lookahead is not the profile's first change: no geometry, leave it
  off = float(nxt[1]) - c1[0]  # keep the caller's GNSS lead
  ch = _filtered_changes(held_ms, prof, walked)
  if not ch:
    # Nothing real ahead differs from the held limit. If the first change is itself a short
    # zone, drop it; otherwise keep the lookahead.
    end = prof[2][0] if len(prof) > 2 else None
    if _is_short(c1[0], end):
      return None
    return nxt
  return ch[0][1], max(0.0, ch[0][0] + off)


def _zone_ahead(prof, raw: float):
  """(short, next_real_ms) for the zone at the car, when the profile agrees with raw.

  short is True only when the zone's end is known (the profile shows the next change)
  and that end is less than 100 yd ahead. When the profile ends before any change,
  the end is unknown and the zone is not short. next_real_ms is the first zone from
  the next change on that is not shorter than 100 yd, or None."""
  if not prof or abs(prof[0][1] - raw) > EPS_MS:
    return None
  end = prof[1][0] if len(prof) > 1 else None
  short = _is_short(0.0, end)
  nr = _next_real(prof, 0.0, 1)
  return short, (nr[1] if nr is not None else None)


class ShortSegmentHold:
  """Causal current-limit filter (see module doc)."""

  def __init__(self) -> None:
    self.reset()

  def reset(self) -> None:
    self.pub: float | None = None
    self.raw_prev: float | None = None
    self.odo_change = 0.0
    self.drop_from: float | None = None   # limit a live (non-geometric) drop came from
    self.odo_drop = 0.0
    self.held = False
    self.yes_ms: float | None = None
    self.yes_t = 0.0

  def note_yes(self, mph: int, now: float, limit_ms: float | None = None) -> None:
    """A driver Yes: start over (no hold carried from before it) and never hold its value back."""
    self.reset()
    self.yes_ms, self.yes_t = (int(mph) * so.MPH_TO_MS if limit_ms is None else float(limit_ms)), float(now)

  def update(self, raw_ms: float, src: str | None, odo_m: float, prof=None, walked: float = 0.0,
             now: float | None = None) -> float:
    raw = float(raw_ms)
    if self.yes_ms is not None and now is not None and now - self.yes_t > YES_FRESH_S:
      self.yes_ms = None
    if self.yes_ms is not None and abs(raw - self.yes_ms) <= EPS_MS:
      if self.raw_prev is None or abs(raw - self.raw_prev) > EPS_MS:
        self.odo_change = odo_m
      self.raw_prev, self.held = raw, False
      self._adopt(raw, odo_m)        # a fresh Yes is never written out
      return raw
    if self.raw_prev is None or abs(raw - self.raw_prev) > EPS_MS:
      self.odo_change = odo_m
    self.raw_prev = raw
    self.held = False

    geo_src = src in GEOMETRIC
    zone = _zone_ahead(prof, raw) if prof else None
    geo = geo_src and zone is not None
    # Live Tesla: geometry only counts for a small change, and only when the profile agrees.
    live_geo = (not geo_src) and zone is not None and self.pub is not None and abs(raw - self.pub) <= SHORT_JUMP_MS

    if self.pub is not None and abs(raw - self.pub) <= EPS_MS:
      return self.pub

    if geo or live_geo:
      short, next_real = zone
      run = odo_m - self.odo_change
      # remaining length: distance to next profile change, plus distance already driven in this raw value
      end = prof[1][0] if prof and len(prof) > 1 else None
      # Short only when the end is known (a change is seen ahead). A profile that stops
      # before any change leaves the end unknown, so the zone is not treated as short.
      short = end is not None and (run + end) < SHORT_SEG_M
      if short:
        if self.pub is None:
          # Start or road change: do not carry another road's limit. Take the next real zone
          # on this road early only when it is lower (early slowdown); otherwise use raw.
          if next_real is not None and next_real < raw - EPS_MS:
            self.held = True
            self.pub = next_real
            return next_real
          self._adopt(raw, odo_m)
          return raw
        self.held = True
        return self.pub
      self._adopt(raw, odo_m)
      return raw

    # No usable geometry.
    if self.pub is None:
      self._adopt(raw, odo_m)
      return raw
    if geo_src and abs(raw - self.pub) <= SHORT_JUMP_MS:
      # geometric source but profile does not describe this value: old small-jump behavior
      self._adopt(raw, odo_m)
      return raw
    if not geo_src and abs(raw - self.pub) <= SHORT_JUMP_MS:
      self._adopt(raw, odo_m)       # live Tesla small change without geometry: immediate
      return raw
    # big jump, live Tesla (or geometric source whose profile disagrees)
    run = odo_m - self.odo_change
    if raw < self.pub:
      self._adopt(raw, odo_m, drop=True)
      return raw
    if self.drop_from is not None and abs(raw - self.drop_from) <= EPS_MS and odo_m - self.odo_drop < SHORT_SEG_M:
      self._adopt(raw, odo_m)        # the drop was a sliver: end it now
      return raw
    if run < SHORT_SEG_M:
      self.held = True
      return self.pub                # a rise must last 100 yd
    self._adopt(raw, odo_m)
    return raw

  def _adopt(self, raw: float, odo_m: float, drop: bool = False) -> None:
    if drop and self.pub is not None:
      self.drop_from, self.odo_drop = self.pub, odo_m
    elif not drop:
      self.drop_from = None
    self.pub = raw
