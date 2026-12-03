"""Gates for the red-light-in-path experiment. No cereal imports.

Two cheap checks run before the camera is touched, in this order:

  1. Speed. Off above NAPRedLightPathMaxMph (default 70 mph) on livePose
     speed. There is no federal (MUTCD) speed cap for signals and Minnesota
     has signalized 65 mph expressways, so the cap is a setting, not a rule.
     A missing speed also skips: no data, no check.
  2. Map. When the map data lists OSM traffic signals, the camera check runs
     only while a signal lies ahead within max(150 m, 10 s of travel). With
     no signal data, or an area the signal data does not cover, the check
     keeps running under the speed gate.

Signal data, read only, whichever exists:
  * overhead_us.sqlite next to the map pack, table ``overhead``, kind
    'signal' (the NAP overhead layer: highway=traffic_signals nodes on
    drivable roads);
  * the same ``overhead`` table inside the map pack itself;
  * a plain ``traffic_signals(lat, lon)`` table in either file;
  * signals_fetched.sqlite and signals_seed.sqlite beside the pack
    (signal_layer.py: a seed shipped in git, plus an optional Overpass fetch).
The map pack on nap-dev has no signal table, so before signal_layer.py every tick
read mapState unknown. This file only reads; signal_layer.py writes the two
small signal files.
"""
from __future__ import annotations

import math
import os
import sqlite3
from dataclasses import dataclass

MPH = 0.44704
DEFAULT_MAX_MPH = 70.0
MIN_MAX_MPH = 10.0
MAX_MAX_MPH = 120.0
RANGE_MIN_M = 150.0
RANGE_SECONDS = 10.0
BEHIND_M = 15.0          # a node just behind the car: we may be inside the junction
LATERAL_M = 45.0         # curves and offset nodes
COVERAGE_M = 5000.0      # no signal within this: the data may not cover here
EARTH_R_M = 6371000.0
MIN_BEARING_SPEED = 1.0  # m/s, gps bearing is noise below this
REOPEN_CHECK_S = 15.0
# Point of no return. Inside COMMIT_S of the stop line the car proceeds on what it already decided.
# 3.5 s is a comfortable-stop budget (3 m/s^2 needs v/(2*3) = 3.3 s at 45 mph, 4.8 s at 65 mph), a
# yellow of 3 to 4 s at 25 to 40 mph (ITE: 1 s reaction + v/(2a) with a = 3 m/s^2), plus the 1 Hz tick and
# the 1.5 s GNSS lag in the distance. Any shorter and a late amber would start a hard stop; any
# longer and a light that was green two seconds ago would make us brake for a stale decision.
COMMIT_S = 3.5
COMMIT_MIN_MS = 4.5      # below ~10 mph a stop needs under 4 m (3 m/s^2): nothing to commit to
COMMIT_NEW_SIGNAL_M = 25.0  # nearest-signal distance jumping up by this much means a different signal
OVERLAY_FILE = "overhead_us.sqlite"
LEARNED_FILE = "signals_learned.sqlite"   # = signal_layer.LEARNED_FILE (that module is imported lazily)

# Gate results (match RedLightPathNAP.GateState).
CHECKED = "checked"
SKIPPED_SPEED = "skippedSpeed"
SKIPPED_NO_MAP_SIGNAL = "skippedNoMapSignal"
NO_DATA = "noData"
# Map results (match RedLightPathNAP.MapState).
MAP_UNKNOWN = "unknown"
MAP_SIGNAL_AHEAD = "signalAhead"
MAP_NONE = "none"


def max_ms_from_param(raw) -> float:
  """NAPRedLightPathMaxMph (int, mph) to m/s. Bad or missing values give the default; clamped."""
  try:
    mph = float(raw)
  except (TypeError, ValueError):
    mph = DEFAULT_MAX_MPH
  if not math.isfinite(mph):
    mph = DEFAULT_MAX_MPH
  return max(MIN_MAX_MPH, min(MAX_MAX_MPH, mph)) * MPH


def speed_gate(v_ms: float | None, max_ms: float) -> str | None:
  """None when the speed lets the check run, else the gate state that skips it."""
  if v_ms is None or not math.isfinite(v_ms):
    return NO_DATA
  if v_ms > max_ms:
    return SKIPPED_SPEED
  return None


def map_range_m(v_ms: float) -> float:
  v = v_ms if v_ms is not None and math.isfinite(v_ms) else 0.0
  return max(RANGE_MIN_M, RANGE_SECONDS * max(0.0, v))


@dataclass(frozen=True)
class MapResult:
  state: str            # MAP_*
  signal_m: float       # nearest signal ahead along the heading, -1 when none
  range_m: float


def _has_table(con, name: str) -> bool:
  try:
    return con.execute("SELECT 1 FROM sqlite_master WHERE type='table' AND name=?", (name,)).fetchone() is not None
  except sqlite3.Error:
    return False


def _signal_queries(con) -> list[str]:
  """SQL (lat, lon, with %s box params) for every signal table this file has."""
  out = []
  if _has_table(con, "overhead"):
    out.append("SELECT lat, lon FROM overhead WHERE kind='signal' AND lat BETWEEN ? AND ? AND lon BETWEEN ? AND ?")
  if _has_table(con, "traffic_signals"):
    out.append("SELECT lat, lon FROM traffic_signals WHERE lat BETWEEN ? AND ? AND lon BETWEEN ? AND ?")
  return out


def _rows(con, queries, lat: float, lon: float, radius_m: float):
  dlat = math.degrees(radius_m / EARTH_R_M)
  dlon = dlat / max(math.cos(math.radians(lat)), 1e-6)
  box = (lat - dlat, lat + dlat, lon - dlon, lon + dlon)
  rows = []
  for sql in queries:
    rows.extend(con.execute(sql, box).fetchall())
  return rows


def signals_ahead(con, lat: float, lon: float, bearing_deg: float | None, v_ms: float) -> MapResult:
  """Map result for a read-only connection. Never raises; any problem is MAP_UNKNOWN."""
  rng = map_range_m(v_ms)
  unknown = MapResult(MAP_UNKNOWN, -1.0, rng)
  if con is None or not all(isinstance(x, (int, float)) and math.isfinite(x) for x in (lat, lon)):
    return unknown
  try:
    queries = _signal_queries(con)
    if not queries:
      return unknown
    # Coverage: a pack with signals somewhere near. Signal-free surroundings
    # mean the data may simply not reach here, so the camera keeps checking.
    near = _rows(con, queries, lat, lon, COVERAGE_M)
    if not near:
      return unknown
    if bearing_deg is None or not math.isfinite(bearing_deg):
      # No heading: any signal within range in any direction counts as "ahead".
      k = math.radians(1) * EARTH_R_M
      best = None
      for la, lo in near:
        e = (lo - lon) * k * math.cos(math.radians(lat))
        n = (la - lat) * k
        d = math.hypot(e, n)
        if d <= rng and (best is None or d < best):
          best = d
      return MapResult(MAP_SIGNAL_AHEAD, best, rng) if best is not None else MapResult(MAP_NONE, -1.0, rng)
    h = math.radians(bearing_deg)
    hx, hy = math.sin(h), math.cos(h)
    k = math.radians(1) * EARTH_R_M
    best = None
    for la, lo in near:
      e = (lo - lon) * k * math.cos(math.radians(lat))
      n = (la - lat) * k
      along = e * hx + n * hy
      lateral = e * hy - n * hx
      if -BEHIND_M <= along <= rng and abs(lateral) <= LATERAL_M:
        if best is None or along < best:
          best = along
    if best is None:
      return MapResult(MAP_NONE, -1.0, rng)
    return MapResult(MAP_SIGNAL_AHEAD, best, rng)
  except (sqlite3.Error, ValueError, TypeError):
    return unknown


def time_to_line(signal_m: float, v_ms: float | None) -> float:
  """Seconds to the mapped stop line at the current speed. Passed (<= 0 m) is 0, not moving is inf."""
  if signal_m <= 0.0:
    return 0.0
  if v_ms is None or not math.isfinite(v_ms) or v_ms <= 0.05:
    return math.inf
  return signal_m / v_ms


class CommitRule:
  """Point of no return for the red-light check, per mapped signal.

  Farther than COMMIT_S from the line the light is checked every tick. Once inside it:
    * nothing latched: stop checking, so a green that turns yellow or red this late is ignored
      (proceed through);
    * a lit red was found farther out (a stop is in progress): keep checking, normally.
  The latch clears when the signal is passed or lost, or a different signal becomes the nearest.
  No map signal (unknown or none) means no rule: the speed gate alone decides.
  """

  def __init__(self):
    self.latched = False
    self.last_m = math.inf

  def reset(self) -> None:
    self.latched = False
    self.last_m = math.inf

  def committed(self, res: MapResult, v_ms: float | None) -> bool:
    """True when this tick must not check: inside the point of no return with no stop in progress."""
    if res.state != MAP_SIGNAL_AHEAD:
      self.reset()
      return False
    m = res.signal_m
    if m > self.last_m + COMMIT_NEW_SIGNAL_M:
      self.latched = False                      # a farther signal is the nearest now: the old one is behind us
    if m <= 0.0 and self.latched:
      self.latched = False                      # passed the line: the stop (or the run through) is over
    self.last_m = m
    if self.latched:
      return False
    if v_ms is None or not math.isfinite(v_ms) or v_ms < COMMIT_MIN_MS:
      return False
    return time_to_line(m, v_ms) < COMMIT_S

  def note_red(self, red_in_path: bool, res: MapResult) -> None:
    """Call after a camera check. A red seen while checking was allowed starts a stop that continues."""
    if red_in_path and res.state == MAP_SIGNAL_AHEAD and res.signal_m > 0.0:
      self.latched = True


class SignalMap:
  """Opens the signal data read-only and re-checks the files every REOPEN_CHECK_S."""

  def __init__(self, paths_fn=None):
    self._paths_fn = paths_fn or _default_paths
    self._cons: dict[str, tuple[float, sqlite3.Connection | None]] = {}
    self._checked = -1e9

  def _refresh(self, now: float) -> None:
    if now - self._checked < REOPEN_CHECK_S:
      return
    self._checked = now
    try:
      paths = list(self._paths_fn())
    except Exception:
      paths = []
    keep = {}
    for path in paths:
      try:
        mtime = os.path.getmtime(path) if os.path.isfile(path) else 0.0
      except OSError:
        mtime = 0.0
      old = self._cons.get(path)
      if old is not None and old[0] == mtime:
        keep[path] = old
        continue
      if old is not None and old[1] is not None:
        try:
          old[1].close()
        except Exception:
          pass
      con = None
      if mtime > 0.0:
        try:
          con = sqlite3.connect(f"file:{path}?mode=ro", uri=True, check_same_thread=False, timeout=0.05)
          if not _signal_queries(con):
            con.close()
            con = None
        except sqlite3.Error:
          con = None
      keep[path] = (mtime, con)
    for path, (_, con) in self._cons.items():
      if path not in keep and con is not None:
        try:
          con.close()
        except Exception:
          pass
    self._cons = keep

  def lookup(self, now: float, lat: float, lon: float, bearing_deg: float | None, v_ms: float) -> MapResult:
    self._refresh(now)
    rng = map_range_m(v_ms)
    best = MapResult(MAP_UNKNOWN, -1.0, rng)
    for path, (_, con) in self._cons.items():
      if con is None:
        continue
      res = signals_ahead(con, lat, lon, bearing_deg, v_ms)
      if res.state != MAP_SIGNAL_AHEAD and os.path.basename(path) == LEARNED_FILE:
        continue   # learned signals never make their surroundings look covered
      if res.state == MAP_SIGNAL_AHEAD:
        return res
      if res.state == MAP_NONE:
        best = res
    return best


def _default_paths():
  from openpilot.selfdrive.mapd.db_paths import default_db_path, osm_dir
  from openpilot.selfdrive.redlightpathd import signal_layer
  # signal_layer: fetched + seed traffic_signals files (the map pack carries no signals).
  return [os.path.join(osm_dir(), OVERLAY_FILE), *signal_layer.layer_paths(osm_dir()), default_db_path()]


class Heading:
  """Last good GPS bearing and fix. Stopped at a red the bearing is kept, not trusted fresh."""

  def __init__(self):
    self.lat = float("nan")
    self.lon = float("nan")
    self.bearing: float | None = None
    self.fix_t = -1e9

  def update(self, t: float, lat, lon, bearing, speed, has_fix: bool) -> None:
    try:
      la, lo = float(lat), float(lon)
    except (TypeError, ValueError):
      return
    if not has_fix or not (math.isfinite(la) and math.isfinite(lo)) or (la == 0.0 and lo == 0.0):
      return
    self.lat, self.lon, self.fix_t = la, lo, t
    try:
      b, v = float(bearing), float(speed)
    except (TypeError, ValueError):
      return
    if math.isfinite(b) and math.isfinite(v) and v >= MIN_BEARING_SPEED:
      self.bearing = b % 360.0

  def fresh(self, t: float, max_age_s: float = 5.0) -> bool:
    return (t - self.fix_t) <= max_age_s


