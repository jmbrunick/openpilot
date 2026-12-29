"""Tesla-learned limits: remember where the Tesla base map disagrees with OSM.

Gated by EVTeslaLimitPrimary (default on). Tesla gives only the limit where
the car is now, so on its own it cannot drive the early slowdown. This file
records, per OSM way section, the debounced Tesla base limit (0x238 mux 3)
wherever it disagrees with raw OSM, so a later drive can look ahead with it.

Section = BIN_M of a way, keyed (way_id, int(s / BIN_M)) where s is meters
along the digitized way. Direction-agnostic (the Tesla base map has one value
per road section in this car's data); a pass the other way that sees a
different value simply resets the row, so a truly directional spot never
becomes active.

Per pass, every mapd tick inside one section counts the live debounced Tesla
value (never the held / MPP value). Leaving the section commits it when it saw
>= MIN_TICKS samples and one value has >= MAJORITY of them (so the ~40 m
where Tesla flips ahead of a sign does not split a section):
  * Tesla != OSM, no row          -> new row, 1 pass, inactive
  * Tesla != OSM, same value      -> +1 pass if another drive or > PASS_GAP_S
                                     since the row was last seen; ACTIVE at 2
  * Tesla != OSM, different value -> row replaced (1 pass, inactive)
  * Tesla == OSM                  -> row retired (deleted)
Active rows are used by mapd: current limit = confirmed sign > active
learned > live Tesla > OSM; lookahead (nextSpeedLimit) = confirmed sign > active
learned > OSM. They are never sign confirmations and never reach
auto-confirm (that compares a read with raw OSM and the live Tesla value).

File: /data/media/0/nap/tesla_learned_limits.json, separate from
map_speed_overrides.json. Compact rows, MAX_ROWS cap (oldest last-seen
pruned), ~63 B per row (10-digit way ids and unix times) so the cap is
~0.63 MB. Atomic write (tmp + rename),
at most every SAVE_PERIOD_S and only when something changed (a promotion
saves at once).
"""
from __future__ import annotations

import collections

from openpilot.selfdrive.ev.map_backup import durable_load_json, durable_write_json, load_latest_snapshot_file, log_trim
from openpilot.selfdrive.nap import speed_units
import os

FILENAME = "tesla_learned_limits.json"
BIN_M = 100.0
MAX_ROWS = 10000
PRUNE_TO = 9000
MIN_PASSES = 2
PASS_GAP_S = 1800.0      # same drive, > 30 min apart = another pass
MIN_TICKS = 2            # mapd 2 Hz: a section needs >= 1 s of live Tesla samples
MAJORITY = 0.7
MIN_SPEED_MS = 4.5       # ~10 mph; parked / crawling samples are skipped
SAVE_PERIOD_S = 60.0
MPH_TO_MS = 0.44704
VERSION = 1

# row: [way_id, bin, mph, osm_mph, passes, first_wall, last_wall, drive, active, drives]
W, B, MPH, OSM, N, FIRST, LAST, DRIVE, ACTIVE, DRIVES = range(10)
UNIT = 10   # optional 11th item: 1 = mph column holds km/h (rows learned while IsMetric)
POS = 11    # optional 12th item: position, heading and section boundaries (tesla_learned_anchor.py)


def learned_path() -> str:
  env = os.environ.get("EV_TESLA_LEARNED") or os.environ.get("NAP_TESLA_LEARNED")
  if env:
    return env
  from openpilot.selfdrive.ev.settings_backup import ev_data_dir, migrate_nap_map_data
  migrate_nap_map_data()
  return os.path.join(ev_data_dir(), FILENAME)


def bin_of(s: float) -> int:
  return max(0, int(float(s) // BIN_M))


class TeslaLearned:
  def __init__(self, path: str | None = None, drive: int | str = 0) -> None:
    self.path = path or learned_path()
    self.drive = drive   # mapd start unix time (int); any equality-comparable id works
    self.rows: dict[tuple[int, int], list] = {}
    self.dirty = False
    self._save_t: float | None = None
    self._cur: tuple[int, int] | None = None
    self._counts: collections.Counter = collections.Counter()
    self._osm = 0
    self._cur_wall = 0.0
    self.loaded = False
    self.n_active = 0
    self._corrupt_unrecoverable = False
    self.anchors = None
    self._positions: list = []

  def bind_map(self, db) -> None:
    """Backfill old rows from the loaded map and re-anchor rows whose road changed."""
    if self.anchors is None:
      from openpilot.selfdrive.mapd.tesla_learned_anchor import LearnedAnchors
      self.anchors = LearnedAnchors(self)
    self.anchors.bind(db)

  # ---- persistence ----
  def load(self, db=None) -> None:
    self.loaded = True
    d, source = durable_load_json(
      self.path,
      validator=lambda x: isinstance(x, dict) and isinstance(x.get("rows", []), list),
      snapshot_loader=lambda: load_latest_snapshot_file(FILENAME, ev_dir=os.path.dirname(self.path) or None),
    )
    if source == "corrupt":
      self._corrupt_unrecoverable = True
      return
    self._corrupt_unrecoverable = False
    if d is None:
      if db is not None:
        self.bind_map(db)
      return
    rows = d.get("rows", [])
    out = {}
    for r in rows:
      try:
        unit = int(r[UNIT]) if len(r) > UNIT else 0
        extra = r[POS] if len(r) > POS else None
        r = [int(r[W]), int(r[B]), int(r[MPH]), int(r[OSM]), int(r[N]), int(r[FIRST]), int(r[LAST]),
             r[DRIVE], int(r[ACTIVE]), int(r[DRIVES])]
        if unit == 1:
          r.append(1)
        if extra is not None:
          from openpilot.selfdrive.mapd.tesla_learned_anchor import UNAVAILABLE, set_position, valid_position
          if valid_position(extra) or extra == UNAVAILABLE:
            set_position(r, list(extra) if isinstance(extra, (list, tuple)) else extra)
      except (TypeError, ValueError, IndexError):
        continue
      kph_row = len(r) > UNIT and int(r[UNIT]) == 1   # learned in km/h (IsMetric)
      if (5 <= r[MPH] <= 150) if kph_row else (5 <= r[MPH] <= 85):
        out[(r[W], r[B])] = r
    self.rows = out
    self._recount()
    self.anchors = None
    if db is not None:
      self.bind_map(db)
    try:
      from openpilot.selfdrive.ev.map_personal.sync import mirror_learned
      mirror_learned(self.path)
    except Exception:
      pass

  def save(self, mono: float, force: bool = False) -> bool:
    if not self.dirty:
      return False
    if self._corrupt_unrecoverable and not self.rows:
      return False
    if not force and self._save_t is not None and mono - self._save_t < SAVE_PERIOD_S:
      return False
    self._save_t = mono
    payload = {"v": VERSION, "bin_m": BIN_M, "rows": list(self.rows.values())}
    if durable_write_json(self.path, payload, compact=True):
      self._corrupt_unrecoverable = False
      self.dirty = False
      try:
        from openpilot.selfdrive.ev.map_personal.sync import mirror_learned
        mirror_learned(self.path)
      except Exception:
        pass
      return True
    return False

  # ---- lookups ----
  def limit_ms(self, way_id: int, s: float | None) -> float | None:
    """Active learned limit at s along way_id (m/s), else None."""
    if s is None or not self.rows:
      return None
    if self.anchors is not None and self.anchors.displaced:
      k = self.anchors.choose(int(way_id), float(s), active_only=True)
      r = self.rows.get(k) if k is not None else None
    else:
      r = self.rows.get((int(way_id), bin_of(s)))
    if r is None or not r[ACTIVE]:
      return None
    if len(r) > UNIT and int(r[UNIT]) == 1:
      return r[MPH] * speed_units.KPH_TO_MS
    return r[MPH] * MPH_TO_MS

  def has_active(self) -> bool:
    return self.n_active > 0

  def _recount(self) -> None:
    self.n_active = sum(1 for r in self.rows.values() if r[ACTIVE])

  # ---- learning ----
  def observe(self, way_id: int | None, s: float | None, tesla_mph: int, osm_mph: int, speed_ms: float,
              wall: float, metric: bool = False, position=None) -> list | None:
    """One mapd tick. tesla_mph = live debounced base (0 when not valid).
    Returns a row that just became ACTIVE (for a review note), else None."""
    raw_key = (int(way_id), bin_of(s)) if way_id and s is not None else None
    key = raw_key
    collision = False
    if raw_key is not None and self.anchors is not None and self.anchors.displaced:
      mapped = self.anchors.choose(int(way_id), float(s))
      if mapped is not None:
        key = mapped
      elif raw_key in self.anchors.displaced:
        collision = True
    promoted = None
    self._metric = bool(metric)   # tesla_mph / osm_mph are km/h in km/h mode
    if key != self._cur or collision != getattr(self, "_cur_collision", False):
      promoted = self._commit()
      self._cur, self._counts = key, collections.Counter()
      self._cur_collision = collision
      self._positions = []
    if key is not None and tesla_mph > 0 and osm_mph > 0 and speed_ms >= MIN_SPEED_MS:
      self._counts[int(tesla_mph)] += 1
      self._osm, self._cur_wall = int(osm_mph), float(wall)
      if position is not None:
        self._positions.append((int(tesla_mph), position, int(way_id), float(s)))
    return promoted

  def flush(self) -> list | None:
    """Commit the open section (end of drive / tests)."""
    p = self._commit()
    self._cur, self._counts = None, collections.Counter()
    self._positions = []
    return p

  def _commit(self) -> list | None:
    if self._cur is None or not self._counts:
      return None
    total = sum(self._counts.values())
    v, c = self._counts.most_common(1)[0]
    if total < MIN_TICKS or c < MAJORITY * total:
      return None
    meta = None
    samples = [p for p in self._positions if p[0] == v]
    if samples:
      from openpilot.selfdrive.mapd.tesla_learned_anchor import make_position
      sample = min(samples, key=lambda p: abs((p[3] - bin_of(p[3]) * BIN_M) - BIN_M / 2.0))
      _, pos, way_id, s = sample
      lat, lon, bearing = pos
      db = self.anchors.db if self.anchors is not None else None
      meta = make_position(db, way_id, s, lat, lon, bearing)
    collision = getattr(self, "_cur_collision", False)
    if collision:
      return self._commit_section(self._cur, v, self._osm, self._cur_wall, metric=getattr(self, "_metric", False),
                                  position=meta, collision=True)
    if meta is not None:
      return self.commit_section(self._cur, v, self._osm, self._cur_wall, metric=getattr(self, "_metric", False),
                                 position=meta)
    return self.commit_section(self._cur, v, self._osm, self._cur_wall, metric=getattr(self, "_metric", False))

  def _anchor_update(self, key) -> None:
    if self.anchors is not None:
      self.anchors.update(key)

  def commit_section(self, key: tuple[int, int], mph: int, osm_mph: int, wall: float,
                     metric: bool = False, position=None) -> list | None:
    return self._commit_section(key, mph, osm_mph, wall, metric=metric, position=position)

  def _commit_section(self, key: tuple[int, int], mph: int, osm_mph: int, wall: float,
                      metric: bool = False, position=None, collision: bool = False) -> list | None:
    from openpilot.selfdrive.mapd.tesla_learned_anchor import position as saved_position, set_position
    r = self.rows.get(key)
    displaced = self.anchors is not None and key in self.anchors.displaced
    # The key belongs to a row that moved elsewhere: free it before learning a different section here.
    if collision and r is not None:
      if mph == osm_mph:
        return None
      if r is not None and not self.anchors.free_key(key):
        return None    # never overwrite a stored learned row that could not be moved
      r = None
      displaced = False

    previous_position = saved_position(r)
    keep_position = previous_position if displaced and previous_position is not None else None
    unit_changed = False
    if r is not None and (len(r) > UNIT and int(r[UNIT]) == 1) != bool(metric):
      del self.rows[key]          # learned in the other units: start over in the current ones
      self.rows_changed_units = True
      self._anchor_update(key)
      unit_changed = True
      r = None
    if mph == osm_mph:
      if r is not None:
        del self.rows[key]        # Tesla agrees with OSM again: retire
        self._anchor_update(key)
        self.dirty = True
        self._recount()
      return None
    if r is None or r[MPH] != mph:
      self.rows[key] = [key[0], key[1], int(mph), int(osm_mph), 1, int(wall), int(wall), self.drive, 0, 1]
      if metric:
        self.rows[key].append(1)
      new_position = keep_position if keep_position is not None else position
      if new_position is not None:
        set_position(self.rows[key], list(new_position))
      self.dirty = True
      self._cap()
      self._recount()
      if position is not None or new_position is not None or unit_changed or (self.anchors is not None and key in self.anchors.displaced):
        self._anchor_update(key)
      return None
    if saved_position(r) is None and position is not None:
      set_position(r, list(position))
      self._anchor_update(key)
    new_drive = r[DRIVE] != self.drive
    if new_drive or wall - r[LAST] > PASS_GAP_S:
      r[N] += 1
      if new_drive:
        r[DRIVES] += 1
    r[DRIVE], r[LAST], r[OSM] = self.drive, int(wall), int(osm_mph)
    self.dirty = True
    if not r[ACTIVE] and r[N] >= MIN_PASSES:
      r[ACTIVE] = 1
      self.n_active += 1
      self._save_t = None   # save soon: a promotion should survive a crash
      return r
    return None

  def _cap(self) -> None:
    if len(self.rows) <= MAX_ROWS:
      return
    dropped = len(self.rows) - PRUNE_TO
    keep = sorted(self.rows.items(), key=lambda kv: kv[1][LAST], reverse=True)[:PRUNE_TO]
    self.rows = dict(keep)
    log_trim("tesla_learned", dropped, len(self.rows), MAX_ROWS)
