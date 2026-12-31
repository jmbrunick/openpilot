"""Early radar lead: a fast-closing in-path or near-path radar track the camera
has not matched yet.

Oct 23 17:28 US 212: radar saw the slow car from 155 m closing ~9 m/s, but
the camera lead read ~58 mph against a real ~36 mph, so the association
velocity gate refused the track until ~55 m and the car then sat on the
regen floor.

Dec 29 2026: extended to the radar's full usable range (no artificial distance
or TTC cutoff) and to all non-oncoming fast-closing targets (including stopped
vehicles at >= 15 mph / 6.7 m/s closing, and moving targets at >= 4.0 m/s
closing). Gated by track stability (continuous measured persistence, genuine
range closure, and lateral stability) and path corridor (in-path or near-path).
Uncorroborated radar-only braking is continuously weighted by path alignment
and vision corroboration inside unified_lead.py so overhead signs, bridges,
and roadside objects never trigger hard braking.
"""
from typing import Any
from collections.abc import Sequence

from openpilot.selfdrive.controls.lib.crossing_vehicle import CROSS_VY_MS
from openpilot.selfdrive.controls.lib.radar_path_gate import path_lateral_m, track_is_oncoming

EARLY_MIN_V_EGO_MS = 15.0
EARLY_MIN_D_M = 40.0
EARLY_STATIONARY_MIN_D_M = 65.0  # new stationary acquisitions must be beyond clear vision range
EARLY_MIN_V_TRACK_MS = 6.0  # moving-with-us threshold for the lower (-4 m/s) close gate
EARLY_MIN_CLOSE_MS = 4.0    # moving targets inside the tight corridor
EARLY_FAST_CLOSE_MS = 6.7   # ~15 mph: any non-oncoming target (including stopped)
EARLY_PATH_HALF_WIDTH_M = 1.2
EARLY_NEAR_PATH_HALF_WIDTH_M = 2.0
EARLY_PERSIST_S = 1.5
EARLY_STABLE_MIN_CLOSE_M = 2.0  # must close at least this much over persistence (rejects frozen ghosts)
EARLY_MAX_LAT_JUMP_M = 1.5      # single-step lateral jump resets persistence
# Camera-disagree match: vision must be far and agree in d / lateral.
EARLY_VISION_MIN_D_M = 50.0
EARLY_VISION_D_GATE_M = 12.0
EARLY_VISION_LAT_GATE_M = 2.0
EARLY_VISION_MIN_DV_MS = 3.0  # radar slower than vision by at least this
# Once taken, the track is held on looser gates so the lead does not drop
# the moment the close is speed-matched.
EARLY_HOLD_MIN_D_M = 15.0
EARLY_HOLD_HALF_WIDTH_M = 2.0


def early_track_gates(track: Any, v_ego: float, path_x: Sequence[float] | None,
                      path_y: Sequence[float] | None, held: bool = False) -> bool:
  """Instantaneous gates for one radar track (no persistence). `held` is
  the looser keep gate for the track already taken."""
  try:
    d = float(track.dRel)
    v_rel = float(track.vRel)
    measured = bool(track.measured)
  except (AttributeError, TypeError, ValueError):
    return False
  if not measured or float(v_ego) < EARLY_MIN_V_EGO_MS:
    return False
  min_d = EARLY_HOLD_MIN_D_M if held else EARLY_MIN_D_M
  if d < min_d:
    return False
  if track_is_oncoming(track, v_ego):
    return False
  if path_x is None or path_y is None or len(path_x) == 0:
    return False  # no path, no early lead
  lat = path_lateral_m(track, path_x, path_y)
  if lat is None:
    return False
  abs_lat = abs(lat)
  if held:
    return abs_lat <= EARLY_HOLD_HALF_WIDTH_M

  v_track = float(v_ego) + v_rel
  fast_close = v_rel <= -EARLY_FAST_CLOSE_MS
  if fast_close:
    crossing = False
    try:
      crossing = abs(float(getattr(track, "vLat", 0.0) or 0.0)) >= CROSS_VY_MS
    except (TypeError, ValueError):
      crossing = False
    if v_track < EARLY_MIN_V_TRACK_MS and not crossing:
      return d >= EARLY_STATIONARY_MIN_D_M and abs_lat <= EARLY_PATH_HALF_WIDTH_M
    return abs_lat <= EARLY_NEAR_PATH_HALF_WIDTH_M
  if v_track >= EARLY_MIN_V_TRACK_MS and v_rel <= -EARLY_MIN_CLOSE_MS:
    return abs_lat <= EARLY_PATH_HALF_WIDTH_M
  return False


class EarlyRadarLead:
  """Per-track persistence and stability of the early gates."""

  def __init__(self):
    self._since: dict[int, float] = {}
    self._d_start: dict[int, float] = {}
    self._last_lat: dict[int, float] = {}
    self.held_id: int | None = None

  def update(self, t: float, tracks: dict[int, Any], v_ego: float,
             path_x: Sequence[float] | None, path_y: Sequence[float] | None) -> list[Any]:
    """Tracks that have held every gate stably for EARLY_PERSIST_S, nearest first.
    A held track that still passes the keep gate comes first."""
    ok = []
    since: dict[int, float] = {}
    d_start: dict[int, float] = {}
    last_lat: dict[int, float] = {}
    held = None
    now = float(t)
    for tid, tr in tracks.items():
      lat = path_lateral_m(tr, path_x, path_y) if (path_x is not None and path_y is not None and len(path_x) > 0) else None
      if tid == self.held_id and early_track_gates(tr, v_ego, path_x, path_y, held=True):
        held = tr
        since[tid] = self._since.get(tid, now)
        d_start[tid] = self._d_start.get(tid, float(tr.dRel))
        if lat is not None:
          last_lat[tid] = float(lat)
        continue
      if early_track_gates(tr, v_ego, path_x, path_y) and lat is not None:
        lat_f = float(lat)
        d_f = float(tr.dRel)
        prev_lat = self._last_lat.get(tid)
        if tid in self._since and prev_lat is not None and abs(lat_f - prev_lat) <= EARLY_MAX_LAT_JUMP_M:
          since[tid] = self._since[tid]
          d_start[tid] = self._d_start[tid]
        else:
          since[tid] = now
          d_start[tid] = d_f
        last_lat[tid] = lat_f
        if now - since[tid] >= EARLY_PERSIST_S - 1e-6 and (d_start[tid] - d_f) >= EARLY_STABLE_MIN_CLOSE_M:
          ok.append(tr)
    self._since = since
    self._d_start = d_start
    self._last_lat = last_lat
    if held is None:
      self.held_id = None
    ok.sort(key=lambda tr: float(tr.dRel))
    return ([held] if held is not None else []) + ok

  def hold(self, track_id: int | None) -> None:
    """The association took this track (None: it took something else)."""
    self.held_id = track_id

  def reset(self) -> None:
    self._since = {}
    self._d_start = {}
    self._last_lat = {}
    self.held_id = None


def vision_disagree_match(early: list[Any], v_ego: float, vision_d: float, vision_y: float,
                          vision_v: float, vision_prob: float) -> Any | None:
  """A qualified track that is the far vision lead except for its speed,
  and slower than vision says. None otherwise."""
  if vision_prob <= 0.5 or vision_d < EARLY_VISION_MIN_D_M:
    return None
  for tr in early:
    if abs(float(tr.dRel) - vision_d) > EARLY_VISION_D_GATE_M:
      continue
    if abs(float(tr.yRel) - vision_y) > EARLY_VISION_LAT_GATE_M:
      continue
    if float(v_ego) + float(tr.vRel) <= vision_v - EARLY_VISION_MIN_DV_MS:
      return tr
  return None
