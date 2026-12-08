"""Release a stationary radar track that the camera sees straight through. See package docstring."""
from __future__ import annotations

from typing import Any

PARAM_ENABLED = "NAPRadarVisionSplit"  # BOOL, default On

MIN_VISION_PROB = 0.7      # camera must be confident about its lead
MIN_GAP_M = 12.0           # camera lead at least this far beyond the radar track
MAX_TRACK_SPEED_MS = 2.0   # "stationary": absolute ground speed of the track
MIN_SPEED_DIFF_MS = 3.0    # camera lead faster than the track by at least this
MAX_VISION_LAT_M = 1.5     # camera lead roughly in our path
MIN_V_EGO_MS = 3.0         # below this the standstill / low-speed stop logic owns it
MAX_VISION_D_M = 200.0
PERSIST_S = 0.5            # disagreement must hold this long before release
CLEAR_S = 1.0              # and be gone this long before the track may come back
RADAR_TO_CAMERA = 1.52     # same offset radard uses for the camera lead distance


def read_enabled() -> bool:
  try:
    from openpilot.common.params import Params
    return bool(Params().get_bool(PARAM_ENABLED))
  except Exception:
    # Key not built into this params lib (tests / old build): default On.
    return True


def _disagrees(track: Any, lead: Any, v_ego: float) -> bool:
  """The camera lead is a different, farther, faster object than this stationary track."""
  try:
    if float(v_ego) < MIN_V_EGO_MS or float(lead.prob) < MIN_VISION_PROB:
      return False
    v_track = float(v_ego) + float(track.vRel)
    if abs(v_track) > MAX_TRACK_SPEED_MS:
      return False
    x = float(lead.x[0]) - RADAR_TO_CAMERA
    if not float(track.dRel) + MIN_GAP_M <= x <= MAX_VISION_D_M:
      return False
    if abs(float(lead.y[0])) > MAX_VISION_LAT_M:
      return False
    return float(lead.v[0]) - v_track >= MIN_SPEED_DIFF_MS
  except (AttributeError, IndexError, TypeError, ValueError):
    return False


class RadarVisionSplit:
  """Per-lead-one state. ``filter`` once per radard model frame, before association."""

  def __init__(self, enabled: bool | None = None):
    self.enabled = read_enabled() if enabled is None else bool(enabled)
    self.blocked_id: int | None = None
    self._since: float | None = None   # disagreement start (incumbent, not yet blocked)
    self._clear_since: float | None = None  # disagreement gone since (blocked)

  def reset(self) -> None:
    self.blocked_id = None
    self._since = None
    self._clear_since = None

  def filter(self, t: float, tracks: dict[int, Any], incumbent_id: int | None, lead: Any,
             v_ego: float, ready: bool = True) -> dict[int, Any]:
    """Tracks with a released stationary track removed. Same dict when nothing is released."""
    if not self.enabled or not ready or lead is None:
      self.reset()
      return tracks
    if self.blocked_id is not None:
      tr = tracks.get(self.blocked_id)
      if tr is None:
        self.reset()
        return tracks
      if _disagrees(tr, lead, v_ego):
        self._clear_since = None
      else:
        if self._clear_since is None:
          self._clear_since = float(t)
        if float(t) - self._clear_since >= CLEAR_S - 1e-6:
          self.reset()
          return tracks
      return {k: v for k, v in tracks.items() if k != self.blocked_id}

    tr = tracks.get(incumbent_id) if incumbent_id is not None else None
    if tr is not None and _disagrees(tr, lead, v_ego):
      if self._since is None:
        self._since = float(t)
      if float(t) - self._since >= PERSIST_S - 1e-6:
        self.blocked_id = incumbent_id
        self._since = None
        self._clear_since = None
        return {k: v for k, v in tracks.items() if k != incumbent_id}
    else:
      self._since = None
    return tracks
