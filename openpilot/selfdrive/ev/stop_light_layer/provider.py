"""Mapped stop-sign and traffic-signal provider backed by SharedMapReader.

Reads schema v6 tiled stops and traffic signals from speed_limits.sqlite,
falling back automatically to bundled stops_*.bin when on schema <= 5.
"""
from __future__ import annotations

from dataclasses import dataclass

from openpilot.selfdrive.ev.map_bundle import KIND_SIGNAL, KIND_STOP, ControlHit, SharedMapReader
from openpilot.selfdrive.ev.map_personal import PersonalMapStore, UnifiedMapReader

SIGNAL_LOOKAHEAD_MIN_M = 80.0
SIGNAL_LOOKAHEAD_MAX_M = 200.0
SIGNAL_LOOKAHEAD_S = 8.0
SIGNAL_MAX_BEARING_DEG = 40.0
SIGNAL_MAX_LAT_M = 25.0


def signal_lookahead_m(speed_ms: float) -> float:
  v = max(0.0, float(speed_ms))
  return min(SIGNAL_LOOKAHEAD_MAX_M, max(SIGNAL_LOOKAHEAD_MIN_M, v * SIGNAL_LOOKAHEAD_S))


@dataclass(frozen=True)
class MappedControlAhead:
  stop: ControlHit | None = None
  signal: ControlHit | None = None


class StopLightMapProvider:
  """Thin adapter over SharedMapReader for stopmapd."""

  def __init__(
    self,
    reader: SharedMapReader | None = None,
    db_path: str | None = None,
    personal_store: PersonalMapStore | None = None,
  ) -> None:
    self.reader = reader if reader is not None else SharedMapReader(db_path)
    self.unified = UnifiedMapReader(self.reader, personal_store) if personal_store is not None else None

  @property
  def has_tiled_controls(self) -> bool:
    return self.reader.has_tiled_controls

  def query(
    self,
    lat: float,
    lon: float,
    bearing_deg: float,
    speed_ms: float = 0.0,
    *,
    stop_max_dist_m: float = 600.0,
  ) -> MappedControlAhead:
    if self.unified is not None:
      stops = self.unified.controls_ahead(lat, lon, bearing_deg, kind=KIND_STOP, max_dist_m=stop_max_dist_m)
      signals = self.unified.controls_ahead(
        lat, lon, bearing_deg, kind=KIND_SIGNAL,
        max_dist_m=signal_lookahead_m(speed_ms),
        max_bearing_deg=SIGNAL_MAX_BEARING_DEG,
        max_lat_m=SIGNAL_MAX_LAT_M,
      )
    else:
      stops = self.reader.stops_ahead(lat, lon, bearing_deg, max_dist_m=stop_max_dist_m)
      signals = self.reader.signals_ahead(
        lat, lon, bearing_deg,
        max_dist_m=signal_lookahead_m(speed_ms),
        max_bearing_deg=SIGNAL_MAX_BEARING_DEG,
        max_lat_m=SIGNAL_MAX_LAT_M,
      )
    return MappedControlAhead(
      stop=stops[0] if stops else None,
      signal=signals[0] if signals else None,
    )

  def close(self) -> None:
    if self.unified is not None:
      self.unified.close()
    else:
      self.reader.close()
