"""Daylight check for tiered auto-confirm. Pure except gps_unix_ms (reads a SubMaster).

Auto-confirm (tier 1 and tier 2) only runs in daylight (Justin Dec 13 2026); dusk and night fall back to the
manual Yes/No prompt. speedsignd never sees a whole camera frame (only the sign crop, which is mostly sign
face), so it has no frame-brightness signal. The sun position is the signal that is already on the device:
controls/lib/lat_low_visibility.solar_position (about 1 degree) from the GPS fix and its GPS clock.

DAY_SUN_ELEV_MIN_DEG = 3: the sun must be at least 3 degrees above the horizon. That keeps roughly the first
and last 10-30 minutes of daylight manual (the offline night set starts at frame luminance < 65, which includes
dusk) and is far from civil twilight (-6 degrees). Without a GPS time, the answer is None (unknown) and
tiers.decide treats it as manual. The elevation is logged on every prompt (prompts.jsonl) so the threshold
can be checked against the real prompts.
"""
from __future__ import annotations

import math

DAY_SUN_ELEV_MIN_DEG = 3.0
GPS_TIME_MAX_AGE_S = 10.0     # a GPS clock older than this is "unknown", not "still day"
MIN_UNIX_MS = 1_000_000_000_000


def sun_elevation_deg(lat, lon, unix_ms) -> float | None:
  """Solar elevation in degrees at (lat, lon, GPS unix ms); None when any input is unusable."""
  try:
    la, lo, ts = float(lat), float(lon), int(unix_ms)
  except (TypeError, ValueError):
    return None
  if not (math.isfinite(la) and math.isfinite(lo)) or not (-90.0 <= la <= 90.0 and -180.0 <= lo <= 180.0):
    return None
  if (la == 0.0 and lo == 0.0) or ts < MIN_UNIX_MS:
    return None
  from openpilot.selfdrive.controls.lib.lat_low_visibility import solar_position
  elev, _ = solar_position(la, lo, ts / 1000.0)
  return float(elev) if math.isfinite(elev) else None


def is_daytime(elev: float | None, min_deg: float = DAY_SUN_ELEV_MIN_DEG) -> bool | None:
  """True / False from the solar elevation; None when it is unknown."""
  if elev is None:
    return None
  return float(elev) >= float(min_deg)


def gps_unix_ms(sm, now: float) -> int | None:
  """GPS clock (unix ms) of the newest gpsLocationExternal / gpsLocation fix, advanced by its age.
  None when there is no fix, no real GPS time, or the fix is older than GPS_TIME_MAX_AGE_S."""
  for sock in ("gpsLocationExternal", "gpsLocation"):
    try:
      if sm.recv_frame.get(sock, -1) <= 0:
        continue
      age = float(now) - float(sm.recv_time[sock])
      ts = int(sm[sock].unixTimestampMillis)
    except Exception:
      continue
    if 0.0 <= age <= GPS_TIME_MAX_AGE_S and ts >= MIN_UNIX_MS:
      return ts + int(age * 1000.0)
  return None
