from datetime import datetime, UTC
from types import SimpleNamespace as NS

from openpilot.selfdrive.nap.speed_sign_autoconfirm import daylight as D

LAT, LON = 45.3088, -95.5797      # Benson, MN


def ms(*t):
  return int(datetime(*t, tzinfo=UTC).timestamp() * 1000)


def test_noon_is_day_midnight_is_night_in_summer_and_winter():
  assert D.is_daytime(D.sun_elevation_deg(LAT, LON, ms(2026, 6, 15, 18, 0))) is True
  assert D.is_daytime(D.sun_elevation_deg(LAT, LON, ms(2026, 6, 16, 5, 0))) is False
  assert D.is_daytime(D.sun_elevation_deg(LAT, LON, ms(2026, 12, 13, 18, 0))) is True    # 12 pm CST, sun ~21 deg
  assert D.is_daytime(D.sun_elevation_deg(LAT, LON, ms(2026, 12, 13, 23, 30))) is False  # 5:30 pm CST, after sunset


def test_threshold_is_inclusive_and_dusk_is_manual():
  assert D.is_daytime(3.0) is True and D.is_daytime(2.99) is False and D.is_daytime(-5.0) is False
  assert D.is_daytime(None) is None
  # December evening: the sun passes 3 deg a bit before sunset, so dusk is manual
  els = [D.sun_elevation_deg(LAT, LON, ms(2026, 12, 13, 22, m)) for m in (0, 30)] + \
        [D.sun_elevation_deg(LAT, LON, ms(2026, 12, 13, 23, m)) for m in (0, 30)]
  assert els == sorted(els, reverse=True) and els[0] > 3.0 > els[-1]


def test_unusable_inputs_are_unknown():
  good = ms(2026, 6, 15, 18, 0)
  assert D.sun_elevation_deg(None, LON, good) is None
  assert D.sun_elevation_deg(LAT, LON, None) is None
  assert D.sun_elevation_deg(LAT, LON, 0) is None                 # no GPS clock yet
  assert D.sun_elevation_deg(0.0, 0.0, good) is None              # no fix
  assert D.sun_elevation_deg(91.0, LON, good) is None
  assert D.sun_elevation_deg(float("nan"), LON, good) is None


class _SM:
  def __init__(self, sock, frame, recv, ts):
    self.recv_frame, self.recv_time, self._m = {sock: frame}, {sock: recv}, {sock: NS(unixTimestampMillis=ts)}

  def __getitem__(self, k):
    return self._m[k]


def test_gps_unix_ms_advances_by_age_and_rejects_stale_or_missing():
  ts = ms(2026, 6, 15, 18, 0)
  assert D.gps_unix_ms(_SM("gpsLocationExternal", 5, 100.0, ts), 102.0) == ts + 2000
  assert D.gps_unix_ms(_SM("gpsLocation", 5, 100.0, ts), 102.0) == ts + 2000      # fallback socket
  assert D.gps_unix_ms(_SM("gpsLocationExternal", 5, 100.0, ts), 111.0) is None   # 11 s old
  assert D.gps_unix_ms(_SM("gpsLocationExternal", 0, 100.0, ts), 101.0) is None   # never received
  assert D.gps_unix_ms(_SM("gpsLocationExternal", 5, 100.0, 0), 101.0) is None    # no GPS clock
  assert D.gps_unix_ms(None, 101.0) is None
