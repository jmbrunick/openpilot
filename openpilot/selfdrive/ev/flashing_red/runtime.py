"""stoplightd side: scan the road camera for a flashing red while slowing / stopped.

The one hook in stoplightd calls FlashingRedWatcher.step(). It reads the road
camera only below WATCH_SPEED (and in Drive), runs the existing lamp finder,
feeds the flashing detector, and publishes EVFlashingRedState for card and the
planner. On the rising edge of a confirmation it saves a pending stop through
note_confirmed_flashing_red when a GPS fix is known.
"""
from __future__ import annotations

from openpilot.common.constants import CV
from openpilot.selfdrive.ev.flashing_red.detect import FlashingRedDetector, LampObs
from openpilot.selfdrive.ev.flashing_red import departure as dep

WATCH_SPEED = 30.0 * CV.MPH_TO_MS
SCAN_HZ = 10.0
PUBLISH_EVERY_S = 0.5


class FlashingRedWatcher:
  def __init__(self, params):
    self.params = params
    self.det = FlashingRedDetector()
    self.last_pub = -1e9
    self.last_state = None
    self.was_confirmed = False
    self.saved = False
    self.enabled = True
    self.next_param = 0.0
    self.gps = None
    self._gps_socks = None
    self._next_gps = 0.0

  def refresh_gps(self, now: float) -> None:
    """Latest plausible GPS fix (external GNSS first), read at most once a second."""
    if now < self._next_gps:
      return
    self._next_gps = now + 1.0
    try:
      import math
      import openpilot.cereal.messaging as messaging
      if self._gps_socks is None:
        self._gps_socks = {n: messaging.sub_sock(n, conflate=True) for n in ("gpsLocationExternal", "gpsLocation")}
      for name, sock in self._gps_socks.items():
        msg = messaging.recv_one_or_none(sock)
        if msg is None:
          continue
        g = getattr(msg, name)
        lat, lon = float(g.latitude), float(g.longitude)
        if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0) or (abs(lat) < 1e-6 and abs(lon) < 1e-6):
          continue
        bearing = float(g.bearingDeg)
        if math.isnan(bearing) or bearing < 0.0:
          bearing = 0.0
        self.gps = (lat, lon, bearing)
        return
    except Exception:
      pass

  def wants_frame(self, now: float, speed, drive: bool) -> bool:
    if now >= self.next_param:
      self.enabled = dep.enabled(self.params)
      self.next_param = now + 2.0
    if not self.enabled or not drive or speed is None:
      return False
    return float(speed) <= WATCH_SPEED

  def observe(self, now: float, frame) -> bool:
    """frame: ((y_half, u, v), width) or None."""
    if frame is None:
      return self.det.confirmed
    from openpilot.selfdrive.stoplightd.detect import find_lamps
    from openpilot.selfdrive.nap_stopverify import lights as L
    (y_half, u, v), width = frame
    if width and width > 0:
      self.det.frame_width = float(width)
    try:
      lamps = find_lamps(y_half, u, v)
      ambers = L.find_ambers(y_half, u, v, 0.0, 0.56)
    except Exception:
      return self.det.confirmed
    reds = [LampObs(float(lp.x), float(lp.y), float(lp.size)) for lp in lamps if lp.color == "red"]
    other = any(lp.color == "green" for lp in lamps) or len(ambers) > 0
    confirmed = self.det.update(now, reds, other)
    if confirmed and not self.was_confirmed and not self.saved and self.gps is not None:
      try:
        lat, lon, heading = self.gps
        self.saved = dep.note_confirmed_flashing_red(lat, lon, heading) is not None
      except Exception:
        pass
    if not confirmed and self.was_confirmed:
      self.saved = False
    self.was_confirmed = confirmed
    return confirmed

  def publish(self, now: float, confirmed: bool) -> None:
    if confirmed != self.last_state or now - self.last_pub >= PUBLISH_EVERY_S:
      dep.publish_flashing(self.params, confirmed, now)
      self.last_state = confirmed
      self.last_pub = now

  def idle(self, now: float) -> None:
    if self.det.tracks or self.det.confirmed:
      self.det.reset()
    self.was_confirmed = False
    self.publish(now, False)
