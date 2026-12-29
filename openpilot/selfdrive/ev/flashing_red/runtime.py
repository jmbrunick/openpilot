"""stoplightd side: scan the road camera for a flashing red while slowing / stopped.

The one hook in stoplightd calls FlashingRedWatcher.step(). It reads the road
camera only below WATCH_SPEED (and in Drive), runs the existing lamp finder,
feeds the flashing detector, and publishes EVFlashingRedState for card and the
planner. On the rising edge of a confirmation it saves a pending stop through
note_confirmed_flashing_red when a GPS fix is known.
"""
from __future__ import annotations

from openpilot.common.constants import CV
from openpilot.selfdrive.ev.flashing_red.detect import FlashingRedDetector, FlashingYellowDetector, LampObs
from openpilot.selfdrive.ev.flashing_red import departure as dep

WATCH_SPEED = 30.0 * CV.MPH_TO_MS
SCAN_HZ = 10.0
YELLOW_HIGH_SPEED_HZ = 5.0   # above 30 mph only watch for flashing yellow
PUBLISH_EVERY_S = 0.5


class FlashingRedWatcher:
  def __init__(self, params):
    self.params = params
    self.det = FlashingRedDetector()
    self.yellow = FlashingYellowDetector()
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
    self._observe_yellow(now, ambers, y_half)
    confirmed = self.det.update(now, reds, other)
    if confirmed and not self.was_confirmed and not self.saved and self.gps is not None:
      try:
        from openpilot.selfdrive.ev.flashing_red.placement import estimate_distance, place_light
        lat, lon, heading = self.gps
        distance, _source = estimate_distance(self.params, self.det)
        light_lat, light_lon = place_light(lat, lon, heading, distance)
        self.saved = dep.note_confirmed_flashing_red(light_lat, light_lon, heading) is not None
      except Exception:
        pass
    if not confirmed and self.was_confirmed:
      self.saved = False
    self.was_confirmed = confirmed
    return confirmed

  def _observe_yellow(self, now: float, ambers, y_half) -> None:
    try:
      from openpilot.selfdrive.nap_stopverify.lights import amber_ok
      from openpilot.selfdrive.stoplightd.tracker import REF_WIDTH
      width = float(self.det.frame_width)
      self.yellow.frame_width = width
      scale = width / REF_WIDTH
      height = float(y_half.shape[0] * 2)
      yellows = [LampObs(float(lp.x), float(lp.y), float(lp.size))
                 for lp in ambers if amber_ok(lp, scale, height)]
      self.yellow.update(now, yellows)
    except Exception:
      self.yellow.reset()

  def wants_high_speed_yellow(self, speed, drive: bool) -> bool:
    # Call after wants_frame(), which refreshes the toggle.
    return bool(self.enabled and drive and speed is not None and float(speed) > WATCH_SPEED)

  def observe_high_speed(self, now: float, frame) -> None:
    if frame is None:
      return
    try:
      from openpilot.selfdrive.nap_stopverify import lights as L
      (y_half, u, v), width = frame
      if width and width > 0:
        self.det.frame_width = float(width)
      self._observe_yellow(now, L.find_ambers(y_half, u, v, 0.0, 0.56), y_half)
    except Exception:
      self.yellow.reset()

  def publish(self, now: float, confirmed: bool) -> None:
    yellow = bool(self.yellow.confirmed and not confirmed)
    state = (confirmed, yellow)
    if state != self.last_state or now - self.last_pub >= PUBLISH_EVERY_S:
      dep.publish_flashing(self.params, confirmed, now, yellow)
      self.last_state = state
      self.last_pub = now

  def idle(self, now: float) -> None:
    if self.det.tracks or self.det.confirmed:
      self.det.reset()
    if self.yellow.tracks or self.yellow.confirmed:
      self.yellow.reset()
    self.was_confirmed = False
    self.publish(now, False)
