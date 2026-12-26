"""Pre-AP co-op braking (Endless Voyage NAP module).

Ported from debyltech/opendbc (preap/engagement.py, carstate.py, carcontroller.py).

Pedal mode only. When openpilot is already slowing the car (commanded accel
<= -0.4 m/s^2, or regen near its limit, within the last 1.5 s), a brake press
*pauses* longitudinal instead of dropping it: steering stays on and the set
speed (MAX) is remembered. Lifting off the brake resumes longitudinal at that
set speed, from a stop as well. Safety exits, as in the source:

- braking harder than 4.5 m/s^2 ends the pause (normal brake pause, one SET resumes)
- holding the brake more than 20 s while moving ends the pause
- lifting off while still moving after a likely turn or exit (a blinker in the
  last 10 s, the wheel past 45 deg during the pause, or the set speed more than
  20 mph above the current speed) drops to steering-only with the disengage chime
- stopped with a blinker on: the set speed drops to 5 mph before resuming
- a stalk pull while paused ends the pause; lifting off then does not resume
- a stalk engage while holding the brake at a stop arms the same pause at the
  last set speed this drive (or 25 mph)

Toggle: EVCoopBraking (default On). Off = brake drops longitudinal as before.

Low-speed co-op and stopped / closing lead hold:
- at or below 30 mph a gentle brake (not harder than 4.5 m/s^2) is a co-op pause
  even outside the 1.5 s slowing window, and lifting off at or below 30 mph
  never takes the turn/exit drop
- lifting off while a lead ahead is stopped or we are closing on it keeps the
  pause (long stays off, set speed kept): openpilot never accelerates into a
  stopped or closing lead; the driver's own throttle still works
- once the lead moves off and we are no longer closing (hysteresis), or the
  lead is gone, the pause resumes longitudinal at the held set speed

Self-contained: this module wraps the Pre-AP engagement methods that card
already patched (install_blinker_lat_pause). opendbc is not modified. card
feeds the commanded accel once per step through note_command(); selfdrived
tells selfdrived about the turn/exit chime with a short carState.genericToggle pulse.
"""
from __future__ import annotations

import math
import time

from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.tesla.values import CruiseButtons

PARAM_ENABLED = "EVCoopBraking"  # BOOL, default On
PARAM_PERIOD_S = 1.0

WINDOW_ACCEL = -0.4  # m/s^2; openpilot slowing for something, not settling to the set speed
WINDOW_S = 1.5
PANIC_ACCEL = -4.5  # m/s^2; harder than this is a real override
MOVING_TIMEOUT_MS = 20000  # brake held this long while moving: a real override
MOVING_SPEED = 2.0  # m/s
LAUNCH_MAX_SPEED = 0.3  # m/s
LAUNCH_DEFAULT_MPH = 25
TURN_LAUNCH_MPH = 5
EXIT_BLINKER_MS = 10000
EXIT_WHEEL_DEG = 45.0
EXIT_SPEED_DROP_MPH = 20
DT_CTRL_S = 0.01

# Low-speed co-op + stopped / closing lead hold.
LOW_SPEED = 30.0 * CV.MPH_TO_MS  # m/s; at or below this a gentle brake is co-op even outside the slowing window
LEAD_STALE_S = 1.0  # radarState older than this = no lead info
LEAD_STOPPED_MPS = 0.5  # lead slower than this = stopped (enter the hold)
LEAD_MOVING_MPS = 1.5  # (legacy hysteresis, kept for reference)
LEAD_RELEASE_MPS = 0.5  # lead faster than this (0.5 m/s = 1.1 mph) counts as moving off
LEAD_RELEASE_S = 0.2  # ... for this long
LEAD_GAP_OPEN_M = 0.5  # ... or the gap opened by this much since the hold started
CLOSING_MPS = -0.5  # vRel below this = closing on the lead (enter the hold)
NOT_CLOSING_MPS = 0.3  # vRel above this = no longer closing (leave the hold)
LEAD_GONE_S = 1.0  # lead lost this long while held (not stopped behind it) = hold ends


class CoopBrake:
  """Pure state machine. One instance per Pre-AP engagement object."""

  def __init__(self):
    self.paused = False
    self.moving_ms = 0.0
    self.pause_wheel_deg = 0.0
    self.turn_capped = False
    self.last_turn_signal_ms = -EXIT_BLINKER_MS - 1
    self.prev_time_ms = 0.0
    self.last_set_kph = 0.0
    self.decel_time_ms = None
    self.exit_chime = False
    self.launch = False  # this pause was armed by a stalk engage at a stop
    self.red_hold = False  # from-stop release held back because a red light is ahead
    self.sign_hold = False  # from-stop release held back because a stop sign is ahead (SET only)
    self.park_hold = False  # from-stop release held back: parking lot / off road / stall pull-in (SET only)
    self.slow_peak_deg = 0.0  # peak |steering wheel| while slow on the approach
    self.slow_peak_ms = None
    self.stop_peak_deg = 0.0  # approach peak frozen when the car came to a stop
    self.stopped_since_ms = None
    self.lead_hold = False  # brake released, staying paused: lead stopped or closing (long stays off)
    self.lead_hold_set_kph = 0.0
    self.lead_stopped = False  # latched: lead is stopped (hysteresis)
    self.lead_closing = False  # latched: closing on the lead (hysteresis)
    self.lead_lost_ms = None
    self.v_ego = 0.0
    self.lead_v = 0.0
    self.lead_d = None
    self.lead_moving_ms = 0.0  # how long the lead has been above LEAD_RELEASE_MPS
    self.lead_hold_d = None  # gap when the lead hold started
    self._track_prev_ms = None

  # --- slowing window -------------------------------------------------
  def note_slowing(self, now_ms: float, *, long_on: bool, brake: bool, gas: bool,
                   accel_cmd: float | None, regen_active: bool) -> None:
    if long_on and not brake and not gas:
      slowing = (accel_cmd is not None and math.isfinite(accel_cmd) and accel_cmd <= WINDOW_ACCEL) or regen_active
      if slowing:
        self.decel_time_ms = now_ms

  def window_open(self, now_ms: float) -> bool:
    return self.decel_time_ms is not None and 0 <= now_ms - self.decel_time_ms <= WINDOW_S * 1000.0

  # --- pause lifecycle --------------------------------------------------
  def start_pause(self, steering_angle: float, *, launch: bool = False) -> None:
    self.paused = True
    self.launch = launch
    self.moving_ms = 0.0
    self.pause_wheel_deg = abs(float(steering_angle or 0.0))
    self.turn_capped = False

  def end_pause(self) -> None:
    self.paused = False
    self.launch = False

  # --- stopped / closing lead hold ---------------------------------------
  def track_lead(self, now_ms: float, v_ego: float, lead: dict | None) -> None:
    """Latch 'lead stopped' / 'closing on lead' with hysteresis so radar noise does not chatter."""
    self.v_ego = float(v_ego or 0.0)
    dt_ms = 0.0 if self._track_prev_ms is None else max(0.0, min(100.0, now_ms - self._track_prev_ms))
    self._track_prev_ms = now_ms
    present = bool(lead) and bool(lead.get("present"))
    # Clear-visibility guardrail: an unconfirmed radar-only stationary return
    # does not block brake-release launch when camera visibility is clear.
    # In poor or unknown visibility (default False), keep trusting radar.
    if (present
        and bool(lead.get("visibility_clear", False))
        and bool(lead.get("radar", False))
        and float(lead.get("modelProb", 1.0) or 0.0) < 0.25
        and abs(float(lead.get("vLead", 0.0) or 0.0)) < 0.6
        and 0.0 < float(lead.get("dRel", 0.0) or 0.0) < 16.0):
      present = False
    if present:
      self.lead_v = float(lead.get("vLead", 0.0) or 0.0)
      self.lead_d = float(lead.get("dRel", 0.0) or 0.0)
      if self.lead_v > LEAD_RELEASE_MPS:
        self.lead_moving_ms += dt_ms
      else:
        self.lead_moving_ms = 0.0
    else:
      self.lead_moving_ms = 0.0
    if not present:
      if self.lead_lost_ms is None:
        self.lead_lost_ms = now_ms
      if now_ms - self.lead_lost_ms > LEAD_GONE_S * 1000.0 or not self.lead_hold:
        self.lead_stopped = False
        self.lead_closing = False
      return
    self.lead_lost_ms = None
    v_lead = float(lead.get("vLead", 0.0) or 0.0)
    v_rel = float(lead.get("vRel", 0.0) or 0.0)
    if self.lead_stopped:
      if v_lead > LEAD_MOVING_MPS:
        self.lead_stopped = False
    elif v_lead < LEAD_STOPPED_MPS:
      self.lead_stopped = True
    if self.lead_closing:
      if v_rel > NOT_CLOSING_MPS:
        self.lead_closing = False
    elif v_rel < CLOSING_MPS:
      self.lead_closing = True

  def lead_present_recently(self, now_ms: float) -> bool:
    return self.lead_lost_ms is None or now_ms - self.lead_lost_ms <= LEAD_GONE_S * 1000.0

  def lead_blocks(self, now_ms: float) -> bool:
    """A lead ahead is stopped or we are closing on it: openpilot must not accelerate."""
    if not self.lead_present_recently(now_ms):
      return False
    if self.lead_lost_ms is not None:
      # Lead dropped out for a moment: keep holding only while we sit stopped behind it.
      return self.v_ego < MOVING_SPEED and (self.lead_stopped or self.lead_closing)
    return self.lead_stopped or self.lead_closing

  def lead_gone(self, now_ms: float) -> bool:
    return self.lead_lost_ms is not None and now_ms - self.lead_lost_ms > LEAD_GONE_S * 1000.0

  def start_lead_hold(self, set_kph: float) -> None:
    self.lead_hold = True
    self.lead_hold_set_kph = float(set_kph or 0.0)
    self.lead_hold_d = self.lead_d if self.lead_present_recently_safe() else None

  def lead_present_recently_safe(self) -> bool:
    return self.lead_lost_ms is None and self.lead_d is not None

  def lead_moved_off(self) -> bool:
    # Lead hold release: lead moving (> 0.5 m/s for 0.2 s) or gap opened by +0.5 m.
    if self.lead_moving_ms + 1e-6 >= LEAD_RELEASE_S * 1000.0:
      return True
    if (self.lead_hold_d is not None and self.lead_d is not None and self.lead_lost_ms is None
        and self.lead_d >= self.lead_hold_d + LEAD_GAP_OPEN_M):
      return True
    return False

  def track(self, now_ms: float, turn_signal: bool, steering_angle: float) -> None:
    if turn_signal:
      self.last_turn_signal_ms = now_ms
    if self.paused:
      self.pause_wheel_deg = max(self.pause_wheel_deg, abs(float(steering_angle or 0.0)))

  def track_approach(self, now_ms: float, v_ego: float, steering_angle: float) -> None:
    """Peak |steering wheel angle| on the slow approach into a stop (stall pull-in check).

    While slow (below PARK_APPROACH_SPEED) but still rolling, keep the peak angle;
    a peak older than PARK_APPROACH_WINDOW_S is forgotten. Coming to a stop freezes
    that peak (kept until the car moves again, however long it sits). At or above
    PARK_APPROACH_SPEED the approach starts over.
    """
    a = abs(float(steering_angle or 0.0))
    if v_ego >= PARK_APPROACH_SPEED:
      self.slow_peak_deg = 0.0
      self.slow_peak_ms = None
      self.stop_peak_deg = 0.0
      self.stopped_since_ms = None
      return
    if v_ego >= MOVING_SPEED:
      if self.stopped_since_ms is not None:
        # Rolled off again: the frozen stop peak is history now.
        self.stop_peak_deg = 0.0
        self.stopped_since_ms = None
      if self.slow_peak_ms is not None and now_ms - self.slow_peak_ms > PARK_APPROACH_WINDOW_S * 1000.0:
        self.slow_peak_deg = 0.0
        self.slow_peak_ms = None
      if self.slow_peak_ms is None or a >= self.slow_peak_deg:
        self.slow_peak_deg = a
        self.slow_peak_ms = now_ms
      return
    if self.stopped_since_ms is None:
      self.stopped_since_ms = now_ms
      fresh = self.slow_peak_ms is not None and now_ms - self.slow_peak_ms <= PARK_APPROACH_WINDOW_S * 1000.0
      self.stop_peak_deg = max(self.slow_peak_deg if fresh else 0.0, a)

  def stall_pull_in(self) -> bool:
    return self.stop_peak_deg >= PARK_STEER_DEG

  def held(self, now_ms: float, v_ego: float, a_ego: float, turn_signal: bool,
           speed_units: str) -> str | None:
    """Brake still held during a pause. Returns 'turn_cap', 'cancel' or None."""
    result = None
    if turn_signal and v_ego < MOVING_SPEED and not self.turn_capped:
      self.turn_capped = True
      result = "turn_cap"
    if v_ego > MOVING_SPEED:
      self.moving_ms += max(0.0, now_ms - self.prev_time_ms)
    if a_ego < PANIC_ACCEL or self.moving_ms > MOVING_TIMEOUT_MS:
      self.end_pause()
      return "cancel"
    return result

  def released(self, now_ms: float, v_ego: float, set_kph: float, turn_signal: bool,
               low_speed: bool = False) -> str:
    """Brake lifted during a pause. Returns 'exit', 'turn_cap_resume' or 'resume'.

    low_speed: released at or below LOW_SPEED. Never a turn/exit drop there: the
    driver braked to slow down or stop, not to leave pedal cruise.
    """
    self.end_pause()
    exit_like = not low_speed and v_ego >= MOVING_SPEED and (
      now_ms - self.last_turn_signal_ms <= EXIT_BLINKER_MS
      or self.pause_wheel_deg > EXIT_WHEEL_DEG
      or set_kph - v_ego * CV.MS_TO_KPH > EXIT_SPEED_DROP_MPH * CV.MPH_TO_KPH)
    if exit_like:
      self.exit_chime = True
      return "exit"
    if turn_signal and v_ego < MOVING_SPEED and not self.turn_capped:
      self.turn_capped = True
      return "turn_cap_resume"
    return "resume"


def turn_launch_kph(speed_units: str) -> float:
  uom = CV.MPH_TO_KPH if speed_units == "MPH" else 1.0
  return round(TURN_LAUNCH_MPH * CV.MPH_TO_KPH / uom) * uom


def launch_default_kph(speed_units: str) -> float:
  uom = CV.MPH_TO_KPH if speed_units == "MPH" else 1.0
  return round(LAUNCH_DEFAULT_MPH * CV.MPH_TO_KPH / uom) * uom


# ---------------------------------------------------------------------------
# Runtime glue
# ---------------------------------------------------------------------------

_installed = False
_update_wrapper = None
_ORIG_PROCESS = None
_ORIG_UPDATE = None
_enabled_cache = (0.0, True)
_cmd = {"accel": None, "long_active": False, "t": 0.0}
EXIT_CHIME_HOLD_S = 0.3  # genericToggle pulse length so 100 Hz selfdrived sees it


def coop_braking_enabled() -> bool:
  global _enabled_cache
  now = time.monotonic()
  t, val = _enabled_cache
  if now - t < PARAM_PERIOD_S:
    return val
  try:
    from openpilot.common.params import Params
    raw = Params().get(PARAM_ENABLED, return_default=True)
    val = True if raw is None else bool(raw)
  except Exception:
    val = True  # unreadable / unregistered: keep the default (On)
  _enabled_cache = (now, val)
  return val


def note_command(CC) -> None:
  """card, once per step after controls_update: remember the commanded accel."""
  try:
    _cmd["accel"] = float(CC.actuators.accel)
    _cmd["long_active"] = bool(CC.longActive)
    _cmd["t"] = time.monotonic()
  except Exception:
    _cmd["accel"] = None


STOPLIGHT_STALE_S = 2.5  # same as the HUD chip: stoplightd not running / quiet
_stoplight = {"seen": False, "enabled": False, "gated": False, "red": False, "green": False, "t": 0.0}
_stoplight_sock = None


def poll_stoplight() -> None:
  """card, once per step: read the newest stoplightNAP (stoplightd, ~4 Hz while stopped).

  Its own conflated socket, opened on first use, so card's SubMaster is unchanged.
  """
  global _stoplight_sock
  try:
    import openpilot.cereal.messaging as messaging
    if _stoplight_sock is None:
      _stoplight_sock = messaging.sub_sock("stoplightNAP", conflate=True)
    msg = messaging.recv_one_or_none(_stoplight_sock)
    _poll_stop_signs()
    if msg is not None:
      sl = msg.stoplightNAP
      _stoplight.update(seen=True, enabled=bool(sl.enabled), gated=bool(sl.gated),
                        red=bool(sl.redLight), green=bool(sl.green), t=time.monotonic())
  except Exception:
    pass


def _stoplight_live() -> bool:
  return (bool(_stoplight["seen"]) and bool(_stoplight["enabled"]) and bool(_stoplight["gated"])
          and time.monotonic() - float(_stoplight["t"]) <= STOPLIGHT_STALE_S)


def red_light_ahead() -> bool:
  """Confirmed red ahead at this stop. Unknown / stale / detector off = False."""
  return _stoplight_live() and bool(_stoplight["red"]) and not bool(_stoplight["green"])


STOP_MAP_STALE_S = 1.5  # stopmapd publishes at ~5 Hz
STOP_SIGN_NEAR_M = 25.0  # a mapped stop line this close while stopped = stopped at that stop sign
STOP_VERIFY_STALE_S = 1.5
_stopmap = {"seen": False, "active": False, "dist": -1.0, "t": 0.0}
_stopmap_sock = None
_stopverify = {"seen": False, "active": False, "sign": False, "t": 0.0}
_stopverify_sock = None


def _poll_stop_signs() -> None:
  global _stopmap_sock, _stopverify_sock
  try:
    import openpilot.cereal.messaging as messaging
    if _stopmap_sock is None:
      _stopmap_sock = messaging.sub_sock("stopMapNAP", conflate=True)
      _stopverify_sock = messaging.sub_sock("stopVerifyNAP", conflate=True)
    msg = messaging.recv_one_or_none(_stopmap_sock)
    if msg is not None:
      m = msg.stopMapNAP
      _stopmap.update(seen=True, active=bool(m.active), dist=float(m.distM), t=time.monotonic())
    msg = messaging.recv_one_or_none(_stopverify_sock)
    if msg is not None:
      v = msg.stopVerifyNAP
      _stopverify.update(seen=True, active=bool(v.active), sign=bool(v.stopSign), t=time.monotonic())
  except Exception:
    pass


def stop_sign_ahead() -> bool:
  """A stop sign at this stop: stopmapd's mapped stop line within STOP_SIGN_NEAR_M,
  or stopverifyd's confirmed camera stop sign. Unknown / stale = False."""
  now = time.monotonic()
  mapped = (bool(_stopmap["seen"]) and bool(_stopmap["active"])
            and 0.0 <= float(_stopmap["dist"]) <= STOP_SIGN_NEAR_M
            and now - float(_stopmap["t"]) <= STOP_MAP_STALE_S)
  camera = (bool(_stopverify["seen"]) and bool(_stopverify["active"]) and bool(_stopverify["sign"])
            and now - float(_stopverify["t"]) <= STOP_VERIFY_STALE_S)
  return mapped or camera


# Parking-lot / off-road / stall pull-in guard (from-stop co-op release only).
PARK_APPROACH_SPEED = 7.0  # m/s; the approach window is below this speed
PARK_APPROACH_WINDOW_S = 10.0  # a slow-approach steering peak older than this is forgotten
PARK_STEER_DEG = 100.0  # steering wheel angle: a stall pull-in; road stops / gentle curves stay well under
PARK_MATCH_DIST_M = 15.0  # farther than this from the matched road centerline = not on that road
PARK_HIGHWAYS = frozenset({
  "service", "track", "living_street", "footway", "path", "pedestrian", "cycleway", "steps", "bridleway",
})
_map = {"seen": False, "alive": False, "valid": False, "db": False, "lat": 0.0, "lon": 0.0,
        "highway": "", "way": 0, "dist": 0.0, "ring": False}


def note_map(sm) -> None:
  """card, once per step: snapshot liveMapDataNAP from card's existing SubMaster (no new socket)."""
  try:
    seen = bool(sm.seen.get("liveMapDataNAP", False))
    if not seen:
      _map["seen"] = False
      return
    d = sm["liveMapDataNAP"]
    _map.update(seen=True, alive=bool(sm.alive.get("liveMapDataNAP", False)),
                valid=bool(sm.valid.get("liveMapDataNAP", False)), db=bool(d.dbLoaded),
                lat=float(d.latitude), lon=float(d.longitude), highway=str(d.highway or "").strip().lower(),
                way=int(d.wayId), dist=float(d.matchDistance),
                ring=bool(d.onRoundabout or d.approachingRoundabout))
  except Exception:
    _map["seen"] = False


def map_live() -> bool:
  """mapd publishing, map DB loaded, and a GPS fix. mapd zeroes lat/lon when it has no fix."""
  if not (_map["seen"] and _map["alive"] and _map["db"]):
    return False
  lat, lon = float(_map["lat"]), float(_map["lon"])
  return math.isfinite(lat) and math.isfinite(lon) and not (lat == 0.0 and lon == 0.0)


def map_parking_or_offroad() -> bool:
  """Live map says this stop is in a parking lot / service road or off any mapped road.

  mapd sets liveMapDataNAP.valid only with a road match (or a roundabout hint), so
  "GPS + DB live but no match" shows up as valid False with a real position.
  """
  if not map_live():
    return False
  matched = bool(_map["valid"]) and int(_map["way"]) != 0
  if not matched:
    return not bool(_map["ring"])  # unmatched with live GPS + DB = off any mapped road
  if str(_map["highway"]) in PARK_HIGHWAYS:
    return True
  return float(_map["dist"]) > PARK_MATCH_DIST_M


def green_after_red() -> bool:
  """stoplightd saw the red turn green at this stop."""
  return _stoplight_live() and bool(_stoplight["green"])


_lead = {"seen": False, "valid": False, "present": False, "vLead": 0.0, "vRel": 0.0, "dRel": 0.0,
         "radar": False, "modelProb": 1.0, "visibility_clear": False, "t": 0.0}
_cam_vis_sock = None
_cam_vis_clear = False
_cam_vis_t = 0.0
CAM_VIS_STALE_S = 2.0


def _poll_cam_visibility() -> bool:
  """Read wideRoadCameraState via a conflated socket (keeps card's SubMaster unchanged)."""
  global _cam_vis_sock, _cam_vis_clear, _cam_vis_t
  try:
    import openpilot.cereal.messaging as messaging
    from openpilot.selfdrive.controls.lib.radar_launch_filter import camera_visibility_clear
    if _cam_vis_sock is None:
      _cam_vis_sock = messaging.sub_sock("wideRoadCameraState", conflate=True)
    msg = messaging.recv_one_or_none(_cam_vis_sock)
    if msg is not None:
      _cam_vis_clear = camera_visibility_clear(wide_cam=msg.wideRoadCameraState, model_valid=True)
      _cam_vis_t = time.monotonic()
  except Exception:
    return False
  return _cam_vis_clear and (time.monotonic() - _cam_vis_t <= CAM_VIS_STALE_S)


def note_lead(sm) -> None:
  """card, once per step: snapshot radarState.leadOne from card's existing SubMaster (no new socket)."""
  try:
    if not bool(sm.seen.get("radarState", False)):
      _lead["seen"] = False
      return
    lead = sm["radarState"].leadOne
    vis_clear = _poll_cam_visibility()
    _lead.update(seen=True, valid=bool(sm.valid.get("radarState", False)), present=bool(lead.present),
                 vLead=float(lead.vLead), vRel=float(lead.vRel), dRel=float(lead.dRel),
                 radar=bool(getattr(lead, "radar", False)),
                 modelProb=float(getattr(lead, "modelProb", 1.0) or 0.0),
                 visibility_clear=vis_clear,
                 t=time.monotonic())
  except Exception:
    _lead["seen"] = False


def lead_snapshot() -> dict | None:
  """Current lead, or None when radar is missing / stale (then no lead hold)."""
  if not (_lead["seen"] and _lead["valid"]):
    return None
  if time.monotonic() - float(_lead["t"]) > LEAD_STALE_S:
    return None
  return dict(_lead)


class ExitChimeDetector:
  """selfdrived side: rising edge of the genericToggle pulse from card."""

  def __init__(self):
    self.prev = False

  def update(self, CS) -> bool:
    cur = bool(getattr(CS, "genericToggle", False))
    rising = cur and not self.prev
    self.prev = cur
    return rising


def _coop_for(engagement) -> CoopBrake:
  coop = getattr(engagement, "_nap_coop_brake", None)
  if coop is None:
    coop = CoopBrake()
    engagement._nap_coop_brake = coop
  return coop


def _arg(args, kwargs, idx, key, default):
  if len(args) > idx:
    return args[idx]
  return kwargs.get(key, default)


def _set_speed(engagement, kph: float) -> None:
  engagement.pedal_speed_kph = float(kph)
  engagement._nap_held_max_kph = float(kph)


def _pause_long(engagement) -> None:
  """Long off, steering stays on, set speed kept (same shape as the brake pause)."""
  engagement.enableLongControl = False
  engagement.enableJustCC = True
  engagement.pending_enable = False
  engagement._nap_long_resume_pending = True


def _resume_long(engagement) -> None:
  engagement.enableLongControl = True
  engagement.enableJustCC = False
  engagement.pending_enable = False
  engagement._nap_long_resume_pending = False
  engagement._nap_resume_wait_gas = False
  engagement._nap_set_resume_long = True  # quiet resume at the held MAX (card overlay)
  engagement._nap_brake_resume = True  # brake / lead resume: no 0.5 s engage pedal ramp
  if hasattr(engagement, "_clear_one_pedal_pause_latch"):
    engagement._clear_one_pedal_pause_latch()
  if hasattr(engagement, "longCtrlEvent"):
    engagement.longCtrlEvent = "pccEnabled"


def _adjust_set_speed(engagement, cruise_buttons, prev_buttons, v_ego, speed_units) -> None:
  """Stalk up/down while paused changes the set speed the pause resumes to."""
  if cruise_buttons == prev_buttons:
    return
  uom = CV.MPH_TO_KPH if speed_units == "MPH" else 1.0
  cur = float(getattr(engagement, "pedal_speed_kph", 0.0) or 0.0)
  actual = int(v_ego * CV.MS_TO_KPH / uom + 0.5) * uom
  if CruiseButtons.is_accel(cruise_buttons):
    step = 1 if cruise_buttons == CruiseButtons.RES_ACCEL else 5
    _set_speed(engagement, min(max(cur, actual) + step * uom, 270.0))
  elif CruiseButtons.is_decel(cruise_buttons):
    step = 1 if cruise_buttons == CruiseButtons.DECEL_SET else 5
    _set_speed(engagement, max(cur - step * uom, 0.0))


def _process_buttons(self, cruise_buttons, prev_cruise_buttons, *args, **kwargs):
  coop = _coop_for(self)
  now_ms = float(_arg(args, kwargs, 0, "curr_time_ms", 0) or 0)
  v_ego = float(_arg(args, kwargs, 1, "v_ego", 0.0) or 0.0)
  speed_units = str(_arg(args, kwargs, 2, "speed_units", "MPH") or "MPH")
  use_pedal = bool(_arg(args, kwargs, 3, "use_pedal", False))
  pedal_long_allowed = bool(_arg(args, kwargs, 4, "pedal_long_allowed", False))
  brake = bool(_arg(args, kwargs, 6, "real_brake_pressed", False))
  enabled = coop_braking_enabled() and use_pedal

  turn_signal = bool(getattr(self, "_nap_left_blinker", False)) != bool(getattr(self, "_nap_right_blinker", False))
  angle = float(getattr(self, "_nap_meas_angle_deg", 0.0) or 0.0)
  was_long = bool(self.enableLongControl)
  was_paused = coop.paused
  set_edge = cruise_buttons == CruiseButtons.MAIN and prev_cruise_buttons != CruiseButtons.MAIN

  result = _ORIG_PROCESS(self, cruise_buttons, prev_cruise_buttons, *args, **kwargs)

  if not enabled:
    if coop.paused:
      coop.end_pause()
    coop.lead_hold = False
    coop.prev_time_ms = now_ms
    return result

  coop.track(now_ms, turn_signal, angle)
  coop.track_approach(now_ms, v_ego, angle)
  coop.track_lead(now_ms, v_ego, lead_snapshot())
  if self.enableLongControl and float(self.pedal_speed_kph or 0.0) > 0:
    coop.last_set_kph = float(self.pedal_speed_kph)

  if not self.cruiseEnabled:
    coop.end_pause()
    coop.red_hold = False
    coop.sign_hold = False
    coop.park_hold = False
    coop.lead_hold = False
    coop.prev_time_ms = now_ms
    return result

  if was_paused:
    if set_edge or self.enableLongControl or not self.enableJustCC:
      # A pull ends the pause and then does what it always does; so does
      # anything else that restored long or left the lat-only state.
      coop.end_pause()
    elif brake:
      _adjust_set_speed(self, cruise_buttons, prev_cruise_buttons, v_ego, speed_units)
      a_ego = float(getattr(self, "_nap_coop_a_ego", 0.0) or 0.0)
      outcome = coop.held(now_ms, v_ego, a_ego, turn_signal, speed_units)
      if outcome == "turn_cap":
        _set_speed(self, turn_launch_kph(speed_units))
      elif outcome == "cancel":
        # Hard or long press: a normal brake pause from here (one SET resumes).
        pass
      if not self.enableJustCC or not self.cruiseEnabled:
        coop.end_pause()
    else:
      set_kph = float(getattr(self, "pedal_speed_kph", 0.0) or 0.0)
      if set_kph <= 0.0:
        held = getattr(self, "_nap_held_max_kph", None)
        set_kph = float(held) if held else 0.0
      low_speed = v_ego <= LOW_SPEED
      outcome = coop.released(now_ms, v_ego, set_kph, turn_signal, low_speed=low_speed)
      from_stop = outcome != "exit" and v_ego < MOVING_SPEED
      park_hold = from_stop and (map_parking_or_offroad() or coop.stall_pull_in())
      sign_hold = from_stop and not park_hold and stop_sign_ahead()
      red_hold = from_stop and not park_hold and not sign_hold and red_light_ahead()
      lead_hold = (outcome != "exit" and not park_hold and not red_hold
                   and coop.lead_blocks(now_ms) and not coop.lead_moved_off())
      if park_hold:
        # Stopped in a parking lot / off road / pulled into a stall: stay
        # steering-only with the set speed kept, like a stop sign. Never pulls
        # away by itself (not on a green either); only the driver goes (stalk SET).
        coop.park_hold = True
        if outcome == "turn_cap_resume":
          _set_speed(self, turn_launch_kph(speed_units))
        elif set_kph > 0.0:
          _set_speed(self, set_kph)
        self._nap_long_resume_pending = True
      elif sign_hold and coop.lead_blocks(now_ms) and not coop.lead_moved_off():
        # Stopped at a stop sign behind a stopped / closing lead: stay paused
        # (long off, set speed kept) until the lead moves off, then go.
        coop.sign_hold = True
        coop.lead_hold_d = coop.lead_d if coop.lead_lost_ms is None else None
        if outcome == "turn_cap_resume":
          _set_speed(self, turn_launch_kph(speed_units))
        elif set_kph > 0.0:
          _set_speed(self, set_kph)
        self._nap_long_resume_pending = True
      elif red_hold:
        # Stopped at a red light: stay steering-only, keep the set speed so one
        # stalk SET goes. Pulls away by itself only once the detector sees the
        # red turn green at this stop.
        coop.red_hold = True
        if outcome == "turn_cap_resume":
          _set_speed(self, turn_launch_kph(speed_units))
        elif set_kph > 0.0:
          _set_speed(self, set_kph)
        self._nap_long_resume_pending = True
      elif lead_hold:
        # Lead ahead stopped, or closing on it: stay paused (long off, steering on,
        # set speed kept). openpilot does not accelerate into it; the driver's own
        # throttle still moves the car. Resumes once the lead moves off.
        coop.start_lead_hold(turn_launch_kph(speed_units) if outcome == "turn_cap_resume" else set_kph)
        if coop.lead_hold_set_kph > 0.0:
          _set_speed(self, coop.lead_hold_set_kph)
        self._nap_long_resume_pending = True
      elif outcome == "exit":
        self._nap_held_max_kph = None
        self._nap_long_resume_pending = False
        self.pedal_speed_kph = 0.0
        coop.exit_chime_until_mono = time.monotonic() + EXIT_CHIME_HOLD_S
      elif pedal_long_allowed and not bool(getattr(self, "pedal_unavailable", False)) and set_kph > 0.0 \
          and not bool(getattr(self, "_one_pedal_pause_latched", False)):
        if outcome == "turn_cap_resume":
          set_kph = turn_launch_kph(speed_units)
        _set_speed(self, set_kph)
        _resume_long(self)
  elif coop.park_hold:
    if (set_edge or self.enableLongControl or not self.enableJustCC or brake
        or not enabled or v_ego >= MOVING_SPEED):
      coop.park_hold = False  # SET (driver decides), brake again, rolled, or session changed
  elif coop.sign_hold:
    if (set_edge or self.enableLongControl or not self.enableJustCC or brake
        or not enabled or v_ego >= MOVING_SPEED):
      coop.sign_hold = False  # SET (driver decides), brake again, rolled, or session changed
    elif coop.lead_gone(now_ms) or coop.lead_moved_off():
      # Lead moved off (> 0.5 m/s for 0.2 s, or gap +0.5 m): go at the held set speed.
      set_kph = float(getattr(self, "pedal_speed_kph", 0.0) or 0.0)
      held = getattr(self, "_nap_held_max_kph", None)
      if set_kph <= 0.0 and held:
        set_kph = float(held)
      coop.sign_hold = False
      if (set_kph > 0.0 and pedal_long_allowed and not bool(getattr(self, "pedal_unavailable", False))):
        _set_speed(self, set_kph)
        _resume_long(self)
  elif coop.red_hold:
    if (set_edge or self.enableLongControl or not self.enableJustCC or brake
        or not enabled):
      coop.red_hold = False  # SET (driver decides), brake again, or session changed
    elif (v_ego < MOVING_SPEED and green_after_red() and pedal_long_allowed
          and not bool(getattr(self, "pedal_unavailable", False))
          and not bool(getattr(self, "_one_pedal_pause_latched", False))):
      set_kph = float(getattr(self, "pedal_speed_kph", 0.0) or 0.0)
      held = getattr(self, "_nap_held_max_kph", None)
      if set_kph <= 0.0 and held:
        set_kph = float(held)
      if set_kph > 0.0:
        coop.red_hold = False
        if coop.lead_blocks(now_ms):
          # Green, but the lead ahead is still stopped: stay paused until it moves.
          coop.start_lead_hold(set_kph)
          _set_speed(self, set_kph)
        else:
          _set_speed(self, set_kph)
          _resume_long(self)
  elif coop.lead_hold:
    if set_edge or self.enableLongControl or not self.enableJustCC or not self.cruiseEnabled:
      coop.lead_hold = False  # SET (driver decides) or session changed
    elif brake:
      # Brake again: back to the normal co-op pause; the release decides again.
      coop.lead_hold = False
      a_ego = float(getattr(self, "_nap_coop_a_ego", 0.0) or 0.0)
      if a_ego > PANIC_ACCEL:
        coop.start_pause(angle)
    elif coop.lead_gone(now_ms) or coop.lead_moved_off() or not coop.lead_blocks(now_ms):
      set_kph = coop.lead_hold_set_kph or float(getattr(self, "pedal_speed_kph", 0.0) or 0.0)
      held = getattr(self, "_nap_held_max_kph", None)
      if set_kph <= 0.0 and held:
        set_kph = float(held)
      coop.lead_hold = False
      if (set_kph > 0.0 and pedal_long_allowed and not bool(getattr(self, "pedal_unavailable", False))
          and not bool(getattr(self, "_one_pedal_pause_latched", False))):
        _set_speed(self, set_kph)
        _resume_long(self)
  elif was_long and not self.enableLongControl and brake and self.cruiseEnabled and self.enableJustCC:
    # The brake just dropped long. Inside the slowing window it becomes a co-op pause;
    # at or below 30 mph a gentle brake is co-op even outside that window.
    a_ego = float(getattr(self, "_nap_coop_a_ego", 0.0) or 0.0)
    low_speed_gentle = v_ego <= LOW_SPEED and a_ego > PANIC_ACCEL
    if coop.window_open(now_ms) or low_speed_gentle:
      coop.start_pause(angle)
      held = getattr(self, "_nap_held_max_kph", None)
      if (float(getattr(self, "pedal_speed_kph", 0.0) or 0.0) <= 0.0) and held:
        self.pedal_speed_kph = float(held)
  elif (set_edge and brake and v_ego < LAUNCH_MAX_SPEED and pedal_long_allowed
        and self.cruiseEnabled and self.enableJustCC and not self.enableLongControl
        and not self.pending_enable and not bool(getattr(self, "pedal_unavailable", False))):
    # Stalk engage at a stop with the brake held: arm the co-op pause.
    kph = coop.last_set_kph or launch_default_kph(speed_units)
    _set_speed(self, kph)
    _pause_long(self)
    coop.start_pause(angle, launch=True)

  coop.prev_time_ms = now_ms
  return result


def _update_preap(cs, can_parsers):
  engagement = getattr(cs, "engagement", None)
  if engagement is not None:
    coop = _coop_for(engagement)
    now_ms = time.time() * 1000.0  # same wall clock as carstate curr_time_ms  # noqa: TID251
    fresh = time.monotonic() - float(_cmd["t"] or 0.0) < 0.5
    accel = _cmd["accel"] if fresh else None
    long_on = bool(getattr(engagement, "enableLongControl", False)) and bool(_cmd["long_active"] or not fresh)
    coop.note_slowing(
      now_ms, long_on=long_on,
      brake=bool(getattr(cs, "real_brake_pressed", False)),
      gas=bool(getattr(engagement, "_nap_gas_pressed", False)),
      accel_cmd=accel,
      regen_active=bool(getattr(cs, "pedal_brake_required", False)),
    )
  ret = _ORIG_UPDATE(cs, can_parsers)
  engagement = getattr(cs, "engagement", None)
  if engagement is not None:
    try:
      engagement._nap_coop_a_ego = float(getattr(ret, "aEgo", 0.0) or 0.0)
    except Exception:
      pass
    # Publish what the co-op step decided (it runs after orig bridged state).
    cs.enableLongControl = engagement.enableLongControl
    cs.enableJustCC = engagement.enableJustCC
    cs.pedal_speed_kph = engagement.pedal_speed_kph
    try:
      ret.enableLongControl = bool(engagement.enableLongControl)
    except Exception:
      pass
    coop = _coop_for(engagement)
    # card and selfdrived are separate processes: carry the turn/exit chime on
    # carState.genericToggle, which Pre-AP never sets otherwise.
    if now_publish_ms(coop):
      try:
        ret.genericToggle = True
      except Exception:
        pass
    if coop.paused and engagement.cruiseEnabled and not engagement.enableLongControl:
      # Keep showing the set speed the pause resumes to.
      try:
        if nap_use_pedal() and float(engagement.pedal_speed_kph or 0.0) > 0:
          ret.cruiseState.speed = float(engagement.pedal_speed_kph) * CV.KPH_TO_MS
      except Exception:
        pass
  return ret


def now_publish_ms(coop) -> bool:
  until = getattr(coop, "exit_chime_until_mono", None)
  return until is not None and time.monotonic() <= until


def nap_use_pedal() -> bool:
  try:
    from opendbc.car.tesla.preap.nap_conf import nap_conf
    return bool(nap_conf.use_pedal)
  except Exception:
    return True


# ---------------------------------------------------------------------------
# Gas is a live pedal override only (never a latched SET-only pause), plus a
# short coast float after the driver lifts off the gas, and no 0.5 s engage
# pedal ramp when longitudinal resumes after a brake / lead hold.
# ---------------------------------------------------------------------------
GAS_FLOAT_S = 0.5  # after gas lift, hold the pedal at coast (0 accel) this long
GAS_FLOAT_FLAG_S = 1.0  # a brake/lead resume flag older than this is stale

_gas_hooks_installed = False
_ORIG_KICK = None
_ORIG_CTRL_UPDATE = None
_ORIG_PAUSE = None


def _gas_override_only_kick(self, gas_pressed, one_pedal_long, interceptor_di=None):
  # Gas press / tap: live override only. Never drops long, never latches a pause.
  if bool(getattr(self, "_one_pedal_pause_latched", False)) and hasattr(self, "_clear_one_pedal_pause_latch"):
    self._clear_one_pedal_pause_latch()
  return False


def _gas_override_only_pause(self, CS, gas_pressed, requested_long):
  engagement = getattr(CS, "engagement", None)
  if engagement is not None and bool(getattr(engagement, "_one_pedal_pause_latched", False)):
    if hasattr(engagement, "_clear_one_pedal_pause_latch"):
      engagement._clear_one_pedal_pause_latch()
  self._saw_long_without_gas = False
  try:
    CS.one_pedal_pause_latched = False
  except Exception:
    pass
  return requested_long, False


class _CoastCC:
  # Proxy of carControl whose actuator accel reads 0 (coast) during the gas float.

  def __init__(self, cc):
    object.__setattr__(self, "_cc", cc)
    object.__setattr__(self, "actuators", _CoastActuators(cc.actuators))

  def __getattr__(self, name):
    return getattr(object.__getattribute__(self, "_cc"), name)


class _CoastActuators:
  def __init__(self, act):
    object.__setattr__(self, "_act", act)

  def __getattr__(self, name):
    if name == "accel":
      return 0.0
    return getattr(object.__getattribute__(self, "_act"), name)


def _driver_brake(CS) -> bool:
  return bool(getattr(CS, "real_brake_pressed", False)) or bool(
    getattr(getattr(CS, "out", None), "driverBrakeApplied", False))


def _long_update_with_gas_float(self, CC, CS, frame, tesla_can, can_bus_party, now_nanos=0):
  now = (now_nanos / 1e9) if now_nanos else time.monotonic()
  engagement = getattr(CS, "engagement", None)
  gas = bool(getattr(CS.out, "gasPressed", False))
  brake = _driver_brake(CS)
  # CC.longActive drops while the driver is on the gas (override), so use the engagement state.
  long_on = bool(getattr(CS, "cruiseEnabled", False)) and bool(getattr(CS, "enableLongControl", False))

  # Brake / lead resume: skip the 0.5 s engage pedal ramp (same path as the gas-lift handoff).
  if engagement is not None and bool(getattr(engagement, "_nap_brake_resume", False)):
    t_flag = float(getattr(engagement, "_nap_brake_resume_t", 0.0) or 0.0)
    if t_flag == 0.0:
      engagement._nap_brake_resume_t = now
      t_flag = now
    if long_on and not gas and not brake:
      self.gas_long_handoff_pending = True
      engagement._nap_brake_resume = False
      engagement._nap_brake_resume_t = 0.0
    elif now - t_flag > GAS_FLOAT_FLAG_S:
      engagement._nap_brake_resume = False
      engagement._nap_brake_resume_t = 0.0

  prev_gas = bool(getattr(self, "_nap_prev_gas", False))
  if gas and long_on:
    self._nap_gas_seen = True
  if prev_gas and not gas and bool(getattr(self, "_nap_gas_seen", False)):
    self._nap_gas_seen = False
    if not brake and long_on:
      self._nap_float_until = now + GAS_FLOAT_S
  if brake or not long_on or gas:
    self._nap_float_until = None
  self._nap_prev_gas = gas

  until = getattr(self, "_nap_float_until", None)
  floating = until is not None and now < until
  if until is not None and not floating:
    self._nap_float_until = None
  self._nap_floating = floating
  if floating:
    CC = _CoastCC(CC)
  return _ORIG_CTRL_UPDATE(self, CC, CS, frame, tesla_can, can_bus_party, now_nanos)


def install_gas_override_hooks() -> None:
  global _gas_hooks_installed, _ORIG_KICK, _ORIG_CTRL_UPDATE, _ORIG_PAUSE
  if _gas_hooks_installed:
    return
  from opendbc.car.tesla.preap.engagement import PreAPEngagement
  from opendbc.car.tesla.preap.carcontroller import PreAPLongController
  _ORIG_KICK = PreAPEngagement.maybe_one_pedal_gas_kick
  _ORIG_PAUSE = PreAPLongController._apply_one_pedal_pause
  _ORIG_CTRL_UPDATE = PreAPLongController.update
  PreAPEngagement.maybe_one_pedal_gas_kick = _gas_override_only_kick
  PreAPLongController._apply_one_pedal_pause = _gas_override_only_pause
  PreAPLongController.update = _long_update_with_gas_float
  _gas_hooks_installed = True


def uninstall_gas_override_hooks() -> None:
  """Test helper: put the original opendbc gas-pause methods back."""
  global _gas_hooks_installed
  if not _gas_hooks_installed:
    return
  from opendbc.car.tesla.preap.engagement import PreAPEngagement
  from opendbc.car.tesla.preap.carcontroller import PreAPLongController
  PreAPEngagement.maybe_one_pedal_gas_kick = _ORIG_KICK
  PreAPLongController._apply_one_pedal_pause = _ORIG_PAUSE
  PreAPLongController.update = _ORIG_CTRL_UPDATE
  _gas_hooks_installed = False


def install_coop_braking() -> None:
  """Wrap the patched Pre-AP engagement. Call after install_blinker_lat_pause()."""
  global _installed, _ORIG_PROCESS, _ORIG_UPDATE
  from opendbc.car.tesla.preap.engagement import PreAPEngagement

  if _installed:
    return
  _ORIG_PROCESS = PreAPEngagement.process_buttons
  # The live path is tesla.carstate's imported name (card imports it before
  # the blinker patch installs). Wrap whatever it points at now.
  from opendbc.car.tesla import carstate as tesla_carstate
  _ORIG_UPDATE = tesla_carstate.update_preap
  PreAPEngagement.process_buttons = _process_buttons
  tesla_carstate.update_preap = _update_preap
  _installed = True
  _update_wrapper = _update_preap
  install_gas_override_hooks()


def rewire_after_blinker_install() -> None:
  """Keep this module's update_preap wrapper outermost if the blinker patch
  re-points tesla.carstate.update_preap at its own wrapper."""
  if not _installed or _update_wrapper is None:
    return
  try:
    from opendbc.car.tesla import carstate as tesla_carstate
    if tesla_carstate.update_preap is not _update_wrapper:
      tesla_carstate.update_preap = _update_wrapper
  except Exception:
    pass
