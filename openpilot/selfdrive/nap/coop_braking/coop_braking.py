"""Pre-AP co-op braking (Endless Voyage NAP module).

Pedal mode only. Accelerator (gas) pedal always pauses longitudinal control
(handled natively by Pre-AP One-Pedal Long; steering stays on, set speed is
remembered, pedal is released for natural Tesla regen, and one stalk pull
resumes; pulling the stalk while already holding gas still arms and engages on
lift). Pressing gas while in any brake pause or lead-wait state cancels
auto-resume and stays paused until a stalk pull.

Brake pedal pauses longitudinal control and releases openpilot's pedal:
- Auto-resume applies ONLY when the brake is released at <= 20 mph (8.94 m/s)
  behind a camera-confirmed lead vehicle (modelProb >= 0.70), with gas off,
  not after a sharp turn (> 45 deg), hard brake (< -4.5 m/s^2), long moving
  hold (> 20 s), or parking-lot / stall pull-in stop.
- Consistent entry: applies even if the brake press started above 25-30+ mph
  (helping regen slow down to <= 20 mph) or after easing down on the gas pedal.
- If stopped / closing behind that confirmed lead (including at a red light or
  stop sign): stays paused until both driver pedals are off and that same
  camera-confirmed lead actively pulls away.
- If rolling behind a moving confirmed lead (<= 20 mph): resumes after a short
  anti-feathering settle (0.35 s off-brake); re-pressing brake cancels it.
- If no camera-confirmed lead is ahead (open road, turns, driveways, radar-only
  clutter), or released > 20 mph, or the lead disappears / target jumps: stays
  paused until a stalk pull (never auto-resumes).
- Brake/lead resume skips the 0.5 s engage coast ramp and, when the planner
  requests deceleration (accel < 0), seeds VirtualDAS from decel instead of
  jumping up to coasting.

Toggle: EVCoopBraking (default On). Off = brake drops longitudinal as before.
Self-contained: wraps Pre-AP engagement / PreAPLongController without modifying
opendbc.
"""
from __future__ import annotations

import math
import time

from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.tesla.values import CruiseButtons
from openpilot.selfdrive.controls.lib.stop_gap import LeadDepartureTracker
from openpilot.selfdrive.ev.lane_green import resume as lg_resume

PARAM_ENABLED = "EVCoopBraking"  # BOOL, default On
PARAM_PERIOD_S = 1.0

PANIC_ACCEL = -4.5  # m/s^2; harder than this is a real override
MOVING_TIMEOUT_MS = 20000  # brake held this long while moving: a real override
MOVING_SPEED = 2.0  # m/s
LAUNCH_MAX_SPEED = 0.3  # m/s
LAUNCH_DEFAULT_MPH = 25
EXIT_WHEEL_DEG = 45.0
DT_CTRL_S = 0.01

# Consistent lead-only brake auto-resume gates.
RESUME_MAX_SPEED = 20.0 * CV.MPH_TO_MS  # m/s (8.9408 m/s); brake release <= 20 mph only
RESUME_SETTLE_S = 0.35  # anti-feathering settle when rolling behind a moving confirmed lead
LEAD_CONFIRM_PROB = 0.70  # camera-confirmed vehicle threshold (filters radar-only clutter)
LEAD_STALE_S = 1.0  # radarState older than this = no lead info
LEAD_STOPPED_MPS = 0.5  # lead slower than this = stopped (enter the hold)
LEAD_MOVING_MPS = 1.5  # hysteresis to clear lead_stopped
LEAD_JUMP_M = 6.0  # single-step dRel jump larger than this = different target -> cancel hold
CLOSING_MPS = -0.5  # vRel below this = closing on the lead (enter the hold)
NOT_CLOSING_MPS = 0.3  # vRel above this = no longer closing (leave the hold)
LEAD_GONE_S = 1.0  # confirmed lead lost this long while held -> cancel auto-resume


class CoopBrake:
  """Pure state machine. One instance per Pre-AP engagement object."""

  def __init__(self):
    self.paused = False
    self.moving_ms = 0.0
    self.pause_wheel_deg = 0.0
    self.prev_time_ms = 0.0
    self.prev_brake = False
    self.last_set_kph = 0.0
    self.launch = False  # this pause was armed by a stalk engage at a stop
    self.red_hold = False  # from-stop release behind confirmed lead at a red light
    self.sign_hold = False  # from-stop release behind confirmed lead at a stop sign
    self.park_hold = False  # from-stop release held back: parking lot / off road / stall pull-in (SET only)
    self.slow_peak_deg = 0.0  # peak |steering wheel| while slow on the approach
    self.slow_peak_ms = None
    self.stop_peak_deg = 0.0  # approach peak frozen when the car came to a stop
    self.stopped_since_ms = None
    self.lead_hold = False  # brake released behind stopped/closing confirmed lead
    self.lead_hold_set_kph = 0.0
    self.resume_settle_ms = None  # timestamp when anti-feathering settle started
    self.resume_settle_set_kph = 0.0
    self.lead_confirmed = False  # camera-confirmed lead currently present (modelProb >= 0.70)
    self.lead_stopped = False  # latched: confirmed lead is stopped (hysteresis)
    self.lead_closing = False  # latched: closing on confirmed lead (hysteresis)
    self.lead_jumped = False  # target jumped to a different distance while holding
    self.lead_lost_ms = None
    self.v_ego = 0.0
    self.lead_v = 0.0
    self.lead_v_rel = 0.0
    self.lead_d = None
    self.lead_depart = LeadDepartureTracker()
    self.lane_green_hold = lg_resume.LaneGreenHold()
    self._track_prev_ms = None

  # --- pause lifecycle --------------------------------------------------
  def start_pause(self, steering_angle: float, *, launch: bool = False) -> None:
    self.paused = True
    self.launch = launch
    self.moving_ms = 0.0
    self.pause_wheel_deg = abs(float(steering_angle or 0.0))
    self.lead_hold = False
    self.red_hold = False
    self.sign_hold = False
    self.lane_green_hold.reset()
    self.clear_resume_settle()

  def end_pause(self) -> None:
    self.paused = False
    self.launch = False

  def clear_resume_settle(self) -> None:
    self.resume_settle_ms = None
    self.resume_settle_set_kph = 0.0

  def cancel_auto_resume(self) -> None:
    """Cancel every pending brake/lead auto-resume state (paused until stalk)."""
    self.end_pause()
    self.lead_hold = False
    self.red_hold = False
    self.sign_hold = False
    self.park_hold = False
    self.lead_jumped = False
    self.lane_green_hold.reset("cancel")
    self.clear_resume_settle()

  def _in_lead_wait(self) -> bool:
    return bool(self.lead_hold or self.red_hold or self.sign_hold
                or self.resume_settle_ms is not None or self.lane_green_hold.active)

  # --- camera-confirmed lead tracking -----------------------------------
  def track_lead(self, now_ms: float, v_ego: float, lead: dict | None) -> None:
    """Track lead blocking and camera-confirmed lead (modelProb >= 0.70)."""
    self.v_ego = float(v_ego or 0.0)
    dt_ms = 0.0 if self._track_prev_ms is None else max(0.0, min(100.0, now_ms - self._track_prev_ms))
    self._track_prev_ms = now_ms

    present = bool(lead) and bool(lead.get("present"))
    model_prob = float(lead.get("modelProb", 0.0) or 0.0) if present else 0.0
    confirmed = present and model_prob >= LEAD_CONFIRM_PROB

    # Clear-visibility guardrail for radar-only stationary blocking.
    blocking_present = present
    if (blocking_present
        and bool(lead.get("visibility_clear", False))
        and bool(lead.get("radar", False))
        and model_prob < 0.25
        and abs(float(lead.get("vLead", 0.0) or 0.0)) < 0.6
        and 0.0 < float(lead.get("dRel", 0.0) or 0.0) < 16.0):
      blocking_present = False

    if blocking_present:
      new_v = float(lead.get("vLead", 0.0) or 0.0)
      new_v_rel = float(lead.get("vRel", 0.0) or 0.0)
      new_d = float(lead.get("dRel", 0.0) or 0.0)
      if self.lead_stopped:
        if new_v > LEAD_MOVING_MPS:
          self.lead_stopped = False
      elif new_v < LEAD_STOPPED_MPS:
        self.lead_stopped = True
      if self.lead_closing:
        if new_v_rel > NOT_CLOSING_MPS:
          self.lead_closing = False
      elif new_v_rel < CLOSING_MPS:
        self.lead_closing = True
      self.lead_block_lost_ms = None
    else:
      if getattr(self, "lead_block_lost_ms", None) is None:
        self.lead_block_lost_ms = now_ms
      if now_ms - self.lead_block_lost_ms > LEAD_GONE_S * 1000.0 or not self._in_lead_wait():
        self.lead_stopped = False
        self.lead_closing = False

    if confirmed:
      new_v = float(lead.get("vLead", 0.0) or 0.0)
      new_v_rel = float(lead.get("vRel", 0.0) or 0.0)
      new_d = float(lead.get("dRel", 0.0) or 0.0)
      if self._in_lead_wait() and self.lead_d is not None and abs(new_d - self.lead_d) > LEAD_JUMP_M:
        self.lead_jumped = True
      self.lead_confirmed = True
      self.lead_lost_ms = None
      self.lead_v = new_v
      self.lead_v_rel = new_v_rel
      self.lead_d = new_d
      self.lead_depart.update(
        dt=dt_ms / 1000.0,
        present=True,
        v_lead=new_v,
        d_rel=new_d,
        model_prob=model_prob,
        v_ego=self.v_ego,
      )
      return

    self.lead_confirmed = False
    self.lead_depart.reset()
    if self.lead_lost_ms is None:
      self.lead_lost_ms = now_ms
    if now_ms - self.lead_lost_ms > LEAD_GONE_S * 1000.0 or not self._in_lead_wait():
      self.lead_d = None

  def lead_present_recently(self, now_ms: float) -> bool:
    return self.lead_lost_ms is None or now_ms - self.lead_lost_ms <= LEAD_GONE_S * 1000.0

  def lead_blocks(self, now_ms: float) -> bool:
    """A lead ahead is stopped or we are closing on it."""
    lost_ms = getattr(self, "lead_block_lost_ms", self.lead_lost_ms)
    if lost_ms is not None and now_ms - lost_ms > LEAD_GONE_S * 1000.0:
      return False
    if lost_ms is not None:
      return self.v_ego < MOVING_SPEED and (self.lead_stopped or self.lead_closing)
    return self.lead_stopped or self.lead_closing

  def lead_gone(self, now_ms: float) -> bool:
    return self.lead_lost_ms is not None and now_ms - self.lead_lost_ms > LEAD_GONE_S * 1000.0

  def _anchor_lead_hold(self, set_kph: float) -> None:
    self.lead_hold_set_kph = float(set_kph or 0.0)
    self.lead_depart.anchor(self.lead_d if (self.lead_confirmed and self.lead_d is not None) else None)
    self.lead_jumped = False

  def start_lead_hold(self, set_kph: float) -> None:
    self.lead_hold = True
    self.red_hold = False
    self.sign_hold = False
    self.clear_resume_settle()
    self._anchor_lead_hold(set_kph)

  def start_red_hold(self, set_kph: float) -> None:
    self.red_hold = True
    self.lead_hold = False
    self.sign_hold = False
    self.clear_resume_settle()
    self._anchor_lead_hold(set_kph)

  def start_sign_hold(self, set_kph: float) -> None:
    self.sign_hold = True
    self.lead_hold = False
    self.red_hold = False
    self.clear_resume_settle()
    self._anchor_lead_hold(set_kph)

  def start_resume_settle(self, now_ms: float, set_kph: float) -> None:
    self.resume_settle_ms = now_ms
    self.resume_settle_set_kph = float(set_kph or 0.0)
    self.lead_jumped = False

  def lead_pulling_away(self) -> bool:
    """Same camera-confirmed lead is actively moving forward and not closing."""
    if not self.lead_confirmed or self.lead_jumped:
      return False
    if self.lead_v <= self.v_ego or self.lead_v_rel < -0.1:
      return False
    # Shared lead-departure state (stop_gap.LeadDepartureTracker).
    return self.lead_lost_ms is None and self.lead_depart.departing

  def track(self, now_ms: float, steering_angle: float) -> None:
    if self.paused:
      self.pause_wheel_deg = max(self.pause_wheel_deg, abs(float(steering_angle or 0.0)))

  def track_approach(self, now_ms: float, v_ego: float, steering_angle: float) -> None:
    """Peak |steering wheel angle| on the slow approach into a stop (stall pull-in check)."""
    a = abs(float(steering_angle or 0.0))
    if v_ego >= PARK_APPROACH_SPEED:
      self.slow_peak_deg = 0.0
      self.slow_peak_ms = None
      self.stop_peak_deg = 0.0
      self.stopped_since_ms = None
      return
    if v_ego >= MOVING_SPEED:
      if self.stopped_since_ms is not None:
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

  def held(self, now_ms: float, v_ego: float, a_ego: float) -> str | None:
    """Brake still held during a pause. Returns 'cancel' or None."""
    if v_ego > MOVING_SPEED:
      self.moving_ms += max(0.0, now_ms - self.prev_time_ms)
    if a_ego < PANIC_ACCEL or self.moving_ms > MOVING_TIMEOUT_MS:
      self.end_pause()
      return "cancel"
    return None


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
EXIT_CHIME_HOLD_S = 0.3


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
    val = True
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
_stoplight = {"seen": False, "enabled": False, "gated": False, "red": False, "green": False,
              "lane_red": False, "lane_green": False, "lane_intent": "off", "lane_shape": "", "t": 0.0}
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
    lg_resume.poll_hold_signals()
    if msg is not None:
      sl = msg.stoplightNAP
      _stoplight.update(seen=True, enabled=bool(sl.enabled), gated=bool(sl.gated),
                        red=bool(sl.redLight), green=bool(sl.green),
                        lane_red=bool(getattr(sl, "laneRed", False)),
                        lane_green=bool(getattr(sl, "laneGreen", False)),
                        lane_intent=str(getattr(sl, "laneIntent", "") or "off"),
                        lane_shape=str(getattr(sl, "laneShape", "") or ""),
                        t=time.monotonic())
  except Exception:
    pass


def _stoplight_live() -> bool:
  return (bool(_stoplight["seen"]) and bool(_stoplight["enabled"]) and bool(_stoplight["gated"])
          and time.monotonic() - float(_stoplight["t"]) <= STOPLIGHT_STALE_S)


def red_light_ahead() -> bool:
  """Confirmed red ahead at this stop. Unknown / stale / detector off = False."""
  return _stoplight_live() and bool(_stoplight["red"]) and not bool(_stoplight["green"])


def green_after_red() -> bool:
  """stoplightd saw the red turn green at this stop."""
  return _stoplight_live() and bool(_stoplight["green"])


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


PARK_APPROACH_SPEED = 7.0
PARK_APPROACH_WINDOW_S = 10.0
PARK_STEER_DEG = 100.0
PARK_MATCH_DIST_M = 15.0
PARK_HIGHWAYS = frozenset({
  "service", "track", "living_street", "footway", "path", "pedestrian", "cycleway", "steps", "bridleway",
})
_map = {"seen": False, "alive": False, "valid": False, "db": False, "lat": 0.0, "lon": 0.0,
        "highway": "", "way": 0, "dist": 0.0, "ring": False}


def note_map(sm) -> None:
  """card, once per step: snapshot liveMapDataNAP from card's existing SubMaster."""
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
  if not (_map["seen"] and _map["alive"] and _map["db"]):
    return False
  lat, lon = float(_map["lat"]), float(_map["lon"])
  return math.isfinite(lat) and math.isfinite(lon) and not (lat == 0.0 and lon == 0.0)


def map_parking_or_offroad() -> bool:
  if not map_live():
    return False
  matched = bool(_map["valid"]) and int(_map["way"]) != 0
  if not matched:
    return not bool(_map["ring"])
  if str(_map["highway"]) in PARK_HIGHWAYS:
    return True
  return float(_map["dist"]) > PARK_MATCH_DIST_M


_lead = {"seen": False, "valid": False, "present": False, "vLead": 0.0, "vRel": 0.0, "dRel": 0.0,
         "radar": False, "modelProb": 0.0, "t": 0.0}


def note_lead(sm) -> None:
  """card, once per step: snapshot radarState.leadOne from card's existing SubMaster."""
  try:
    if not bool(sm.seen.get("radarState", False)):
      _lead["seen"] = False
      return
    lead = sm["radarState"].leadOne
    _lead.update(seen=True, valid=bool(sm.valid.get("radarState", False)), present=bool(lead.present),
                 vLead=float(lead.vLead), vRel=float(lead.vRel), dRel=float(lead.dRel),
                 radar=bool(getattr(lead, "radar", False)),
                 modelProb=float(getattr(lead, "modelProb", 0.0) or 0.0),
                 t=time.monotonic())
  except Exception:
    _lead["seen"] = False


def lead_snapshot() -> dict | None:
  """Current lead, or None when radar is missing / stale."""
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


def _held_set_kph(engagement, coop: CoopBrake) -> float:
  kph = float(getattr(engagement, "pedal_speed_kph", 0.0) or 0.0)
  if kph <= 0.0:
    held = getattr(engagement, "_nap_held_max_kph", None)
    if held:
      kph = float(held)
  if kph <= 0.0 and coop.last_set_kph > 0.0:
    kph = float(coop.last_set_kph)
  return kph


def _pause_long(engagement) -> None:
  """Long off, steering stays on, set speed kept."""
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
  engagement._nap_brake_resume = True  # skip 0.5 s engage coast ramp; preserve planner decel
  if hasattr(engagement, "_clear_one_pedal_pause_latch"):
    engagement._clear_one_pedal_pause_latch()
  if hasattr(engagement, "longCtrlEvent"):
    engagement.longCtrlEvent = "pccEnabled"


def _can_resume_long(engagement, pedal_long_allowed: bool, set_kph: float) -> bool:
  return (set_kph > 0.0 and pedal_long_allowed
          and not bool(getattr(engagement, "pedal_unavailable", False)))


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
  fr_release = _flashing_red_track(coop, v_ego, brake)  # EVFlashingRed: below 1 mph, then brake released

  left_blinker = bool(getattr(self, "_nap_left_blinker", False))
  right_blinker = bool(getattr(self, "_nap_right_blinker", False))
  lg_intent = lg_resume.publish_blinker(left_blinker, right_blinker)
  angle = float(getattr(self, "_nap_meas_angle_deg", 0.0) or 0.0)
  gas = bool(getattr(self, "_nap_gas_pressed", False))
  was_long = bool(self.enableLongControl)
  was_paused = coop.paused
  brake_rising = brake and not coop.prev_brake
  set_edge = cruise_buttons == CruiseButtons.MAIN and prev_cruise_buttons != CruiseButtons.MAIN
  result = _ORIG_PROCESS(self, cruise_buttons, prev_cruise_buttons, *args, **kwargs)

  # A standstill SET with the foot off is swallowed by the engagement overlay:
  # long stays off and the stop waits for a gas tap. That pull must not throw
  # away an armed lead / red / stop-sign hold, so the car still follows the
  # lead when it pulls away (a gas tap still wakes it through wait-for-gas).
  swallowed_stop_set = (set_edge and bool(getattr(self, "_nap_resume_wait_gas", False))
                        and not self.enableLongControl)

  if not enabled:
    coop.cancel_auto_resume()
    coop.prev_time_ms = now_ms
    coop.prev_brake = brake
    return result

  coop.track(now_ms, angle)
  coop.track_approach(now_ms, v_ego, angle)
  coop.track_lead(now_ms, v_ego, lead_snapshot())
  if self.enableLongControl and float(self.pedal_speed_kph or 0.0) > 0:
    coop.last_set_kph = float(self.pedal_speed_kph)

  if not self.cruiseEnabled:
    coop.cancel_auto_resume()
    coop.prev_time_ms = now_ms
    coop.prev_brake = brake
    return result

  # Gas always wins during any pause or lead-wait state: cancel auto-resume
  # and stay paused until stalk pull (stalk pull while holding gas is handled
  # natively by PreAPEngagement via set_edge).
  if gas and not set_edge:
    if coop.paused or coop.park_hold or coop._in_lead_wait():
      set_kph = _held_set_kph(self, coop)
      coop.cancel_auto_resume()
      if set_kph > 0.0:
        _set_speed(self, set_kph)
      if not self.enableLongControl and self.enableJustCC:
        self._nap_long_resume_pending = True
    coop.prev_time_ms = now_ms
    coop.prev_brake = brake
    return result

  if was_paused:
    if set_edge or self.enableLongControl or not self.enableJustCC:
      coop.end_pause()
    elif brake:
      _adjust_set_speed(self, cruise_buttons, prev_cruise_buttons, v_ego, speed_units)
      a_ego = float(getattr(self, "_nap_coop_a_ego", 0.0) or 0.0)
      coop.held(now_ms, v_ego, a_ego)
      if not self.enableJustCC or not self.cruiseEnabled:
        coop.end_pause()
    else:
      # Brake released: evaluate consistent lead-only auto-resume gates.
      coop.end_pause()
      set_kph = _held_set_kph(self, coop)
      if set_kph > 0.0:
        _set_speed(self, set_kph)
        self._nap_long_resume_pending = True

      from_stop = v_ego < MOVING_SPEED
      sharp_turn = coop.pause_wheel_deg > EXIT_WHEEL_DEG
      park_hold = from_stop and (map_parking_or_offroad() or coop.stall_pull_in())
      # Departure rule only applies once the car is at the stop (from_stop);
      # a rolling release behind a lead keeps the normal lead-follow auto-resume.
      fr_go = _flashing_red_go(fr_release, v_ego) if v_ego < MOVING_SPEED else ""

      if park_hold:
        coop.park_hold = True
      elif (v_ego <= RESUME_MAX_SPEED and not sharp_turn and coop.lead_confirmed
            and _can_resume_long(self, pedal_long_allowed, set_kph)):
        sign_hold = from_stop and stop_sign_ahead()
        # A flashing red is a stop sign, never a solid-red hold.
        red_hold = from_stop and not sign_hold and red_light_ahead() and not _flashing_red_now()
        stopped_or_closing = from_stop or coop.lead_blocks(now_ms)

        if fr_go == "go":
          # Stop sign / flashing red: below 1 mph then brake released = go (no stopped lead ahead).
          _resume_long(self)
        elif sign_hold and not coop.lead_pulling_away():
          coop.start_sign_hold(set_kph)
        elif red_hold and not coop.lead_pulling_away():
          coop.start_red_hold(set_kph)
        elif stopped_or_closing and not coop.lead_pulling_away():
          coop.start_lead_hold(set_kph)
        elif fr_go == "wait":
          pass  # stop sign / flashing red: released before dropping below 1 mph, stay paused
        else:
          # Rolling behind a moving confirmed lead (or confirmed lead already
          # moving off): wait anti-feathering settle before resuming.
          coop.start_resume_settle(now_ms, set_kph)
      # Otherwise (> 20 mph, sharp turn, or no camera-confirmed lead):
      # stay paused until stalk pull, unless a stop sign / flashing red stop was
      # completed (below 1 mph) and the brake was then released.
      elif fr_go == "go" and not park_hold and not sharp_turn and v_ego <= RESUME_MAX_SPEED and _can_resume_long(self, pedal_long_allowed, set_kph):
        _resume_long(self)
      elif (from_stop and not park_hold and not sharp_turn
            and not coop.lead_confirmed and not stop_sign_ahead() and not _flashing_red_now()):
        if _can_resume_long(self, pedal_long_allowed, set_kph):
          coop.lane_green_hold.try_arm(
            set_kph=set_kph, intent=lg_intent, stoplight_live=_stoplight_live(),
            lane_red=bool(_stoplight["lane_red"]), lane_green=bool(_stoplight["lane_green"]),
            any_green=bool(_stoplight["green"]), lane_intent=str(_stoplight["lane_intent"]),
          )

  elif coop.park_hold:
    if set_edge or self.enableLongControl or not self.enableJustCC or brake or v_ego >= MOVING_SPEED:
      coop.park_hold = False

  elif coop.sign_hold:
    if (set_edge and not swallowed_stop_set) or self.enableLongControl or not self.enableJustCC:
      coop.sign_hold = False
    elif brake:
      coop.sign_hold = False
      a_ego = float(getattr(self, "_nap_coop_a_ego", 0.0) or 0.0)
      if a_ego > PANIC_ACCEL:
        coop.start_pause(angle)
    elif coop.lead_jumped or coop.lead_gone(now_ms) or v_ego > RESUME_MAX_SPEED:
      # Lead disappeared / target jumped / speed exceeded: cancel -> stalk only.
      coop.sign_hold = False
    elif coop.lead_pulling_away():
      set_kph = coop.lead_hold_set_kph or _held_set_kph(self, coop)
      coop.sign_hold = False
      if _can_resume_long(self, pedal_long_allowed, set_kph):
        _set_speed(self, set_kph)
        _resume_long(self)

  elif coop.red_hold:
    if (set_edge and not swallowed_stop_set) or self.enableLongControl or not self.enableJustCC:
      coop.red_hold = False
    elif brake:
      coop.red_hold = False
      a_ego = float(getattr(self, "_nap_coop_a_ego", 0.0) or 0.0)
      if a_ego > PANIC_ACCEL:
        coop.start_pause(angle)
    elif coop.lead_jumped or coop.lead_gone(now_ms) or v_ego > RESUME_MAX_SPEED:
      coop.red_hold = False
    elif coop.lead_pulling_away():
      # Confirmed lead ahead actively pulling away releases red-light hold.
      set_kph = coop.lead_hold_set_kph or _held_set_kph(self, coop)
      coop.red_hold = False
      if _can_resume_long(self, pedal_long_allowed, set_kph):
        _set_speed(self, set_kph)
        _resume_long(self)
    elif v_ego < MOVING_SPEED and green_after_red():
      set_kph = coop.lead_hold_set_kph or _held_set_kph(self, coop)
      coop.red_hold = False
      if coop.lead_confirmed and set_kph > 0.0:
        coop.start_lead_hold(set_kph)
        _set_speed(self, set_kph)

  elif coop.lead_hold:
    if (set_edge and not swallowed_stop_set) or self.enableLongControl or not self.enableJustCC:
      coop.lead_hold = False
    elif brake:
      coop.lead_hold = False
      a_ego = float(getattr(self, "_nap_coop_a_ego", 0.0) or 0.0)
      if a_ego > PANIC_ACCEL:
        coop.start_pause(angle)
    elif coop.lead_jumped or coop.lead_gone(now_ms) or v_ego > RESUME_MAX_SPEED:
      # Lead disappeared / target jumped: cancel -> stay paused until stalk.
      coop.lead_hold = False
    elif coop.lead_pulling_away():
      set_kph = coop.lead_hold_set_kph or _held_set_kph(self, coop)
      coop.lead_hold = False
      if _can_resume_long(self, pedal_long_allowed, set_kph):
        _set_speed(self, set_kph)
        _resume_long(self)

  elif coop.resume_settle_ms is not None:
    if set_edge or self.enableLongControl or not self.enableJustCC:
      coop.clear_resume_settle()
    elif brake:
      coop.clear_resume_settle()
      a_ego = float(getattr(self, "_nap_coop_a_ego", 0.0) or 0.0)
      if a_ego > PANIC_ACCEL:
        coop.start_pause(angle)
    elif coop.lead_jumped or coop.lead_gone(now_ms) or v_ego > RESUME_MAX_SPEED:
      coop.clear_resume_settle()
    elif coop.lead_confirmed and coop.lead_blocks(now_ms) and not coop.lead_pulling_away():
      coop.start_lead_hold(coop.resume_settle_set_kph or _held_set_kph(self, coop))
    elif coop.lead_confirmed and (now_ms - coop.resume_settle_ms + 1e-6 >= RESUME_SETTLE_S * 1000.0):
      set_kph = coop.resume_settle_set_kph or _held_set_kph(self, coop)
      coop.clear_resume_settle()
      if _can_resume_long(self, pedal_long_allowed, set_kph):
        _set_speed(self, set_kph)
        _resume_long(self)

  elif coop.lane_green_hold.active:
    if (set_edge and not swallowed_stop_set) or self.enableLongControl or not self.enableJustCC:
      coop.lane_green_hold.reset("driver_or_state")
    elif brake:
      coop.lane_green_hold.reset("brake")
      a_ego = float(getattr(self, "_nap_coop_a_ego", 0.0) or 0.0)
      if a_ego > PANIC_ACCEL:
        coop.start_pause(angle)
    elif v_ego >= MOVING_SPEED or stop_sign_ahead() or _flashing_red_now():
      coop.lane_green_hold.reset("scene_changed")
    else:
      act = coop.lane_green_hold.step(
        now_ms=now_ms, intent=lg_intent, stoplight_live=_stoplight_live(),
        lane_green=bool(_stoplight["lane_green"]),
        lane_intent=str(_stoplight["lane_intent"]),
        lane_shape=str(_stoplight["lane_shape"]),
        lead_confirmed=coop.lead_confirmed,
      )
      if act == "go":
        set_kph = coop.lane_green_hold.set_kph or _held_set_kph(self, coop)
        if _can_resume_long(self, pedal_long_allowed, set_kph):
          _set_speed(self, set_kph)
          _resume_long(self)

  elif (brake and self.cruiseEnabled and self.enableJustCC and not self.enableLongControl
        and (was_long
             or (brake_rising and (bool(getattr(self, "_nap_long_resume_pending", False))
                                   or bool(getattr(self, "_one_pedal_pause_latched", False)))))):
    # Brake dropped long, or pressed after a prior gas/brake pause (consistent
    # across any entry speed — release decides whether to auto-resume).
    a_ego = float(getattr(self, "_nap_coop_a_ego", 0.0) or 0.0)
    set_kph = _held_set_kph(self, coop)
    if a_ego > PANIC_ACCEL and set_kph > 0.0:
      coop.last_set_kph = set_kph
      coop.start_pause(angle)
      if float(getattr(self, "pedal_speed_kph", 0.0) or 0.0) <= 0.0:
        self.pedal_speed_kph = set_kph

  elif (set_edge and brake and v_ego < LAUNCH_MAX_SPEED and pedal_long_allowed
        and self.cruiseEnabled and self.enableJustCC and not self.enableLongControl
        and not self.pending_enable and not bool(getattr(self, "pedal_unavailable", False))):
    # Stalk engage at a stop with the brake held: arm the co-op pause.
    kph = coop.last_set_kph or launch_default_kph(speed_units)
    _set_speed(self, kph)
    _pause_long(self)
    coop.start_pause(angle, launch=True)

  coop.prev_time_ms = now_ms
  coop.prev_brake = brake
  return result


def _update_preap(cs, can_parsers):
  ret = _ORIG_UPDATE(cs, can_parsers)
  engagement = getattr(cs, "engagement", None)
  if engagement is not None:
    try:
      engagement._nap_coop_a_ego = float(getattr(ret, "aEgo", 0.0) or 0.0)
    except Exception:
      pass
    cs.enableLongControl = engagement.enableLongControl
    cs.enableJustCC = engagement.enableJustCC
    cs.pedal_speed_kph = engagement.pedal_speed_kph
    try:
      ret.enableLongControl = bool(engagement.enableLongControl)
    except Exception:
      pass
    coop = _coop_for(engagement)
    if (bool(getattr(engagement, "_nap_gas_pressed", False))
        and not engagement.enableLongControl
        and (coop.paused or coop.park_hold or coop._in_lead_wait())):
      coop.cancel_auto_resume()
    if (coop.paused or coop._in_lead_wait()) and engagement.cruiseEnabled and not engagement.enableLongControl:
      try:
        if nap_use_pedal() and float(engagement.pedal_speed_kph or 0.0) > 0:
          ret.cruiseState.speed = float(engagement.pedal_speed_kph) * CV.KPH_TO_MS
      except Exception:
        pass
  return ret


def nap_use_pedal() -> bool:
  try:
    from opendbc.car.tesla.preap.nap_conf import nap_conf
    return bool(nap_conf.use_pedal)
  except Exception:
    return True


# ---------------------------------------------------------------------------
# Brake/lead resume handoff: skip the 0.5 s engage coast ramp and, when the
# planner requests deceleration (accel < 0), seed VirtualDAS from decel
# instead of jumping up to coasting.
# ---------------------------------------------------------------------------
BRAKE_RESUME_FLAG_S = 1.0

_ctrl_hook_installed = False
_ORIG_CTRL_UPDATE = None


def _driver_brake(CS) -> bool:
  return bool(getattr(CS, "real_brake_pressed", False)) or bool(
    getattr(getattr(CS, "out", None), "driverBrakeApplied", False))


def _long_update_brake_resume(self, CC, CS, frame, tesla_can, can_bus_party, now_nanos=0):
  now = (now_nanos / 1e9) if now_nanos else time.monotonic()
  engagement = getattr(CS, "engagement", None)
  gas = bool(getattr(CS.out, "gasPressed", False))
  brake = _driver_brake(CS)
  long_on = bool(getattr(CS, "cruiseEnabled", False)) and bool(getattr(CS, "enableLongControl", False))

  seed_decel = None
  if engagement is not None and bool(getattr(engagement, "_nap_brake_resume", False)):
    t_flag = float(getattr(engagement, "_nap_brake_resume_t", 0.0) or 0.0)
    if t_flag == 0.0:
      engagement._nap_brake_resume_t = now
      t_flag = now
    if long_on and not gas and not brake:
      self.gas_long_handoff_pending = True
      # Keep _nap_brake_resume armed until the 50 Hz ACQUIRE frame (frame % 2 == 0)
      # consumes it, so a 100 Hz odd frame does not drop the decel seed.
      if frame % 2 == 0:
        engagement._nap_brake_resume = False
        engagement._nap_brake_resume_t = 0.0
        a_req = float(getattr(getattr(CC, "actuators", None), "accel", 0.0) or 0.0)
        if math.isfinite(a_req) and a_req < 0.0:
          a_ego = float(getattr(CS.out, "aEgo", 0.0) or 0.0)
          seed_decel = max(a_req, min(0.0, a_ego)) if math.isfinite(a_ego) else a_req
    elif now - t_flag > BRAKE_RESUME_FLAG_S:
      engagement._nap_brake_resume = False
      engagement._nap_brake_resume_t = 0.0

  if seed_decel is None or not hasattr(self, "vdas"):
    return _ORIG_CTRL_UPDATE(self, CC, CS, frame, tesla_can, can_bus_party, now_nanos)

  # On brake-resume ACQUIRE while planner wants deceleration, prevent
  # carcontroller.py's zero_torque_di / commanded_accel=0.0 seed from jumping
  # the pedal up to coasting.
  orig_reset = self.vdas.reset
  raw_di = float(getattr(CS, "pedal_interceptor_value", 0.0) or 0.0)

  def _decel_seeded_reset(measured_accel=0.0, commanded_accel=0.0, pedal_di_init=0.0, preserve_grade=False):
    di_init = min(float(pedal_di_init), raw_di)
    self.prev_pedal_di = di_init
    return orig_reset(
      measured_accel=measured_accel,
      commanded_accel=seed_decel,
      pedal_di_init=di_init,
      preserve_grade=preserve_grade,
    )

  self.vdas.reset = _decel_seeded_reset
  try:
    return _ORIG_CTRL_UPDATE(self, CC, CS, frame, tesla_can, can_bus_party, now_nanos)
  finally:
    self.vdas.reset = orig_reset


def install_brake_resume_hook() -> None:
  global _ctrl_hook_installed, _ORIG_CTRL_UPDATE
  if _ctrl_hook_installed:
    return
  from opendbc.car.tesla.preap.carcontroller import PreAPLongController
  _ORIG_CTRL_UPDATE = PreAPLongController.update
  PreAPLongController.update = _long_update_brake_resume
  _ctrl_hook_installed = True


def uninstall_brake_resume_hook() -> None:
  global _ctrl_hook_installed
  if not _ctrl_hook_installed:
    return
  from opendbc.car.tesla.preap.carcontroller import PreAPLongController
  PreAPLongController.update = _ORIG_CTRL_UPDATE
  _ctrl_hook_installed = False



# --- EVFlashingRed: stop-sign / flashing-red departure -------------------------
_fr_params = None


def _fr_enabled() -> bool:
  global _fr_params
  try:
    from openpilot.selfdrive.ev.flashing_red import departure as dep
    if _fr_params is None:
      from openpilot.common.params import Params
      _fr_params = Params()
    return dep.enabled(_fr_params)
  except Exception:
    return False


def _flashing_red_now() -> bool:
  try:
    from openpilot.selfdrive.ev.flashing_red import departure as dep
    return _fr_enabled() and dep.flashing_confirmed(_fr_params)
  except Exception:
    return False


def _flashing_red_track(coop, v_ego: float, brake: bool) -> bool:
  try:
    from openpilot.selfdrive.ev.flashing_red.departure import StopDeparture
    tr = getattr(coop, "_fr_departure", None)
    if tr is None:
      tr = coop._fr_departure = StopDeparture()
    return bool(tr.update(v_ego, brake))
  except Exception:
    return False


def _flashing_red_go(qualified_release: bool, v_ego: float) -> str:
  """"" (not a stop sign / flashing red, or feature off), "go", or "wait"."""
  try:
    if not _fr_enabled():
      return ""
    if not (stop_sign_ahead() or _flashing_red_now()):
      return ""
    if not qualified_release:
      return "wait"
    # A confirmed lead stopped / closing ahead still holds: follow it when it pulls away.
    lead = lead_snapshot()
    if lead is not None and bool(lead.get("present")) and float(lead.get("modelProb", 0.0) or 0.0) >= LEAD_CONFIRM_PROB \
        and float(lead.get("vLead", 0.0)) < LEAD_MOVING_MPS:
      return "wait"
    from openpilot.selfdrive.ev.flashing_red import departure as dep
    dep.publish_departed(_fr_params)
    return "go"
  except Exception:
    return ""


def install_coop_braking() -> None:
  """Wrap the patched Pre-AP engagement. Call after install_blinker_lat_pause()."""
  global _installed, _ORIG_PROCESS, _ORIG_UPDATE, _update_wrapper
  from opendbc.car.tesla.preap.engagement import PreAPEngagement

  install_brake_resume_hook()
  if _installed:
    return
  _ORIG_PROCESS = PreAPEngagement.process_buttons
  from opendbc.car.tesla import carstate as tesla_carstate
  _ORIG_UPDATE = tesla_carstate.update_preap
  PreAPEngagement.process_buttons = _process_buttons
  tesla_carstate.update_preap = _update_preap
  _installed = True
  _update_wrapper = _update_preap
  install_brake_resume_hook()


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
