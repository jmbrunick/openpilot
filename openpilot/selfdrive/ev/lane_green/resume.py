"""First-in-line (no-lead) lane-specific green light auto-resume state machine.

Lives in card alongside coop_braking.py, invoked through a small hook.
The ding fallback (stoplightNAP.green / chime) NEVER triggers motion; only a
strict stoplightNAP.laneGreen that matches the live blinker intent can resume.
"""
from __future__ import annotations

import json
import time
from typing import Any

from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.ev.lane_green import state as lg_state

MAX_CROSS_WAIT_S = 4.0       # bounded wait if model/radar/obstacle holds after green; then stay paused
STALE_GRACE_S = 0.75         # tolerate a brief stoplight hiccup without killing an armed hold
LEAD_CONFIRM_CANCEL_S = 0.50 # momentary crossing-traffic lead_confirmed holds rather than killing immediately
MODEL_STALE_S = 1.5
MODEL_HARD_STOP_A = -0.8     # real model stop request (excludes ~ -0.15 standstill idle bias)
OBSTACLE_STALE_S = 1.5
RADAR_STALE_S = 1.0
UNCONFIRMED_PATH_D_M = 12.0  # nearby unconfirmed vehicle in our path -> not "no lead"
UNCONFIRMED_PATH_Y_M = 1.8
RADAR_GHOST_PROB = 0.25      # stationary radar-only clutter (e.g. n1743 6.5m prob=0.0)
RADAR_GHOST_V_MS = 0.6
CROSS_RADAR_D_M = 22.0       # crossing vehicle in intersection -> hold
CROSS_RADAR_VLAT_MS = 1.0

_model = {"seen": False, "should_stop": False, "a_des": 0.0, "t": 0.0}
_model_sock = None
_obstacle = {"seen": False, "active": False, "t": 0.0}
_obstacle_sock = None
_radar_all: dict = {"seen": False, "valid": False, "leads": (), "t": 0.0}
_blinker_pub: dict[str, Any] = {"intent": None, "t": -1e9}
_params = None


def _get_params():
  global _params
  if _params is None:
    try:
      from openpilot.common.params import Params
      _params = Params()
    except Exception:
      return None
  return _params


def enabled() -> bool:
  p = _get_params()
  return lg_state.enabled(p) if p is not None else True


def publish_blinker(left: bool, right: bool, now: float | None = None) -> str:
  """Publish blinker intent for stoplightd only on change (or periodic refresh while non-off)."""
  intent = lg_state.blinker_intent(left, right)
  t = time.monotonic() if now is None else float(now)
  prev = _blinker_pub["intent"]
  if intent != prev or (intent != "off" and t - float(_blinker_pub["t"]) >= lg_state.BLINKER_REFRESH_S):
    p = _get_params()
    if p is not None:
      lg_state.write_blinker(p, intent, t)
    _blinker_pub["intent"] = intent
    _blinker_pub["t"] = t
  return intent


def note_radar_all(sm) -> None:
  """Snapshot radarState leadOne + leadTwo from card's existing SubMaster."""
  try:
    if not bool(sm.seen.get("radarState", False)):
      _radar_all["seen"] = False
      return
    rs = sm["radarState"]
    leads = []
    for attr in ("leadOne", "leadTwo"):
      ld = getattr(rs, attr, None)
      if ld is not None and bool(getattr(ld, "present", False)):
        leads.append((
          float(getattr(ld, "dRel", 999.0)),
          float(getattr(ld, "yRel", 0.0)),
          float(getattr(ld, "vLead", 0.0)),
          float(getattr(ld, "vLat", 0.0)),
          float(getattr(ld, "modelProb", 0.0) or 0.0),
          bool(getattr(ld, "radar", False)),
        ))
    _radar_all.update(seen=True, valid=bool(sm.valid.get("radarState", False)),
                      leads=tuple(leads), t=time.monotonic())
  except Exception:
    _radar_all["seen"] = False


def poll_hold_signals() -> None:
  """Read drivingModelData.action.shouldStop and pathObstacleNAP via conflated sockets."""
  global _model_sock, _obstacle_sock
  try:
    import openpilot.cereal.messaging as messaging
    if _model_sock is None:
      _model_sock = messaging.sub_sock("drivingModelData", conflate=True)
    msg = messaging.recv_one_or_none(_model_sock)
    if msg is not None:
      dmd = msg.drivingModelData
      _model.update(seen=True, should_stop=bool(dmd.action.shouldStop),
                    a_des=float(getattr(dmd.action, "desiredAcceleration", -1.0)),
                    t=time.monotonic())
  except Exception:
    pass
  try:
    import openpilot.cereal.messaging as messaging
    if _obstacle_sock is None:
      _obstacle_sock = messaging.sub_sock("pathObstacleNAP", conflate=True)
    msg = messaging.recv_one_or_none(_obstacle_sock)
    if msg is not None:
      ob = msg.pathObstacleNAP
      active = bool(getattr(ob, "active", False) or getattr(ob, "chime", False))
      _obstacle.update(seen=True, active=active, t=time.monotonic())
  except Exception:
    pass


def unconfirmed_vehicle_in_path(now: float | None = None) -> bool:
  """True if radar/vision sees a nearby vehicle in our path (even if unconfirmed).

  Excludes stationary radar-only ghost returns (radar=True, modelProb < 0.25, |vLead| < 0.6),
  matching coop_braking's clear-visibility stationary clutter guard.
  """
  t = time.monotonic() if now is None else float(now)
  if not (_radar_all["seen"] and _radar_all["valid"]) or (t - float(_radar_all["t"]) > RADAR_STALE_S):
    return False
  for d_rel, y_rel, v_lead, _v_lat, prob, is_radar in _radar_all["leads"]:
    if 0.0 <= d_rel < UNCONFIRMED_PATH_D_M and abs(y_rel) < UNCONFIRMED_PATH_Y_M:
      if is_radar and prob < RADAR_GHOST_PROB and abs(v_lead) < RADAR_GHOST_V_MS:
        continue
      return True
  return False


def cross_traffic_hold_reason(now: float | None = None) -> str:
  """Return a non-empty reason to hold at green, or '' when clear."""
  t = time.monotonic() if now is None else float(now)
  if unconfirmed_vehicle_in_path(t):
    return "vehicle_in_path"
  if _radar_all["seen"] and _radar_all["valid"] and (t - float(_radar_all["t"]) <= RADAR_STALE_S):
    for d_rel, _y_rel, _v_lead, v_lat, _prob, _radar in _radar_all["leads"]:
      if 0.0 <= d_rel < CROSS_RADAR_D_M and abs(v_lat) >= CROSS_RADAR_VLAT_MS:
        return "radar_crossing"
  if _obstacle["seen"] and _obstacle["active"] and (t - float(_obstacle["t"]) <= OBSTACLE_STALE_S):
    return "path_obstacle"
  if (_model["seen"] and _model["should_stop"]
      and float(_model.get("a_des", -1.0)) <= MODEL_HARD_STOP_A
      and (t - float(_model["t"]) <= MODEL_STALE_S)):
    return "model_should_stop"
  return ""


def _log(event: str, **fields) -> None:
  try:
    rec = {"ev": event, **fields}
    # errorLogMessage always reaches qlog (same pattern as curvemax in card.py).
    cloudlog.error("lanegreen " + json.dumps(rec, separators=(",", ":")))
  except Exception:
    pass


class LaneGreenHold:
  """Armed first-in-line hold waiting for our own lane's red -> green transition."""

  def __init__(self) -> None:
    self.active: bool = False
    self.set_kph: float = 0.0
    self.intent: str = "off"
    self.wait_since_ms: float | None = None
    self.stale_since_ms: float | None = None
    self.lead_since_ms: float | None = None
    self.need_fresh_red: bool = False
    self.last_reason: str = ""

  def reset(self, reason: str = "") -> None:
    if self.active and reason:
      _log("cancel", why=reason, intent=self.intent)
    self.active = False
    self.set_kph = 0.0
    self.wait_since_ms = None
    self.stale_since_ms = None
    self.lead_since_ms = None
    self.need_fresh_red = False
    self.last_reason = reason

  def try_arm(self, *, set_kph: float, intent: str, stoplight_live: bool,
              lane_red: bool, lane_green: bool, any_green: bool,
              lane_intent: str, now: float | None = None) -> bool:
    """Arm on brake release at a fresh red when first in line (no lead).

    Note: for left turns, any_green (through lanes green while our left arrow is
    still red, e.g. n1743 between 17:44:52 and 17:45:27) must NOT block arming
    when lane_red is True and lane_green is False.
    """
    if not enabled():
      return False
    if intent not in ("off", "left"):
      return False
    if not (stoplight_live and lane_red and not lane_green):
      return False
    if intent == "off" and any_green:
      return False
    if lane_intent and lane_intent != intent:
      return False
    if unconfirmed_vehicle_in_path(now):
      _log("skip_arm", why="vehicle_in_path", intent=intent)
      return False
    if float(set_kph) <= 0.0:
      return False
    self.active = True
    self.set_kph = float(set_kph)
    self.intent = intent
    self.wait_since_ms = None
    self.stale_since_ms = None
    self.lead_since_ms = None
    self.need_fresh_red = False
    self.last_reason = "armed"
    _log("arm", intent=intent, set_kph=round(self.set_kph, 1))
    return True

  def step(self, *, now_ms: float, intent: str, stoplight_live: bool,
           lane_green: bool, lane_intent: str, lane_shape: str,
           lead_confirmed: bool = False, now: float | None = None) -> str:
    """Returns 'go', 'hold', or 'cancel'."""
    if not self.active:
      return "cancel"
    if not enabled():
      self.reset("disabled")
      return "cancel"
    if intent not in ("off", "left"):
      self.reset(f"intent:{intent}")
      return "cancel"
    if intent != self.intent:
      # Blinker toggled between off and left while waiting: require a fresh
      # non-green frame for the new intent so a stale latched green can never release.
      self.intent = intent
      self.wait_since_ms = None
      self.need_fresh_red = True
    if lead_confirmed:
      if self.lead_since_ms is None:
        self.lead_since_ms = float(now_ms)
      elif (float(now_ms) - self.lead_since_ms) >= LEAD_CONFIRM_CANCEL_S * 1000.0:
        self.reset("lead_appeared")
        return "cancel"
      return "hold"
    self.lead_since_ms = None
    if not stoplight_live:
      if self.stale_since_ms is None:
        self.stale_since_ms = float(now_ms)
      elif (float(now_ms) - self.stale_since_ms) >= STALE_GRACE_S * 1000.0:
        self.reset("stoplight_stale")
        return "cancel"
      return "hold"
    self.stale_since_ms = None
    if lane_intent != intent:
      self.wait_since_ms = None
      return "hold"
    if not lane_green:
      self.need_fresh_red = False
      self.wait_since_ms = None
      return "hold"
    if self.need_fresh_red:
      return "hold"
    # Strict shape sanity double-check (defense in depth).
    if intent == "off" and lane_shape != "round":
      return "hold"
    if intent == "left" and lane_shape != "left":
      return "hold"

    hold_why = cross_traffic_hold_reason(now)
    if hold_why:
      if self.wait_since_ms is None:
        self.wait_since_ms = float(now_ms)
        _log("wait", why=hold_why, intent=intent, shape=lane_shape)
      elif (float(now_ms) - self.wait_since_ms) >= MAX_CROSS_WAIT_S * 1000.0:
        self.reset(f"timeout:{hold_why}")
        return "cancel"
      return "hold"

    self.active = False
    self.wait_since_ms = None
    self.last_reason = f"go:{lane_shape}"
    p = _get_params()
    if p is not None:
      lg_state.write_launch(p, now)
    _log("go", intent=intent, shape=lane_shape, set_kph=round(self.set_kph, 1))
    return "go"
