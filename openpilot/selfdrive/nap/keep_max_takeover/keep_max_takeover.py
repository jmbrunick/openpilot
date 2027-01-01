"""Remember Pre-AP MAX across a driver wheel takeover.

The takeover still ends steering and speed control. Only the driver's next
stalk-initiated start restores MAX; nothing here engages or resumes control.
"""

from __future__ import annotations

import copy
import functools
import math
from dataclasses import dataclass

from opendbc.can.parser import MAX_BAD_COUNTER
from opendbc.car import Bus, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.tesla.values import CruiseButtons

REJECT_ERRORS = (
  "EAC_ERROR_HIGH_ANGLE_REQ",
  "EAC_ERROR_HIGH_ANGLE_RATE_REQ",
  "EAC_ERROR_HIGH_ANGLE_SAFETY",
  "EAC_ERROR_HIGH_ANGLE_RATE_SAFETY",
)
_installed = False


def _valid_speed(value) -> float | None:
  try:
    v = float(value)
  except (TypeError, ValueError):
    return None
  return v if math.isfinite(v) and 0.0 < v < 255.0 else None


@dataclass
class Memory:
  live: bool = False
  fault: bool = False
  driver_takeover: bool = False
  map_hold: object = None
  saved: float | None = None
  saved_map: object = None
  rearmed: bool = False
  restore_pending: float | None = None
  restore_map: object = None
  steering_ended: bool = False

  def clear(self):
    self.saved = None
    self.saved_map = None
    self.rearmed = False
    self.restore_pending = None
    self.restore_map = None


def _mem(eng) -> Memory:
  m = getattr(eng, "_ev_takeover_max", None)
  if m is None:
    m = Memory()
    eng._ev_takeover_max = m
  return m


def sensor_state(cs, can_parsers) -> tuple[bool, bool]:
  """Return (fault, driver hands-on). Fault wins if both occur in one batch."""
  try:
    from opendbc.car.tesla.preap.nap_conf import nap_conf

    chassis = can_parsers[Bus.chassis]
    epas = chassis.vl["EPAS_sysStatus"]
    status_defs = cs.can_defines["EPAS_sysStatus"]["EPAS_eacStatus"]
    error_defs = cs.can_defines["EPAS_sysStatus"]["EPAS_eacErrorCode"]
    fault = False
    hands = int(epas["EPAS_handsOnLevel"]) >= 2
    batch = chassis.vl_all["EPAS_sysStatus"] if hasattr(chassis, "vl_all") else {}

    def samples(name):
      values = list(batch[name]) if name in batch else []
      values.append(epas[name])
      return values

    statuses = samples("EPAS_eacStatus")
    errors = samples("EPAS_eacErrorCode")
    for status, error in zip(statuses, errors, strict=False):
      name = status_defs.get(int(status))
      err = error_defs.get(int(error))
      if name in ("EAC_FAULT", "SNA"):
        fault = True
      if name == "EAC_INHIBITED" and err in REJECT_ERRORS:
        fault = True
    for torque in samples("EPAS_torsionBarTorque"):
      t = float(torque)
      if not math.isfinite(t) or not -20.5 < t < 4094 * 0.01 - 20.5:
        fault = True

    # Read-only freshness check. CarInterface's canValid also covers every
    # other message and is checked by the card wrapper.
    states = getattr(chassis, "message_states", None)
    if states is not None:
      epas_state = states.get(880)
      if epas_state is not None and (not epas_state.valid(chassis._last_update_nanos, chassis.bus_timeout) or epas_state.counter_fail >= MAX_BAD_COUNTER):
        fault = True

    di = chassis.vl["DI_state"]["DI_cruiseState"]
    if cs.can_defines["DI_state"]["DI_cruiseState"].get(int(di)) == "FAULT":
      fault = True
    speed = float(chassis.vl["ESP_B"]["ESP_vehicleSpeed"])
    if not math.isfinite(speed) or speed < 0.0 or speed >= 655.35 - 0.001:
      fault = True

    factor = float(nap_conf.pedal_factor)
    if not math.isfinite(factor) or abs(factor) <= 1e-6:
      fault = True
    if bool(getattr(cs.engagement, "pedal_unavailable", False)):
      fault = True
    return fault, hands
  except Exception:
    # Unknown sensor state must never preserve a cruise speed.
    return True, False


def _vehicle_blocked(ret) -> bool:
  return bool(ret.doorOpen or ret.seatbeltUnlatched or ret.gearShifter != structs.CarState.GearShifter.drive or ret.accFaulted or ret.steerFaultPermanent)


def _restore_engagement(eng, m: Memory) -> None:
  speed = float(m.saved)
  eng.pedal_speed_kph = speed
  eng._nap_held_max_kph = speed
  eng._nap_set_take_speed_now = False
  if eng.enableLongControl:
    eng._nap_set_resume_long = True
  coop = getattr(eng, "_nap_coop_brake", None)
  if coop is not None and hasattr(coop, "last_set_kph"):
    coop.last_set_kph = speed
  m.restore_pending = speed
  m.restore_map = m.saved_map
  m.saved = None
  m.saved_map = None


def install_keep_max_takeover() -> None:
  global _installed
  if _installed:
    return
  from opendbc.car.tesla import carstate as tesla_carstate
  from opendbc.car.tesla.preap.engagement import PreAPEngagement
  from opendbc.car.tesla.preap.nap_conf import nap_conf
  from openpilot.selfdrive.car import card as card_mod

  orig_update = tesla_carstate.update_preap
  orig_steer = PreAPEngagement.handle_steering_disengage
  orig_buttons = PreAPEngagement.process_buttons
  orig_card = card_mod.Car._update_preap_map_cruise

  @functools.wraps(orig_steer)
  def steering(self, steering_disengage, lat_full_control=True):
    m = getattr(self, "_ev_takeover_max", None)
    if m is None or not m.live:
      return orig_steer(self, steering_disengage, lat_full_control)
    was_on = bool(self.cruiseEnabled)
    before = None
    before_map = None
    if was_on:
      if m.saved is not None:
        # Another takeover while re-engaged at a stop, still waiting to start.
        before, before_map = m.saved, m.saved_map
      else:
        if m.map_hold is not None:
          before_map = m.map_hold
          sticky = getattr(before_map, "sticky_set_kph", None)
          before = _valid_speed(getattr(before_map, "held_max_kph", None))
          if before is None:
            before = _valid_speed(sticky)
        if before is None:
          before = _valid_speed(self.pedal_speed_kph) or _valid_speed(getattr(self, "_nap_held_max_kph", None))
    result = orig_steer(self, steering_disengage, lat_full_control)
    if was_on and not self.cruiseEnabled:
      m.clear()
      m.steering_ended = True
      if not m.fault and m.driver_takeover and before is not None and nap_conf.use_pedal:
        m.saved = before
        m.saved_map = copy.copy(before_map) if before_map is not None else None
      m.map_hold = None
    return result

  @functools.wraps(orig_buttons)
  def buttons(self, cruise_buttons, prev_cruise_buttons, *args, **kwargs):
    m = getattr(self, "_ev_takeover_max", None)
    if m is None or not m.live:
      return orig_buttons(self, cruise_buttons, prev_cruise_buttons, *args, **kwargs)
    was_long = bool(self.enableLongControl)
    was_on = bool(self.cruiseEnabled)
    result = orig_buttons(self, cruise_buttons, prev_cruise_buttons, *args, **kwargs)
    if m.saved is not None:
      canceled = any(be.pressed and be.type == structs.CarState.ButtonEvent.Type.cancel for be in (result or []))
      if cruise_buttons == CruiseButtons.CANCEL and prev_cruise_buttons != CruiseButtons.CANCEL:
        # A driver cancel forgets MAX even while already disengaged.
        canceled = canceled or not was_on
      if canceled:
        m.clear()
      elif self.enableLongControl and not was_long:
        _restore_engagement(self, m)
      elif self.cruiseEnabled:
        m.rearmed = True
      elif was_on:
        m.clear()
    elif m.restore_pending is not None and was_on and not self.cruiseEnabled:
      m.clear()
    return result

  @functools.wraps(orig_update)
  def update(cs, can_parsers):
    eng = getattr(cs, "engagement", None)
    if eng is None:
      return orig_update(cs, can_parsers)
    m = _mem(eng)
    if m.saved is not None and m.rearmed and not eng.cruiseEnabled:
      m.clear()  # card canceled the partially re-engaged session
    m.steering_ended = False
    m.fault, m.driver_takeover = sensor_state(cs, can_parsers)
    was_on = bool(eng.cruiseEnabled)
    had_saved = m.saved is not None
    m.live = True
    try:
      ret = orig_update(cs, can_parsers)
    finally:
      m.live = False

    fault, _ = sensor_state(cs, can_parsers)
    fault = fault or m.fault or _vehicle_blocked(ret) or bool(ret.pedalAuthorityFailed)

    # Stopped cars complete an armed stalk resume later, on a gas touch.
    # The steering/button wrappers above cover process_buttons; the later
    # standstill completion is covered here.
    if m.saved is not None and eng.enableLongControl:
      if not fault:
        _restore_engagement(eng, m)
    if fault:
      if m.restore_pending is not None:
        eng._nap_set_resume_long = False
        eng._nap_set_take_speed_now = bool(eng.enableLongControl)
        eng._nap_held_max_kph = None
      m.clear()
      if not eng.cruiseEnabled:
        m.map_hold = None
    elif m.saved is not None and not eng.cruiseEnabled:
      if had_saved and was_on and not m.steering_ended:
        m.clear()
    elif m.saved is not None and eng.cruiseEnabled:
      m.rearmed = True

    if m.restore_pending is not None:
      speed = m.restore_pending
      eng.pedal_speed_kph = speed
      eng._nap_held_max_kph = speed
      cs.pedal_speed_kph = speed
      if eng.enableLongControl and nap_conf.use_pedal:
        ret.cruiseState.speed = speed * CV.KPH_TO_MS
    return ret

  @functools.wraps(orig_card)
  def card_update(self, CS):
    eng = self._preap_engagement()
    m = getattr(eng, "_ev_takeover_max", None) if eng is not None else None
    if m is None:
      return orig_card(self, CS)
    can_ok = bool(getattr(CS, "canValid", True))
    if not can_ok:
      if m.restore_pending is not None:
        self._map_hold.reset()
        eng._nap_set_resume_long = False
        eng._nap_set_take_speed_now = True
        eng._nap_held_max_kph = None
      m.clear()
      m.map_hold = None

    if m.restore_pending is not None:
      from openpilot.selfdrive.mapd.map_speed_policy import MapCruiseHold

      speed = float(m.restore_pending)
      hold = copy.copy(m.restore_map) if m.restore_map is not None else MapCruiseHold()
      hold.held_max_kph = speed
      hold.last_raw_kph = speed
      self._map_hold = hold
      eng._nap_held_max_kph = speed
      if bool(getattr(CS, "enableLongControl", False)):
        eng._nap_set_resume_long = True
      eng._nap_set_take_speed_now = False
      m.restore_pending = None
      m.restore_map = None

    result = orig_card(self, CS)
    if CS.cruiseState.enabled and (CS.enableLongControl or self._map_hold.held_max_kph is not None) and m.saved is None:
      m.map_hold = copy.copy(self._map_hold)
    elif not CS.cruiseState.enabled:
      m.map_hold = None
    return result

  PreAPEngagement.handle_steering_disengage = steering
  PreAPEngagement.process_buttons = buttons
  tesla_carstate.update_preap = update
  card_mod.Car._update_preap_map_cruise = card_update
  _installed = True
