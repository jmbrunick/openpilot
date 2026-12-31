"""Keep Pre-AP cruiseEnabled while a blinker lamp pauses lateral.

opendbc's handle_steering_disengage tears down the FSM on hands-on ≥ 2.
That drop is EventName.pcmDisable — Pre-AP HUD "Steering Disengaged".
GTW lamp bits flash, so BlinkerLateralHold latches turn-active through
those gaps. During that turn we have already released steering, so a
wheel input must not drop cruiseEnabled. After ~1s of continuous dark,
keep that suppression until torque is released so a finishing hand-steer
does not fully disengage NAP. Stalk cancel / door / reverse (gear
out of Drive) still full-teardown via hard_cancel_session so panda's
cruise latch can re-arm.

A latched *driver turn* (not ALC tip/keep-alive) does **not** drop
longitudinal. enableLongControl stays true; lead/map braking and accel
apply through the turn. Brake still uses the silent long pause:
enableLongControl=False, cruiseEnabled stays, held MAX remembered.
After a brake pause, one stalk SET restores long (skipped double-pull
first-pull) and keeps the held MAX. At a stop, that SET arms resume
but does not take long until a light throttle. A second SET in the
double-pull window forgets sticky and takes posted (maps on + known)
or current traveled speed (maps off / unknown posted). From fully off
in pedal mode, one rolling pull (foot off, brake not held) is that
same lat+long take-speed-now engage. A stop with the foot off arms
wait-for-gas instead of rolling. No-pedal mode still double-pulls.
Tip ALC was already not a driver turn and never used the long-pause path.

card.py imports tesla.carstate (binding update_preap) before this install.
Patch both the source module and that imported name, or the live path
never sets _nap_* lamps/stalk and a faster corner still full-cancels.

ALC keep-alive flashes are not a driver turn: do not latch turn-active,
do not drop long, and do not tear down cruise. DAS_bodyControls
turn-indicator TX stays in teslacan / carcontroller from CC.leftBlinker;
this helper does not touch it.

This follows the same install-from-card pattern as preap_body_controls.

Panda tesla_preap still has its own hands-on >= 2 path. Matching flash-latch
in tesla_preap.h keeps controls_allowed; selfdrived also hides the
controlsMismatch that would otherwise full-cancel after 2s.
"""

import time

from opendbc.car.tesla.preap.lat_yield import encode_hands_stash
from openpilot.common.constants import CV
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib.blinker_lateral_pause import (
  BlinkerLateralHold,
  DT_CTRL,
  blinker_turn_blocks_steering_disengage,
)
from openpilot.selfdrive.controls.lib.lane_change_nudge import (
  EmergencyYankTracker,
  is_emergency_yank,
)
from openpilot.selfdrive.controls.lib.driver_lateral_handoff import (
  PARAM_DRIVER_LAT_HANDOFF,
  PREAP_FINGERPRINT,
  DriverLateralHandoff,
  handoff_enabled,
)

_ORIG_HANDLE = None
_ORIG_UPDATE = None
_ORIG_PROCESS = None
_ORIG_DROP = None
_ORIG_CHECK = None
_ORIG_KICK = None
_installed = False

# Same floor as controlsd lat standstill: abs(vEgo) <= max(minSteerSpeed, 0.3).
# Pre-AP minSteerSpeed is 0, so 0.3 m/s (~0.7 mph) is "at a stop."
RESUME_STANDSTILL_V_EGO = 0.3
# Stock interceptor / DI gasPressed is DI > 2. One-Pedal pause is slightly
# more sensitive so a light tip-in latches; keep a tiny deadzone above coast.
# Must match opendbc nap_conf.ONE_PEDAL_GAS_DI_PRESSED / PEDAL_DI_PRESSED.
ONE_PEDAL_GAS_DI_PRESSED = 1.0
PEDAL_DI_PRESSED_STOCK = 2.0
# One sample this far above coast is a real press. Anything softer has to
# hold for five 100 Hz frames (50 ms) before it pauses long. Oct 7: a
# reading shorter than 0.1 s latched the pause and the car fell into
# Tesla lift regen.
ONE_PEDAL_GAS_FIRM_DI = 4.0
ONE_PEDAL_GAS_CONFIRM_FRAMES = 5
# Engage / SET while the foot is on the gas: the grace ends only once the
# pedal has read off for this many control frames, so a one-frame interceptor
# dip in the middle of the same press does not turn the rest of that press
# into a from-rest takeover.
ARMED_WITH_GAS_OFF_FRAMES = 5
_GAS_BLIP_SAME_CYCLE_S = 0.005


def one_pedal_gas_for_pause(interceptor_di) -> bool:
  """True when interceptor DI is enough to pause One-Pedal Long.

  Stock `gasPressed` / OVERRIDE stays DI > 2. Pause is DI > 1 so a light
  tip-in latches; foot at coast (0) does not.
  """
  if interceptor_di is None:
    return False
  return float(interceptor_di) > ONE_PEDAL_GAS_DI_PRESSED


def _gas_blip_now(engagement) -> float:
  """monotonic, or `_gas_blip_clock` when a test steps frames by hand."""
  clock = getattr(engagement, "_gas_blip_clock", None)
  if clock is not None:
    try:
      return float(clock)
    except (TypeError, ValueError):
      pass
  return time.monotonic()


def _remember_gas_sample(engagement, di) -> None:
  """Keep the hottest pedal sample in this unconfirmed window for the log."""
  raw = getattr(engagement, "_nap_gas_sensor", None)
  snap = dict(raw) if isinstance(raw, dict) else {}
  snap["di"] = di
  snap["di_pedal"] = getattr(engagement, "_nap_di_pedal_pos", None)
  peak = getattr(engagement, "_gas_blip_peak", None)
  peak_di = None if not isinstance(peak, dict) else peak.get("di")
  if peak is None or di is None or peak_di is None or float(di) >= float(peak_di):
    engagement._gas_blip_peak = snap


def _log_one_pedal_pedal(engagement, kind: str, frames: int) -> None:
  """qlog line (errorLogMessage) with the raw GAS_SENSOR / GAS_COMMAND fields.

  No new carState subscriber. The parser values are stashed on the
  engagement object before the kick runs.
  """
  try:
    import json
    peak = getattr(engagement, "_gas_blip_peak", None)
    raw = peak if isinstance(peak, dict) else (getattr(engagement, "_nap_gas_sensor", None) or {})
    rec = {
      "kind": kind,
      "frames": int(frames),
      "di": raw.get("di", getattr(engagement, "_gas_blip_di", None)),
      "di_pedal": raw.get("di_pedal", getattr(engagement, "_nap_di_pedal_pos", None)),
      "gas": raw.get("gas"),
      "gas2": raw.get("gas2"),
      "state": raw.get("state"),
      "idx": raw.get("idx"),
      "gas_cmd": raw.get("gas_cmd"),
      "gas_cmd2": raw.get("gas_cmd2"),
    }
    cloudlog.error("gasblip " + json.dumps(rec, separators=(",", ":")))
  except Exception:
    pass


def note_one_pedal_gas_sample(engagement, *, above: bool, firm: bool, now: float) -> bool:
  """True when this pedal sample is allowed to pause long.

  DI > 4 confirms on that sample. A lighter reading has to stay above
  the pause gate for five control frames. Two calls in one 100 Hz cycle
  (carstate kick, then the overlay kick) count as one frame.
  """
  last = float(getattr(engagement, "_gas_blip_mono", 0.0) or 0.0)
  same = last > 0.0 and (float(now) - last) < _GAS_BLIP_SAME_CYCLE_S
  if firm:
    engagement._gas_blip_frames = ONE_PEDAL_GAS_CONFIRM_FRAMES
    engagement._gas_blip_confirmed = True
    if not same:
      engagement._gas_blip_mono = float(now)
    return True
  if same:
    return bool(getattr(engagement, "_gas_blip_confirmed", False))
  frames = int(getattr(engagement, "_gas_blip_frames", 0) or 0)
  if above:
    frames += 1
  else:
    if 0 < frames < ONE_PEDAL_GAS_CONFIRM_FRAMES:
      _log_one_pedal_pedal(engagement, "ignored", frames)
    frames = 0
    engagement._gas_blip_peak = None
  confirmed = frames >= ONE_PEDAL_GAS_CONFIRM_FRAMES
  engagement._gas_blip_frames = frames
  engagement._gas_blip_mono = float(now)
  engagement._gas_blip_confirmed = confirmed
  return confirmed


def _filtered_one_pedal_gas_kick(self, gas_pressed, one_pedal_long, interceptor_di=None):
  """Installed over PreAPEngagement.maybe_one_pedal_gas_kick.

  A from-rest blip shorter than 50 ms does not reach the latch. A firm
  sample, a press with no sensor reading, an engage-while-gas arm, and
  an already-latched pause still go straight through, so a real press
  pauses on that frame. Samples before the first foot-off rest are not
  debounced: hiding them would set the rest flag and pause on the next
  frames.
  """
  if _ORIG_KICK is None or not bool(one_pedal_long):
    return _ORIG_KICK(self, gas_pressed, one_pedal_long, interceptor_di)
  di = None
  if interceptor_di is not None:
    try:
      di = float(interceptor_di)
    except (TypeError, ValueError):
      di = None
  self._gas_blip_di = di
  above = bool(gas_pressed) or (di is not None and di > ONE_PEDAL_GAS_DI_PRESSED)
  # No sensor sample means the caller asserted gas. That is a deliberate
  # press, not the one-frame interceptor spike seen at the roundabout.
  firm = (di is not None and di > ONE_PEDAL_GAS_FIRM_DI) or (
    bool(gas_pressed) and interceptor_di is None
  )
  armed = bool(getattr(self, "_one_pedal_armed_with_gas", False))
  was_latched = bool(getattr(self, "_one_pedal_pause_latched", False))
  # Engage-while-gas has not had a foot-off rest yet. Hiding that sample
  # would look like a release and set the rest flag, so the next frames
  # would pause. Only a from-rest takeover is debounced.
  at_rest = bool(getattr(self, "_one_pedal_had_long_at_rest", False))
  debounce = at_rest and not armed and not was_latched
  if above and (debounce or firm):
    _remember_gas_sample(self, di)
  if debounce or firm:
    confirmed = note_one_pedal_gas_sample(
      self, above=above, firm=firm, now=_gas_blip_now(self))
  else:
    confirmed = False
    # Not a from-rest takeover candidate: do not carry a half-counted blip
    # (or a firm sample) into a later from-rest window.
    self._gas_blip_frames = 0
    self._gas_blip_confirmed = False
    self._gas_blip_peak = None
  armed_before = bool(getattr(self, "_one_pedal_armed_with_gas", False))
  if firm or confirmed or not debounce or not above:
    paused = _ORIG_KICK(self, gas_pressed, one_pedal_long, interceptor_di)
    _hold_armed_with_gas_through_dip(self, armed_before, gas_pressed, interceptor_di)
    if paused and not was_latched:
      _log_one_pedal_pedal(self, "pause", int(getattr(self, "_gas_blip_frames", 0) or 0))
      self._gas_blip_peak = None
    return paused
  paused = _ORIG_KICK(self, False, one_pedal_long, 0.0)
  _hold_armed_with_gas_through_dip(self, armed_before, gas_pressed, interceptor_di)
  return paused


def _pedal_reads_off(gas_pressed, interceptor_di) -> bool:
  if bool(gas_pressed):
    return False
  if interceptor_di is None:
    return True
  try:
    return float(interceptor_di) <= ONE_PEDAL_GAS_DI_PRESSED
  except (TypeError, ValueError):
    return True


def _armed_off_step(engagement, off: bool) -> bool:
  # Count consecutive off frames; True once the pedal has been off long enough.
  # The kick and the overlay kick both run in one 100 Hz cycle: count it once.
  now = _gas_blip_now(engagement)
  last = float(getattr(engagement, "_nap_armed_off_mono", 0.0) or 0.0)
  same = last > 0.0 and 0.0 <= (now - last) < _GAS_BLIP_SAME_CYCLE_S
  n = int(getattr(engagement, "_nap_armed_off_frames", 0) or 0)
  if not off:
    n = 0
  elif not same:
    n += 1
  if not same:
    engagement._nap_armed_off_mono = now
  engagement._nap_armed_off_frames = n
  return n >= ARMED_WITH_GAS_OFF_FRAMES


def _hold_armed_with_gas_through_dip(engagement, armed_before: bool, gas_pressed, interceptor_di) -> None:
  # Undo a one-pedal grace end caused by a momentary pedal-off reading.
  if not armed_before:
    engagement._nap_armed_off_frames = 0
    return
  if bool(getattr(engagement, "_one_pedal_armed_with_gas", False)):
    if not _pedal_reads_off(gas_pressed, interceptor_di):
      engagement._nap_armed_off_frames = 0
    return
  if not bool(getattr(engagement, "enableLongControl", False)):
    engagement._nap_armed_off_frames = 0
    return
  if _armed_off_step(engagement, _pedal_reads_off(gas_pressed, interceptor_di)):
    engagement._nap_armed_off_frames = 0
    return
  # Off for less than the confirm window: keep the grace, undo "at rest".
  engagement._one_pedal_armed_with_gas = True
  engagement._one_pedal_had_long_at_rest = False


def _peek_pedal_raw(can_parsers) -> dict:
  """GAS_SENSOR and, when the parser has it, GAS_COMMAND. Empty if absent."""
  out = {}
  try:
    from opendbc.car import Bus
    buses = []
    for name in ("ap_party", "party", "pt", "chassis"):
      bus = getattr(Bus, name, None)
      if bus is not None:
        buses.append(bus)
    for bus in buses:
      try:
        vl = can_parsers[bus].vl
      except Exception:
        continue
      getter = getattr(vl, "get", None)
      if getter is None:
        continue
      sens = getter("GAS_SENSOR") or {}
      if sens:
        out["gas"] = sens.get("INTERCEPTOR_GAS")
        out["gas2"] = sens.get("INTERCEPTOR_GAS2")
        out["state"] = sens.get("STATE")
        out["idx"] = sens.get("IDX")
      cmd = getter("GAS_COMMAND") or {}
      if cmd:
        out["gas_cmd"] = cmd.get("GAS_COMMAND")
        out["gas_cmd2"] = cmd.get("GAS_COMMAND2")
  except Exception:
    return out
  return out


def maybe_one_pedal_overlay_kick(engagement, interceptor_di) -> bool:
  """Light tip-in extra kick after orig stock gasPressed kick.

  Do **not** fire on a stock falling edge this cycle: that is lift
  through DI 1–2 after engage/SET-while-gas, not a from-rest tip-in.
  `_one_pedal_armed_with_gas` is the same grace until interceptor DI
  is fully off. If extra does not fire, clear `_one_pedal_gas_falling_edge`
  so the next real from-rest press is still a takeover.
  """
  falling = bool(getattr(engagement, "_one_pedal_gas_falling_edge", False))
  armed = bool(getattr(engagement, "_one_pedal_armed_with_gas", False))
  if armed:
    if one_pedal_gas_for_pause(interceptor_di):
      engagement._nap_armed_off_frames = 0
      return False
    if not _armed_off_step(engagement, True):
      return False  # momentary dip: keep the grace until the pedal is really off
    engagement._nap_armed_off_frames = 0
    engagement._one_pedal_armed_with_gas = False
    if bool(getattr(engagement, "enableLongControl", False)):
      engagement._one_pedal_had_long_at_rest = True
    if falling:
      engagement._one_pedal_gas_falling_edge = False
    return False
  if not one_pedal_gas_for_pause(interceptor_di):
    if falling:
      engagement._one_pedal_gas_falling_edge = False
    return False
  if falling:
    engagement._one_pedal_gas_falling_edge = False
    return False
  if not hasattr(engagement, "maybe_one_pedal_gas_kick"):
    return False
  return bool(engagement.maybe_one_pedal_gas_kick(
    True, True, interceptor_di=interceptor_di))


def _peek_blinker_lamps(can_parsers):
  try:
    from opendbc.car import Bus
    gtw = can_parsers[Bus.chassis].vl["GTW_carState"]
    return gtw["BC_indicatorLStatus"] == 1, gtw["BC_indicatorRStatus"] == 1
  except Exception:
    return False, False


def _peek_hands_on_level(can_parsers) -> int:
  """Raw EPAS_handsOnLevel 0/1/2/3. 1 = still on the rim (soft-yield hold)."""
  try:
    from opendbc.car import Bus
    epas = can_parsers[Bus.chassis].vl["EPAS_sysStatus"]
    return int(epas.get("EPAS_handsOnLevel", 0) or 0)
  except Exception:
    return 0


def _publish_hands_on_level(ret, hands: int, full_control: bool = True) -> None:
  """Expose EPAS hands-on to controlsd for soft lat hold.

  Prefer cereal handsOnLevel when the schema has it. Also stash the
  discrete 0/1/2/3 on steeringTorqueEps (unused on Pre-AP angle control)
  so a nap-dev-only PR works without an opendbc cereal bump.

  The same float carries one more bit: hands + 0.25 means lateral was
  yielded at this frame (see opendbc preap/lat_yield.py). car_specific
  reads it to decide whether a hands-on edge raises steerDisengage (A) or
  not (B). cs_hands_on_level rounds, so the level still decodes.
  """
  hands = int(max(0, min(3, hands)))
  if hasattr(ret, 'handsOnLevel'):
    try:
      ret.handsOnLevel = hands
    except Exception:
      pass
  if hasattr(ret, 'steeringTorqueEps'):
    try:
      ret.steeringTorqueEps = encode_hands_stash(hands, bool(full_control))
    except Exception:
      pass


def _publish_real_brake(ret, applied: bool) -> None:
  """Expose digital Applied without setting brakePressed.

  Pre-AP keeps brakePressed=False so generic OP brake-to-disengage never
  fires. driverBrakeApplied is that switch. CS.brake stays the 1.0/0.0
  fallback controlsd and the lateral handoff already read.
  """
  if hasattr(ret, 'brake'):
    try:
      ret.brake = 1.0 if applied else 0.0
    except Exception:
      pass
  if hasattr(ret, 'driverBrakeApplied'):
    try:
      ret.driverBrakeApplied = bool(applied)
    except Exception:
      pass


def _handoff_for(engagement) -> DriverLateralHandoff:
  h = getattr(engagement, "_nap_lat_handoff", None)
  if h is None:
    h = DriverLateralHandoff(enabled=True)
    engagement._nap_lat_handoff = h
  return h


def _handoff_param_on() -> bool:
  try:
    from openpilot.common.params import Params
    return bool(Params().get_bool(PARAM_DRIVER_LAT_HANDOFF))
  except Exception:
    return True


def _blend_style_selected() -> bool:
  """True when Soft Lateral Handoff is On and Handoff Style is Blend."""
  try:
    from openpilot.common.params import Params
    params = Params()
    if not params.get_bool(PARAM_DRIVER_LAT_HANDOFF):
      return False
    mode = params.get("EVLatHandoffMode", return_default=True)
    if mode is None:
      return True  # default Blend
    if isinstance(mode, (bytes, bytearray)):
      mode = mode.decode()
    return int(mode) == 1
  except Exception:
    return False


def hard_cancel_session(engagement) -> None:
  """Full OP session teardown (hard cancel), not silent long pause.

  Same FSM contract as stalk cancel / door / gear-out-of-Drive /
  hands-on >= 2: cruiseEnabled down, held MAX forgotten, disengage
  chime via pcmDisable + long falling while lat is also down. Sets
  preap_cc_cancel_needed so the carcontroller spoofs CANCEL (stock CC
  off). That spoof is TX-only — panda does not RX it, so it cannot
  clear cruise_engaged_prev the way a real stalk disable does.
  tesla_preap therefore pcm_cruise_check(false) on every non-Drive
  0x118 (latch already gone before Drive return). Drive SET while
  !allowed is last-resort only. TX CANCEL while already disallowed
  also clears the latch (spoof path).
  Do not call _drop_longitudinal_keep_lateral.
  """
  was_long = bool(getattr(engagement, "enableLongControl", False))
  engagement.cruiseEnabled = False
  engagement.enableLongControl = False
  engagement.enableJustCC = False
  engagement.pending_enable = False
  engagement.pedal_speed_kph = 0.0
  engagement.stalk_pull_time_ms = 0
  engagement.prev_stalk_pull_time_ms = -1000
  if hasattr(engagement, "pending_cancel_at_ms"):
    engagement.pending_cancel_at_ms = 0
  if hasattr(engagement, "_clear_pedal_unavailable"):
    engagement._clear_pedal_unavailable()
  _clear_session_max_flags(engagement)
  engagement.preap_cc_cancel_needed = True
  if was_long:
    engagement.longCtrlEvent = "pccDisabled"
  h = getattr(engagement, "_nap_lat_handoff", None)
  if h is not None:
    h.reset()


# Card latched cruise, but openpilot never took the engage (startup,
# noEntry, or a rising edge consumed while update_events returned early).
ORPHAN_SESSION_S = 0.75


def silent_cancel_session(engagement) -> None:
  """Drop a latched Pre-AP session without a disengage chime.

  Same clears as hard_cancel_session, including the stock-CC cancel
  spoof, but longCtrlEvent is left alone so pedalCruiseDisabled does
  not fire. The next stalk pull is a fresh engage.
  """
  engagement.cruiseEnabled = False
  engagement.enableLongControl = False
  engagement.enableJustCC = False
  engagement.pending_enable = False
  engagement.pedal_speed_kph = 0.0
  engagement.stalk_pull_time_ms = 0
  engagement.prev_stalk_pull_time_ms = -1000
  if hasattr(engagement, "pending_cancel_at_ms"):
    engagement.pending_cancel_at_ms = 0
  if hasattr(engagement, "_clear_pedal_unavailable"):
    engagement._clear_pedal_unavailable()
  _clear_session_max_flags(engagement)
  engagement.preap_cc_cancel_needed = True
  h = getattr(engagement, "_nap_lat_handoff", None)
  if h is not None:
    h.reset()


def reconcile_orphan_session(engagement, *, op_enabled: bool, orphan_s: float,
                             dt: float = DT_CTRL, cereal_cs=None,
                             interface_cs=None) -> tuple[float, bool]:
  """Quietly reset the session if openpilot has not engaged within 0.75 s.

  Returns (orphan_timer_s, canceled_this_frame).
  """
  if engagement is None:
    return 0.0, False
  if bool(getattr(engagement, "cruiseEnabled", False)) and not bool(op_enabled):
    orphan_s = float(orphan_s) + float(dt)
  else:
    return 0.0, False
  if orphan_s + 1e-12 < ORPHAN_SESSION_S:
    return orphan_s, False
  silent_cancel_session(engagement)
  if interface_cs is not None:
    interface_cs.cruiseEnabled = False
    interface_cs.enableLongControl = False
    interface_cs.enableJustCC = False
    interface_cs.pedal_speed_kph = 0.0
    interface_cs.preap_cc_cancel_needed = True
    if hasattr(interface_cs, "cruise_enabled_prev"):
      interface_cs.cruise_enabled_prev = False
  if cereal_cs is not None:
    try:
      cereal_cs.cruiseState.enabled = False
    except Exception:
      pass
    try:
      cereal_cs.enableLongControl = False
    except Exception:
      pass
  return 0.0, True


def _check_can_engage(self, door_open, gear_shifter, seatbelt_unlatched):
  """Door / gear-out-of-Drive / seatbelt must full-teardown, not a partial reset.

  Orig check_can_engage zeros cruiseEnabled / long but leaves sticky MAX,
  soft-lat yield, stalk timers, and preap_cc_cancel_needed unset. Panda
  tesla_preap pcm_cruise_check(false) while not in Drive so the latch
  is already gone before Drive return. The CANCEL spoof still drops
  stock CC (TX-only; latch is panda). Without this wrapper, sticky MAX
  / soft-lat yield would survive Reverse.
  """
  from opendbc.car import structs

  in_drive = gear_shifter == structs.CarState.GearShifter.drive
  can_engage = not door_open and in_drive and not seatbelt_unlatched
  if not can_engage and self.cruiseEnabled:
    hard_cancel_session(self)
  return can_engage


def update_card_lat_handoff(engagement, *, engaged: bool,
                            lat_would_be_active: bool,
                            steering_torque: float, steering_rate_deg: float,
                            hands_on_level: int, brake_applied: bool,
                            a_ego: float, v_ego: float,
                            alc_active: bool = False,
                            blinker_paused: bool = False,
                            steering_pressed: bool = False,
                            steering_angle_deg: float | None = None,
                            dt: float | None = None,
                            param_on: bool | None = None,
                            commanded_angle_deg: float | None = None,
                            roundabout_yield: bool = False,
                            undertrack: bool = False) -> bool:
  """Card-local intent tracker. Emergency hard-brake → full session cancel.

  Returns True when this frame tore the session down. Light brake alone
  never returns True — engagement.process_buttons still does the silent
  long pause.
  """
  h = _handoff_for(engagement)
  if param_on is None:
    param_on = _handoff_param_on()
  h.enabled = handoff_enabled(
    fingerprint=PREAP_FINGERPRINT, param_on=bool(param_on))
  out = h.update(
    engaged=engaged,
    lat_would_be_active=lat_would_be_active,
    steering_torque=steering_torque,
    steering_rate_deg=steering_rate_deg,
    alc_active=alc_active,
    blinker_paused=blinker_paused,
    hands_on_level=hands_on_level,
    brake_applied=brake_applied,
    a_ego=a_ego,
    v_ego=v_ego,
    steering_pressed=steering_pressed,
    dt=dt,
    steering_angle_deg=steering_angle_deg,
    commanded_angle_deg=commanded_angle_deg,
    roundabout_yield=roundabout_yield,
    undertrack=undertrack,
  )
  if out.emergency_cancel and engaged:
    # Blend keeps commanding the wheel, but this card tracker still runs the
    # Release yield. A hard brake while that hidden yield is set was ending
    # the whole session ("Steering Disengaged") during a moderate steer.
    # While Blend is selected and steering is still active, keep the session.
    # A real yield (escape, blinker-turn Release) drops active steering, so
    # the hard-brake cancel still applies there. Hands-on disengage is unchanged.
    lat_yield = getattr(engagement, "lat_yield", None)
    blend_still_steering = (
      _blend_style_selected()
      and lat_yield is not None
      and bool(lat_yield.full_control())
    )
    if not blend_still_steering:
      hard_cancel_session(engagement)
      return True
  return False


def _peek_meas_angle_deg(can_parsers) -> float:
  """carState steering angle (positive left), same sign as CS.steeringAngleDeg."""
  try:
    from opendbc.car import Bus
    epas = can_parsers[Bus.chassis].vl["EPAS_sysStatus"]
    return -float(epas.get("EPAS_internalSAS", 0.0) or 0.0)
  except Exception:
    return 0.0


def _yield_instead_of_disengage(engagement, steering_disengage) -> bool:
  """Hands-on edge that should yield lateral instead of ending the session.

  Uses this frame's torque and measured angle (peeked before CarState
  update) and the previous type-1 command / roundabout flag. An EPAS
  reject with hands off is not a yield.
  """
  if not steering_disengage or bool(getattr(engagement, "prev_steering_disengage", False)):
    return False
  from opendbc.car.tesla.preap.lat_yield import hands_edge_is_yield
  return hands_edge_is_yield(
    hands=int(getattr(engagement, "_nap_hands", 0) or 0),
    torque_nm=float(getattr(engagement, "_nap_torque_nm", 0.0) or 0.0),
    commanded_angle_deg=getattr(engagement, "_nap_cmd_angle_deg", None),
    measured_angle_deg=float(getattr(engagement, "_nap_meas_angle_deg", 0.0) or 0.0),
    undertrack=bool(getattr(engagement, "_nap_undertrack", False)),
    roundabout=bool(getattr(engagement, "_nap_roundabout_yield", False)),
  )


def _peek_torsion_nm_and_hands(can_parsers):
  """Signed torsion (same sign as CS.steeringTorque) and EPAS hands-on 0–3."""
  try:
    from opendbc.car import Bus
    epas = can_parsers[Bus.chassis].vl["EPAS_sysStatus"]
    torque = -float(epas.get("EPAS_torsionBarTorque", 0.0) or 0.0)
    hands = int(epas.get("EPAS_handsOnLevel", 0) or 0)
    return torque, hands
  except Exception:
    return 0.0, 0


def _peek_steering_override(can_parsers):
  """(steering_pressed, steering_disengage) from EPAS.

  A slightly faster corner hits EPAS_handsOnLevel 2 (steeringDisengage)
  before the 5-frame steeringPressed debounce. Counting only the torque
  threshold let a flash-gap expire the latch, then the next hands-on
  rising edge tore down cruiseEnabled.
  """
  try:
    from opendbc.car import Bus
    from opendbc.car.tesla.values import STEER_THRESHOLD
    epas = can_parsers[Bus.chassis].vl["EPAS_sysStatus"]
    torque = abs(epas["EPAS_torsionBarTorque"]) > STEER_THRESHOLD
    hands = int(epas.get("EPAS_handsOnLevel", 0) or 0) >= 2
    return bool(torque), bool(hands)
  except Exception:
    return False, False


def _peek_steering_pressed(can_parsers):
  pressed, disengage = _peek_steering_override(can_parsers)
  return pressed or disengage


def _peek_stalk_and_speed(can_parsers):
  try:
    from opendbc.car import Bus
    stw = can_parsers[Bus.chassis].vl["STW_ACTN_RQ"]
    stalk = int(stw.get("TurnIndLvr_Stat", 0) or 0)
    if stalk == 3:  # SNA
      stalk = 0
    v_kph = can_parsers[Bus.chassis].vl["ESP_B"]["ESP_vehicleSpeed"]
    return stalk, float(v_kph) * CV.KPH_TO_MS
  except Exception:
    return 0, 0.0


def _peek_di_pedal_percent(can_parsers) -> float:
  """Parser-scaled DI_pedalPos as 0–100%. SNA / missing → 0."""
  try:
    from opendbc.car import Bus
    from opendbc.car.tesla.preap.carstate import di_pedal_pos_percent
    pos = can_parsers[Bus.pt].vl["DI_torque1"].get("DI_pedalPos", 0)
    return di_pedal_pos_percent(pos)
  except Exception:
    return 0.0


def _peek_gas_pressed(cs, can_parsers) -> bool:
  """Light throttle: interceptor (prior frame) or DI_pedalPos this frame."""
  if bool(getattr(getattr(cs, "pedal", None), "gas_pressed", False)):
    return True
  return _peek_di_pedal_percent(can_parsers) > PEDAL_DI_PRESSED_STOCK


def _peek_standstill(can_parsers) -> bool:
  try:
    from opendbc.car import Bus
    sts = can_parsers[Bus.chassis].vl["ESP_B"].get("ESP_vehicleStandstillSts", 0)
    return int(sts or 0) == 1
  except Exception:
    return False


def _hold_for(engagement):
  hold = getattr(engagement, "_nap_lat_hold", None)
  if hold is None:
    hold = BlinkerLateralHold()
    engagement._nap_lat_hold = hold
  return hold


def _hold_kwargs(engagement, dt=None):
  kwargs = {
    "alc_active": bool(getattr(engagement, "_nap_alc_active", False)),
    "v_ego": float(getattr(engagement, "_nap_v_ego", 0.0) or 0.0),
    "stalk_state": int(getattr(engagement, "_nap_stalk_state", 0) or 0),
  }
  if dt is not None:
    kwargs["dt"] = dt
  return kwargs


def _should_drop_long_for_turn(_engagement) -> bool:
  """Driver-turn blinker must not pause longitudinal.

  Long stays engaged through a latched turn (lamp, held LEFT/RIGHT, or
  flash latch). Brake still uses the silent long-pause path. Kept as a
  predicate so SET/resume gates stay readable.
  """
  return False


def _drop_long_if_driver_turn(_engagement):
  """No-op: latching the blinker stalk must not drop enableLongControl.

  ALC tip/keep-alive never set turn_active. Soft-lat Off still pauses
  lat in BlinkerLateralHold / controlsd; that is independent of long.
  """
  return


def _drop_longitudinal_keep_lateral(self):
  # Remember that long was released while staying engaged so the next SET
  # can restore it in one pull (double-pull's first pull would otherwise
  # stay lat-only and demand a second pull inside the window).
  # Orig zeros pedal_speed_kph — restore held MAX so one SET does not
  # recapture ego and so card can keep sticky across the pause.
  if self.cruiseEnabled:
    self._nap_long_resume_pending = True
    held = float(getattr(self, "pedal_speed_kph", 0.0) or 0.0)
    prev_held = getattr(self, "_nap_held_max_kph", None)
    if held > 0:
      self._nap_held_max_kph = held
    elif prev_held is None:
      self._nap_held_max_kph = held
  result = _ORIG_DROP(self)
  held = getattr(self, "_nap_held_max_kph", None)
  if self.cruiseEnabled and held is not None:
    self.pedal_speed_kph = float(held)
  return result


def _step_gap_lock(self, cruise_buttons, prev_cruise_buttons, curr_time_ms, use_pedal, qualify_press, brake=False):
  """2 s MAIN hold. Long may be paused. Does not touch stalk_pull_time_ms."""
  from openpilot.selfdrive.controls.lib.gap_lock import GapLockGesture, gap_lock_enabled

  gesture = getattr(self, "_nap_gap_lock", None)
  if gesture is None:
    gesture = GapLockGesture()
    self._nap_gap_lock = gesture
  gesture.update(
    enabled=gap_lock_enabled(self),
    use_pedal=bool(use_pedal),
    can_valid=getattr(self, "_nap_can_valid", True) is not False,
    cruise_buttons=cruise_buttons,
    prev=prev_cruise_buttons,
    now_ms=float(curr_time_ms or 0),
    cruise_on=bool(self.cruiseEnabled),
    qualify_press=bool(qualify_press),
    brake=bool(brake),
  )
  if gesture.cancel_hold:
    # Keep a read-back CANCEL inside the spoof echo window for this hold.
    self.preap_last_cc_spoof_ms = float(curr_time_ms or 0)


def _speed_units(args, kwargs) -> str:
  if len(args) >= 3:
    return str(args[2] or "MPH")
  return str(kwargs.get("speed_units", "MPH") or "MPH")


def _take_long_for_gap_lock(self, args, kwargs) -> None:
  """A finished hold takes longitudinal so the locked meters are the setpoint."""
  if not self.cruiseEnabled or self.enableLongControl:
    return
  if not _long_control_allowed(args, kwargs) or _real_brake_pressed(args, kwargs):
    return
  self.enableLongControl = True
  self.enableJustCC = False
  self.pending_enable = False
  self._nap_set_resume_long = True
  self._nap_long_resume_pending = False
  self._nap_resume_wait_gas = False
  if hasattr(self, "_clear_pedal_unavailable"):
    self._clear_pedal_unavailable()
  if float(getattr(self, "pedal_speed_kph", 0.0) or 0.0) <= 0.0:
    _restore_held_max(self)
  if float(getattr(self, "pedal_speed_kph", 0.0) or 0.0) <= 0.0:
    self.pedal_speed_kph = type(self)._capture_target_speed(
      _v_ego_ms(args, kwargs), _speed_units(args, kwargs))
  gas = _gas_pressed(self)
  if hasattr(self, "_clear_one_pedal_pause_latch"):
    self._clear_one_pedal_pause_latch()
  else:
    self._one_pedal_pause_latched = False
  # Foot still down: same grace as SET-while-gas, so this hold is not
  # immediately re-paused by One-Pedal. A later from-rest press still pauses
  # and that pause still clears the lock.
  if gas:
    self._one_pedal_armed_with_gas = True
    self._one_pedal_had_long_at_rest = False
  else:
    self._one_pedal_had_long_at_rest = True
  if hasattr(self, "longCtrlEvent"):
    self.longCtrlEvent = "pccEnabled"


def _gap_lock_after_buttons(self, cruise_buttons, prev_cruise_buttons, curr_time_ms, use_pedal, qualify_press, brake, args, kwargs):
  from openpilot.selfdrive.controls.lib.gap_lock import gap_lock_arm_seq
  before = gap_lock_arm_seq(self)
  _step_gap_lock(self, cruise_buttons, prev_cruise_buttons, curr_time_ms, use_pedal, qualify_press, brake)
  if gap_lock_arm_seq(self) != before:
    _take_long_for_gap_lock(self, args, kwargs)


def _peek_can_valid(can_parsers) -> bool:
  try:
    from opendbc.car.tesla.values import Bus
    cp = can_parsers[Bus.chassis]
    valid = getattr(cp, "can_valid", True)
    return False if valid is False else True
  except Exception:
    return True


def _curr_time_ms(args, kwargs):
  if args:
    return args[0]
  return kwargs.get("curr_time_ms", 0)


def _use_pedal(args, kwargs):
  if len(args) >= 4:
    return bool(args[3])
  return bool(kwargs.get("use_pedal", False))


def _v_ego_ms(args, kwargs) -> float:
  if len(args) >= 2:
    return float(args[1] or 0.0)
  return float(kwargs.get("v_ego", 0.0) or 0.0)


def _long_control_allowed(args, kwargs) -> bool:
  if len(args) >= 6:
    return bool(args[5])
  return bool(kwargs.get("long_control_allowed", False))


def _real_brake_pressed(args, kwargs) -> bool:
  if len(args) >= 7:
    return bool(args[6])
  return bool(kwargs.get("real_brake_pressed", False))


def _at_standstill(engagement, v_ego: float) -> bool:
  if bool(getattr(engagement, "_nap_standstill", False)):
    return True
  return abs(float(v_ego or 0.0)) <= RESUME_STANDSTILL_V_EGO


def _gas_pressed(engagement) -> bool:
  return bool(getattr(engagement, "_nap_gas_pressed", False))


def _restore_held_max(engagement) -> None:
  held = getattr(engagement, "_nap_held_max_kph", None)
  if held is not None:
    engagement.pedal_speed_kph = float(held)


def _di_gas(engagement) -> bool:
  """Tesla DI pedal, not the interceptor. Rest noise stays below DI > 2."""
  return float(getattr(engagement, "_nap_di_pedal_pos", 0.0) or 0.0) > PEDAL_DI_PRESSED_STOCK


def _standstill_start_gas(engagement) -> bool:
  """Gas that may take long after an armed stop.

  A paused session uses gasPressed, including a light interceptor touch.
  A fresh engage from a stop only starts on the Tesla DI pedal so
  interceptor rest-noise cannot roll the car on the pull.
  """
  if getattr(engagement, "_nap_from_off_stop_take_now", False):
    return _di_gas(engagement)
  return _gas_pressed(engagement)


def _complete_standstill_resume(engagement, *, long_allowed: bool) -> None:
  """Gas after an armed stop: take long.

  Paused session keeps held MAX. A fresh engage from a stop seeds
  take-speed-now (posted + offset if known, else current speed).
  """
  if not long_allowed or not engagement.cruiseEnabled:
    return
  take_now = bool(getattr(engagement, "_nap_from_off_stop_take_now", False))
  engagement.enableLongControl = True
  engagement.enableJustCC = False
  engagement.pending_enable = False
  if take_now:
    engagement._nap_set_take_speed_now = True
    engagement._nap_set_resume_long = False
    engagement._nap_held_max_kph = None
    if hasattr(engagement, "longCtrlEvent"):
      engagement.longCtrlEvent = "pccEnabled"
  else:
    engagement._nap_set_resume_long = True
    _restore_held_max(engagement)
  engagement._nap_from_off_stop_take_now = False
  engagement._nap_long_resume_pending = False
  engagement._nap_resume_wait_gas = False
  if hasattr(engagement, "_clear_pedal_unavailable"):
    engagement._clear_pedal_unavailable()


def _clear_session_max_flags(engagement):
  engagement._nap_long_resume_pending = False
  engagement._nap_held_max_kph = None
  engagement._nap_set_resume_long = False
  engagement._nap_set_take_speed_now = False
  engagement._nap_resume_wait_gas = False
  engagement._nap_from_off_stop_take_now = False
  if hasattr(engagement, "_clear_one_pedal_pause_latch"):
    engagement._clear_one_pedal_pause_latch()
  else:
    engagement._one_pedal_pause_latched = False


def _process_buttons(self, cruise_buttons, prev_cruise_buttons, *args, **kwargs):
  from opendbc.car.tesla.values import CruiseButtons

  self._nap_set_resume_long = False
  self._nap_set_take_speed_now = False

  # Full disengage (cancel, door, reverse/gear, previous cycle) must not
  # leave a stale resume latch that would skip double-pull on the next
  # first SET, or a held MAX from the previous session.
  if not self.cruiseEnabled:
    _clear_session_max_flags(self)

  _drop_long_if_driver_turn(self)

  curr_time_ms = _curr_time_ms(args, kwargs)
  use_pedal = _use_pedal(args, kwargs)
  v_ego = _v_ego_ms(args, kwargs)
  at_stop = _at_standstill(self, v_ego)
  gas = _gas_pressed(self)
  brake = _real_brake_pressed(args, kwargs)
  was_off = not bool(self.cruiseEnabled)
  set_edge = (
    cruise_buttons == CruiseButtons.MAIN
    and prev_cruise_buttons != CruiseButtons.MAIN
  )
  # Tesla DI percent (not interceptor). Sticky interceptor rest-noise
  # must not look like a gas press. A real press (DI > 2) on a rolling
  # SET is engage-while-gas: arm long on this pull, acquire on lift.
  # Foot off while rolling still engages lat+long; the DI gate only
  # chooses that path versus engage-while-gas.
  di_pedal_pct = float(getattr(self, "_nap_di_pedal_pos", 0.0) or 0.0)
  di_gas = di_pedal_pct > PEDAL_DI_PRESSED_STOCK
  window_ms = float(getattr(self, "double_pull_window_ms", 0) or 0)
  dt_ms = curr_time_ms - float(getattr(self, "stalk_pull_time_ms", 0) or 0)
  in_double_window = (
    window_ms > 0
    and float(getattr(self, "stalk_pull_time_ms", 0) or 0) > 0
    and 0 <= dt_ms < window_ms
  )

  # One SET restores long after brake drop-keep-lat. Do not start a new
  # double-pull window. A latched driver turn no longer drops long and
  # no longer blocks that resume.
  # At a stop, one SET must not take long / creep from 0. Arm wait-for-gas
  # and keep held MAX. Double SET in the window is still take-speed-now.
  # Rolling: unchanged one-SET resume.
  # One-Pedal gas pause uses the same one-SET overlay. If `_nap_long_
  # resume_pending` was missed (latch without drop), the pause latch
  # itself still means "one SET resumes" — do not fall through to
  # double-pull first-pull (lat-only, long stays off).
  resume_set = (
    set_edge
    and bool(self.cruiseEnabled)
    and (
      bool(getattr(self, "_nap_long_resume_pending", False))
      or bool(getattr(self, "_one_pedal_pause_latched", False))
    )
    and not _should_drop_long_for_turn(self)
  )
  swallow_standstill_set = (
    resume_set and at_stop and not gas and not in_double_window
  )
  resume = resume_set and not swallow_standstill_set
  # Already lat+long in pedal mode: first SET only arms the double-SET
  # window (do not drop long). Second SET in the window forgets sticky /
  # take speed now. No-pedal keeps the stock first-pull pending_enable path.
  in_session_long_set = (
    set_edge
    and bool(use_pedal)
    and bool(self.cruiseEnabled)
    and bool(self.enableLongControl)
    and bool(self.enableDoublePull)
    and not resume
    and not _should_drop_long_for_turn(self)
  )
  swallow_set = in_session_long_set and not in_double_window
  take_now_in_session = in_session_long_set and in_double_window
  # 2 s hold arms with long on, paused, or not yet taken. A second pull
  # inside the double-SET window is still take-speed-now, not a lock.
  # Brake does not start a hold (and aborts one already running).
  gap_qualify = (
    set_edge
    and bool(use_pedal)
    and not brake
    and not take_now_in_session
    and not _should_drop_long_for_turn(self)
  )

  # Pedal, long not yet on. Temporarily drop double-pull so orig
  # takes lat+long on this edge (one engage; stock CC still cancels on
  # the button / long rising edge).
  # - DI > 2, rolling: engage-while-gas. Lift still ACQUIREs. Brake
  #   still zeros long_control_allowed inside orig.
  # - Fully off, rolling, foot off, brake not held: same lat+long
  #   take-speed-now as the old second pull.
  # Stop + foot off is not this branch (wait-for-gas below). Brake
  # held and no-pedal stay on the stock double-pull path.
  engage_from_off = (
    set_edge
    and bool(use_pedal)
    and not resume
    and not bool(self.enableLongControl)
    and not _should_drop_long_for_turn(self)
    and (
      (di_gas and not at_stop)
      or (was_off and not di_gas and not at_stop and not brake)
    )
  )
  # Second pull while a from-off stop is still waiting must not take
  # long. Orig would treat it as a double-pull and start rolling.
  swallow_from_off_stop_repull = (
    set_edge
    and at_stop
    and not di_gas
    and not brake
    and bool(use_pedal)
    and not resume
    and not was_off
    and bool(getattr(self, "_nap_from_off_stop_take_now", False))
    and bool(self.cruiseEnabled)
    and not bool(self.enableLongControl)
  )

  saved_double = self.enableDoublePull
  if resume or engage_from_off:
    self.enableDoublePull = False
  swallow_press = swallow_set or swallow_standstill_set or swallow_from_off_stop_repull
  orig_buttons = prev_cruise_buttons if swallow_press else cruise_buttons
  was_long = bool(self.enableLongControl)
  was_wait_gas = bool(getattr(self, "_nap_resume_wait_gas", False))
  try:
    result = _ORIG_PROCESS(self, orig_buttons, prev_cruise_buttons, *args, **kwargs)
  finally:
    self.enableDoublePull = saved_double

  if swallow_press:
    self.stalk_pull_time_ms = curr_time_ms
    self.last_stalk_non_cancel_ms = curr_time_ms
  if swallow_standstill_set:
    self._nap_resume_wait_gas = True
    # Orig did not see MAIN (swallowed), so it never cleared the
    # One-Pedal latch. Wait-for-gas complete is gated on that latch
    # being false — leave it set and a later gas touch stays paused.
    if hasattr(self, "_clear_one_pedal_pause_latch"):
      self._clear_one_pedal_pause_latch()
    else:
      self._one_pedal_pause_latched = False
  # First pull from off at a stop: lat on, long waits for a real DI
  # gas tap. Do not creep. MAX on that tap is take-speed-now.
  if (
    was_off
    and set_edge
    and at_stop
    and not di_gas
    and not brake
    and bool(use_pedal)
    and bool(self.cruiseEnabled)
    and not bool(self.enableLongControl)
  ):
    self._nap_resume_wait_gas = True
    self._nap_from_off_stop_take_now = True

  _drop_long_if_driver_turn(self)

  if not self.cruiseEnabled:
    _clear_session_max_flags(self)
    _gap_lock_after_buttons(
      self, cruise_buttons, prev_cruise_buttons, curr_time_ms, use_pedal, gap_qualify, brake, args, kwargs)
    return result

  # In-session pull (pedal single pull or either half of a no-pedal
  # double pull). The counter sticks on carState so controlsd sees it
  # on the subscription it already has, even if one frame is dropped.
  if set_edge and not was_off:
    seq = (int(getattr(self, "_nap_stalk_seq", 0)) + 1) & 0xFF
    if seq == 0:
      seq = 1
    self._nap_stalk_seq = seq
    h = getattr(self, "_nap_lat_handoff", None)
    if h is not None:
      h.driver_resume_request()

  # Armed stop-SET: gas touch completes held-MAX resume. Brake still down
  # stays waiting (silent pause would drop long again anyway).
  if (
    getattr(self, "_nap_resume_wait_gas", False)
    and not self.enableLongControl
    and _standstill_start_gas(self) and not brake
    and not bool(getattr(self, "_one_pedal_pause_latched", False))
    and not _should_drop_long_for_turn(self)
  ):
    _complete_standstill_resume(
      self, long_allowed=_long_control_allowed(args, kwargs))

  if engage_from_off and self.enableLongControl and not was_long:
    # Initial pedal engage (foot off, or engage-while-gas). Stamp the
    # pull so a second pull inside the window is take-speed-now and
    # does not look like a new first pull.
    self._nap_set_take_speed_now = True
    self._nap_held_max_kph = None
    self.stalk_pull_time_ms = curr_time_ms
    self.last_stalk_non_cancel_ms = curr_time_ms
    if hasattr(self, "longCtrlEvent"):
      self.longCtrlEvent = "pccEnabled"
  elif resume and self.enableLongControl:
    # Second SET in the window after a stop-SET is still take-speed-now.
    if was_wait_gas and in_double_window and set_edge:
      self._nap_set_take_speed_now = True
      self._nap_held_max_kph = None
      self._nap_resume_wait_gas = False
    else:
      self._nap_set_resume_long = True
      _restore_held_max(self)
      self._nap_resume_wait_gas = False
    self.stalk_pull_time_ms = curr_time_ms
    self.last_stalk_non_cancel_ms = curr_time_ms
  elif take_now_in_session and self.enableLongControl:
    self._nap_set_take_speed_now = True
    self._nap_held_max_kph = None
  elif (
    self.enableLongControl and not was_long and not resume
    and not getattr(self, "_nap_set_resume_long", False)
  ):
    # Second pull from lat-only (brake-held first pull, or no-pedal is
    # not this flag). A paused stop-SET that just resumed held MAX sets
    # `_nap_set_resume_long` and must not also take-speed-now.
    self._nap_set_take_speed_now = True
    self._nap_held_max_kph = None

  if self.enableLongControl:
    self._nap_long_resume_pending = False
    self._nap_resume_wait_gas = False
    self._nap_from_off_stop_take_now = False
  _gap_lock_after_buttons(
    self, cruise_buttons, prev_cruise_buttons, curr_time_ms, use_pedal, gap_qualify, brake, args, kwargs)
  return result


def _handle_steering_disengage(self, steering_disengage, lat_full_control=True):
  # A hands-on edge cancels only while OP is in full control of lateral
  # (lat_full_control, inferred from the 0x488 type-1 history in opendbc
  # preap/lat_yield.py). Yielded lateral (B) keeps the session and long.
  # The blinker/ALC gates below are independent and stay as they were.
  lat_yield = getattr(self, "lat_yield", None)
  if lat_yield is not None:
    lat_yield.update_block(bool(steering_disengage))
  left = getattr(self, "_nap_left_blinker", False)
  right = getattr(self, "_nap_right_blinker", False)
  stalk = int(getattr(self, "_nap_stalk_state", 0) or 0)
  pressed = bool(getattr(self, "_nap_steering_pressed", False) or steering_disengage)
  hold = _hold_for(self)
  # dt=0: _update_preap already advanced the dark timer this cycle.
  hold.update(
    left, right, pressed, engaged=bool(getattr(self, "cruiseEnabled", False)),
    steering_disengage=bool(steering_disengage),
    **_hold_kwargs(self, dt=0.0))
  _drop_long_if_driver_turn(self)
  # Hard gate: one lamp or physical LEFT/RIGHT, not only hold state.
  # Dropping cruiseEnabled here is EventName.pcmDisable on Pre-AP —
  # the 3X HUD string "Steering Disengaged".
  # Tipped ALC flash-gap: level-2 hands stay a confirm. An emergency
  # yank (level 3, hard torque, or a fast rise) must still tear down.
  # A latched stalk is not _alc_keep. Panda needs a reflash for the
  # matching hands-on level 2 / level 3 split.
  emergency = bool(getattr(self, "_nap_emergency_yank", False))
  alc_confirm = bool(hold._alc_keep)
  if blinker_turn_blocks_steering_disengage(
      left, right, stalk, hold, emergency=emergency, alc_confirm=alc_confirm):
    # Keep prev in sync so lamp-off / hand-release is not a rising edge.
    self.prev_steering_disengage = steering_disengage
    return
  # Helping push or roundabout: the B path (session and long stay, lat blocks).
  # An opposite yank leaves lat_full_control as the tracker computed it.
  if _yield_instead_of_disengage(self, steering_disengage):
    lat_full_control = False
    self._nap_yield_instead = True
  _ORIG_HANDLE(self, steering_disengage, lat_full_control)
  if not self.cruiseEnabled:
    _clear_session_max_flags(self)


def _update_preap(cs, can_parsers):
  left, right = _peek_blinker_lamps(can_parsers)
  pressed, disengage = _peek_steering_override(can_parsers)
  stalk, v_ego = _peek_stalk_and_speed(can_parsers)
  engagement = getattr(cs, "engagement", None)
  if engagement is not None:
    engagement._nap_can_valid = _peek_can_valid(can_parsers)
    engagement._nap_left_blinker = left
    engagement._nap_right_blinker = right
    engagement._nap_steering_pressed = pressed or disengage
    engagement._nap_stalk_state = stalk
    engagement._nap_v_ego = v_ego
    engagement._nap_di_pedal_pos = _peek_di_pedal_percent(can_parsers)
    engagement._nap_gas_pressed = _peek_gas_pressed(cs, can_parsers)
    engagement._nap_gas_sensor = _peek_pedal_raw(can_parsers)
    engagement._nap_standstill = _peek_standstill(can_parsers)
    _hold_for(engagement).update(
      left, right, pressed, engaged=bool(getattr(engagement, "cruiseEnabled", False)),
      steering_disengage=disengage,
      **_hold_kwargs(engagement))
    _drop_long_if_driver_turn(engagement)
    torque_nm, hands = _peek_torsion_nm_and_hands(can_parsers)
    engagement._nap_torque_nm = torque_nm
    engagement._nap_hands = hands
    engagement._nap_meas_angle_deg = _peek_meas_angle_deg(can_parsers)
    engagement._nap_yield_instead = False
    tracker = getattr(engagement, "_nap_yank_tracker", None)
    if tracker is None:
      tracker = EmergencyYankTracker()
      engagement._nap_yank_tracker = tracker
    fast_rise = tracker.update(torque_nm, DT_CTRL)
    hold = _hold_for(engagement)
    alc_direction = int(hold._alc_direction or 0) if hold._alc_keep else 0
    engagement._nap_emergency_yank = is_emergency_yank(
      torque_nm=torque_nm, hands_on_level=hands, fast_rise=fast_rise,
      over_torque=tracker.over_torque, alc_direction=alc_direction,
      opp_fast_rise=tracker.fast_rise_opp)
  ret = _ORIG_UPDATE(cs, can_parsers)
  engagement = getattr(cs, "engagement", None)
  if engagement is not None and getattr(engagement, "_nap_yield_instead", False):
    # Tracker still says full control (type 1 was recent). The stash must
    # say yielded so car_specific does not add steerDisengage this edge.
    cs.lat_full_control = False
  if engagement is not None:
    from openpilot.selfdrive.controls.lib.gap_lock import (
      gap_lock_arm_seq, gap_lock_cancel_hold, gap_lock_holding)
    cs.preap_cc_cancel_hold = gap_lock_cancel_hold(engagement)
    try:
      ret.gapLockArmSeq = gap_lock_arm_seq(engagement)
    except Exception:
      pass
    try:
      ret.gapLockHold = gap_lock_holding(engagement)
    except Exception:
      pass
    # Same carState message controlsd already reads. Not a new subscriber.
    try:
      ret.napStalkSeq = int(getattr(engagement, "_nap_stalk_seq", 0)) & 0xFF
    except Exception:
      pass
  hands = int(getattr(cs, 'hands_on_level', 0) or 0)
  if hands <= 0:
    hands = _peek_hands_on_level(can_parsers)
  _publish_hands_on_level(ret, hands, bool(getattr(cs, 'lat_full_control', True)))
  real_brake = bool(getattr(cs, 'real_brake_pressed', False))
  _publish_real_brake(ret, real_brake)
  engagement = getattr(cs, "engagement", None)
  if engagement is not None:
    hold = getattr(engagement, "_nap_lat_hold", None)
    # Driver-turn latch only (not ALC, not post-turn hand-on). Soft-lat
    # On must not treat lamp latch as lat-down — that reset the card
    # handoff and forgot a yield (emergency cancel / inhibit). v_ego
    # is already passed so the same < 10 mph re-enable inhibit applies.
    # Soft-lat Off is identity here; BlinkerLateralHold still frees lat
    # in controlsd.
    driver_turn = bool(hold is not None and hold.turn_active)
    canceled = update_card_lat_handoff(
      engagement,
      engaged=bool(getattr(engagement, "cruiseEnabled", False)),
      lat_would_be_active=True,
      steering_torque=float(getattr(ret, "steeringTorque", 0.0) or 0.0),
      steering_rate_deg=float(getattr(ret, "steeringRateDeg", 0.0) or 0.0),
      hands_on_level=hands,
      brake_applied=real_brake,
      a_ego=float(getattr(ret, "aEgo", 0.0) or 0.0),
      v_ego=float(getattr(ret, "vEgo", 0.0) or 0.0),
      alc_active=bool(getattr(engagement, "_nap_alc_active", False)),
      blinker_paused=driver_turn,
      steering_pressed=bool(getattr(ret, "steeringPressed", False)),
      steering_angle_deg=float(getattr(ret, "steeringAngleDeg", 0.0) or 0.0),
      commanded_angle_deg=getattr(engagement, "_nap_cmd_angle_deg", None),
      roundabout_yield=bool(getattr(engagement, "_nap_roundabout_yield", False)),
      undertrack=bool(getattr(engagement, "_nap_undertrack", False)),
    )
    try:
      h = getattr(engagement, "_nap_lat_handoff", None)
      # Offset the card handoff just applied. steeringRateDeg is SNA on
      # this car; the learner uses steeringAngleDeg for the wheel-still test.
      ret.napRestTorqueNm = float(h.rest_bias) if h is not None else 0.0
    except Exception:
      pass
    if canceled:
      if hasattr(ret, "cruiseState"):
        try:
          ret.cruiseState.enabled = False
        except Exception:
          pass
      cs.cruiseEnabled = False
      cs.enableLongControl = False
      cs.enableJustCC = False
      cs.pedal_speed_kph = 0.0
      cs.preap_cc_cancel_needed = True
      cs.longCtrlEvent = getattr(engagement, "longCtrlEvent", None)
    else:
      # Interceptor gas is published after process_buttons. A stop-SET
      # armed this frame / last frame completes here on a light throttle.
      gas = bool(getattr(ret, "gasPressed", False)) or _peek_gas_pressed(cs, can_parsers)
      engagement._nap_gas_pressed = gas
      if bool(getattr(ret, "standstill", False)):
        engagement._nap_standstill = True
      if (
        getattr(engagement, "_nap_resume_wait_gas", False)
        and _standstill_start_gas(engagement)
        and not real_brake
        and not bool(getattr(engagement, "enableLongControl", False))
        and not bool(getattr(engagement, "_one_pedal_pause_latched", False))
        and not _should_drop_long_for_turn(engagement)
      ):
        _complete_standstill_resume(engagement, long_allowed=True)
        cs.enableLongControl = engagement.enableLongControl
        cs.enableJustCC = engagement.enableJustCC
        cs.pedal_speed_kph = engagement.pedal_speed_kph
      # One-Pedal pause is slightly more sensitive than stock gasPressed
      # (DI > 1 vs DI > 2). Orig kick already ran with interceptor_di.
      # Always run the overlay helper so a stock falling edge with DI ≤ 1
      # closes `_one_pedal_gas_falling_edge` (extra will not fire).
      try:
        from opendbc.car.tesla.preap.nap_conf import nap_conf as _nap_conf
        di = float(getattr(getattr(cs, "pedal", None), "interceptor_value", 0.0) or 0.0)
        if (
          bool(getattr(_nap_conf, "one_pedal_long", False))
          and bool(getattr(_nap_conf, "use_pedal", False))
        ):
          maybe_one_pedal_overlay_kick(engagement, di)
          cs.enableLongControl = engagement.enableLongControl
          cs.enableJustCC = engagement.enableJustCC
          cs.pedal_speed_kph = engagement.pedal_speed_kph
          cs.longCtrlEvent = engagement.longCtrlEvent
          cs.one_pedal_pause_latched = bool(engagement._one_pedal_pause_latched)
      except Exception:
        pass
    # Orig wrote enableLongControl before standstill-gas complete and the
    # One-Pedal overlay. A finished gap-lock hold takes long inside
    # process_buttons; publish that final flag so the planner sees long-on
    # on the same carState as the new arm sequence.
    try:
      ret.enableLongControl = bool(engagement.enableLongControl)
    except Exception:
      pass
  return ret


def _rewire_tesla_carstate_update():
  """card.py builds CarInterface before install, which binds update_preap.

  tesla/carstate.py does `from ...preap.carstate import update_preap` and
  calls that local name. Patching only the source module leaves the live
  path on the original, so _nap_* lamp/stalk never land and a faster
  corner tears down cruiseEnabled → pcmDisable / "Steering Disengaged".
  """
  try:
    from opendbc.car.tesla import carstate as tesla_carstate
    tesla_carstate.update_preap = _update_preap
  except Exception:
    pass


def install_blinker_lat_pause():
  """Patch Pre-AP engagement so a lamp-on turn does not tear down cruise."""
  global _installed, _ORIG_HANDLE, _ORIG_UPDATE, _ORIG_PROCESS, _ORIG_DROP, _ORIG_CHECK, _ORIG_KICK
  from opendbc.car.tesla.preap import carstate as preap_carstate
  from opendbc.car.tesla.preap.engagement import PreAPEngagement

  if not _installed:
    _ORIG_HANDLE = PreAPEngagement.handle_steering_disengage
    _ORIG_UPDATE = preap_carstate.update_preap
    _ORIG_PROCESS = PreAPEngagement.process_buttons
    _ORIG_DROP = PreAPEngagement._drop_longitudinal_keep_lateral
    _ORIG_CHECK = PreAPEngagement.check_can_engage
    _ORIG_KICK = PreAPEngagement.maybe_one_pedal_gas_kick
    PreAPEngagement.handle_steering_disengage = _handle_steering_disengage
    PreAPEngagement.process_buttons = _process_buttons
    PreAPEngagement._drop_longitudinal_keep_lateral = _drop_longitudinal_keep_lateral
    PreAPEngagement.check_can_engage = _check_can_engage
    PreAPEngagement.maybe_one_pedal_gas_kick = _filtered_one_pedal_gas_kick
    preap_carstate.update_preap = _update_preap
    _installed = True
  _rewire_tesla_carstate_update()
  try:
    from openpilot.selfdrive.nap.coop_braking.coop_braking import rewire_after_blinker_install
    rewire_after_blinker_install()  # NAP co-op braking wraps this update_preap
  except ImportError:
    pass
