from cereal import car, log
from opendbc.car import DT_CTRL, structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.interfaces import MAX_CTRL_SPEED
from opendbc.car.tesla.preap.lat_yield import stash_full_control
from opendbc.car.toyota.values import ToyotaFlags

from openpilot.selfdrive.controls.lib.blinker_lateral_pause import (
  BlinkerLateralHold,
  blinker_turn_blocks_steering_disengage,
)
from openpilot.selfdrive.controls.lib.driver_lateral_handoff import cs_hands_on_level
from openpilot.selfdrive.controls.lib.lane_change_nudge import (
  EmergencyYankTracker,
  is_emergency_yank,
  steer_disengage_this_frame,
  tipped_lane_change_driver_release,
  torque_is_same_direction,
)
from openpilot.selfdrive.selfdrived.events import Events

ButtonType = structs.CarState.ButtonEvent.Type
GearShifter = structs.CarState.GearShifter
EventName = log.OnroadEvent.EventName
NetworkLocation = structs.CarParams.NetworkLocation


class CarSpecificEvents:
  def __init__(self, CP: structs.CarParams):
    self.CP = CP

    self.steering_unpressed = 0
    self.low_speed_alert = False
    self.no_steer_warning = False
    self.silent_steer_warning = True
    self.blinker_lat_hold = BlinkerLateralHold()
    self._yank = EmergencyYankTracker()
    self._yank_release_prev = False

  def update(self, CS: car.CarState, CS_prev: car.CarState, CC: car.CarControl):
    if self.CP.brand in ('body', 'mock'):
      return Events()

    events = self.create_common_events(CS, CS_prev, CC)

    if self.CP.brand == 'chrysler':
      # Low speed steer alert hysteresis logic
      if self.CP.minSteerSpeed > 0. and CS.vEgo < (self.CP.minSteerSpeed + 0.5):
        self.low_speed_alert = True
      elif CS.vEgo > (self.CP.minSteerSpeed + 1.):
        self.low_speed_alert = False
      if self.low_speed_alert:
        events.add(EventName.belowSteerSpeed)

    elif self.CP.brand == 'honda':
      if self.CP.pcmCruise and CS.vEgo < self.CP.minEnableSpeed:
        events.add(EventName.belowEngageSpeed)

      if self.CP.pcmCruise:
        # we engage when pcm is active (rising edge)
        if CS.cruiseState.enabled and not CS_prev.cruiseState.enabled:
          events.add(EventName.pcmEnable)
        elif not CS.cruiseState.enabled and (CC.actuators.accel >= 0. or not self.CP.openpilotLongitudinalControl):
          # it can happen that car cruise disables while comma system is enabled: need to
          # keep braking if needed or if the speed is very low
          if CS.vEgo < self.CP.minEnableSpeed + 2.:
            # non loud alert if cruise disables below 25mph as expected (+ a little margin)
            events.add(EventName.speedTooLow)
          else:
            events.add(EventName.cruiseDisabled)
      if self.CP.minEnableSpeed > 0 and CS.vEgo < 0.001:
        events.add(EventName.manualRestart)

    elif self.CP.brand == 'toyota':
      # TODO: when we check for unexpected disengagement, check gear not S1, S2, S3
      if self.CP.openpilotLongitudinalControl:
        # Only can leave standstill when planner wants to move
        if CS.cruiseState.standstill and not CS.brakePressed and (CC.cruiseControl.resume or self.CP.flags & ToyotaFlags.HYBRID.value):
          events.add(EventName.resumeRequired)
        if CS.vEgo < self.CP.minEnableSpeed:
          events.add(EventName.belowEngageSpeed)
          if CC.actuators.accel > 0.3:
            # some margin on the actuator to not false trigger cancellation while stopping
            events.add(EventName.speedTooLow)
          if CS.vEgo < 0.001:
            # while in standstill, send a user alert
            events.add(EventName.manualRestart)

    elif self.CP.brand == 'gm':
      # Enabling at a standstill with brake is allowed
      # TODO: verify 17 Volt can enable for the first time at a stop and allow for all GMs
      if CS.vEgo < self.CP.minEnableSpeed and not (CS.standstill and CS.brake >= 20 and
                                                   self.CP.networkLocation == NetworkLocation.fwdCamera):
        events.add(EventName.belowEngageSpeed)
      if CS.cruiseState.standstill:
        events.add(EventName.resumeRequired)

    elif self.CP.brand == 'volkswagen':
      if self.CP.openpilotLongitudinalControl:
        if CS.vEgo < self.CP.minEnableSpeed + 0.5:
          events.add(EventName.belowEngageSpeed)
        if CC.enabled and CS.vEgo < self.CP.minEnableSpeed:
          events.add(EventName.speedTooLow)

      # TODO: this needs to be implemented generically in carState struct
      # if CC.eps_timer_soft_disable_alert:
      #   events.add(EventName.steerTimeLimit)

    elif self.CP.brand == 'tesla':
      if self.CP.carFingerprint == "TESLA_MODEL_S_PREAP":
        if self.CP.pcmCruise:
          if getattr(CS, 'teslaCCEngaged', False):
            events.add(EventName.teslaCCEngaged)
          if getattr(CS, 'teslaCCDisengaged', False):
            events.add(EventName.teslaCCDisengaged)
          if getattr(CS, 'teslaCCNotArmed', False):
            events.add(EventName.teslaCCNotArmed)
        else:
          # Pedal mode: refuse to engage until the Comma Pedal is calibrated.
          # Without calibration, INTERCEPTOR_GAS values sit near the press
          # threshold and produce gasPressedOverride chatter that blocks engage.
          # Stalk cruise uses the same CarParams (op long, not pcm) but has
          # no pedal, so it must not raise pedalNotCalibrated.
          from opendbc.car.tesla.preap.nap_conf import conf_pedal_long, nap_conf
          if conf_pedal_long(nap_conf):
            if not nap_conf.pedal_calibrated:
              events.add(EventName.pedalNotCalibrated)
            if self.CP.openpilotLongitudinalControl and getattr(CS, 'pedalAuthorityFailed', False):
              events.add(EventName.pedalUnavailable)

    return events

  def create_common_events(self, CS: structs.CarState, CS_prev: car.CarState, CC: car.CarControl):
    events = Events()

    CI = interfaces[self.CP.carFingerprint]
    # TODO: cleanup the honda-specific logic
    # Pre-AP Tesla manages cruiseState.enabled via its own software FSM,
    # so treat it the same as pcmCruise for the enable/disable event path.
    preap_software_cruise = (self.CP.brand == "tesla" and self.CP.carFingerprint == "TESLA_MODEL_S_PREAP"
                             and self.CP.openpilotLongitudinalControl and not self.CP.pcmCruise)
    pcm_enable = (self.CP.pcmCruise and self.CP.brand != 'honda') or preap_software_cruise
    # TODO: on some hyundai cars, the cancel button is also the pause/resume button,
    # so only use it for cancel when running openpilot longitudinal
    allow_button_cancel = self.CP.brand != 'hyundai'

    if CS.doorOpen:
      events.add(EventName.doorOpen)
    if CS.seatbeltUnlatched:
      events.add(EventName.seatbeltNotLatched)
    if CS.gearShifter != GearShifter.drive and CS.gearShifter not in CI.DRIVABLE_GEARS:
      events.add(EventName.wrongGear)
    if CS.gearShifter == GearShifter.reverse:
      events.add(EventName.reverseGear)
    if not CS.cruiseState.available:
      events.add(EventName.wrongCarMode)
    if CS.espDisabled:
      events.add(EventName.espDisabled)
    if CS.espActive:
      events.add(EventName.espActive)
    if CS.stockFcw:
      events.add(EventName.stockFcw)
    if CS.stockAeb:
      events.add(EventName.stockAeb)
    if CS.stockLkas:
      events.add(EventName.stockLkas)
    if CS.vEgo > MAX_CTRL_SPEED:
      events.add(EventName.speedTooHigh)
    if CS.cruiseState.nonAdaptive:
      events.add(EventName.wrongCruiseMode)
    if CS.brakeHoldActive and self.CP.openpilotLongitudinalControl:
      events.add(EventName.brakeHold)
    if CS.parkingBrake:
      events.add(EventName.parkBrake)
    if CS.accFaulted:
      events.add(EventName.accFaulted)
    if CS.steeringPressed:
      events.add(EventName.steerOverride)
    # Wheel input during a blinker-lamp turn (including flash gaps), and
    # while the hand is still on the wheel after ~1s of dark, must not
    # USER_DISABLE cruise. steeringDisengage (hands-on >= 2 / EPAS reject)
    # is the faster-corner signal and must count even if steeringPressed
    # has not yet debounced. Hard-gate on one lamp or physical LEFT/RIGHT
    # so a stale hold cannot drop cruiseEnabled — that falling edge is
    # EventName.pcmDisable / HUD "Steering Disengaged" on Pre-AP. Do not
    # suppress pcmDisable after cruise is already down. ALC keep-alive
    # flashes are not a driver turn: do not pause lat, and do not
    # steerDisengage. A held stalk past the 0.40s tip window is a turn at
    # any speed when ALC is not latched; during ALC / keep-alive,
    # same-direction stalk needs >1.0s. A firm stalk cancel still fully
    # disengages.
    alc_active = bool(getattr(CC, 'leftBlinker', False) or getattr(CC, 'rightBlinker', False))
    self.blinker_lat_hold.update(
      getattr(CS, 'leftBlinker', False), getattr(CS, 'rightBlinker', False),
      getattr(CS, 'steeringPressed', False),
      engaged=bool(getattr(CS.cruiseState, 'enabled', False)),
      alc_active=alc_active,
      v_ego=float(getattr(CS, 'vEgo', 0.0) or 0.0),
      stalk_state=int(getattr(CS, 'turnSignalStalkState', 0) or 0),
      steering_disengage=bool(getattr(CS, 'steeringDisengage', False)))
    torque_nm = float(getattr(CS, 'steeringTorque', 0.0) or 0.0)
    hands = cs_hands_on_level(CS)
    fast_rise = self._yank.update(torque_nm, DT_CTRL)
    cc_left = bool(getattr(CC, 'leftBlinker', False))
    cc_right = bool(getattr(CC, 'rightBlinker', False))
    # Tipped ALC, including the lamp flash-dark gap (_alc_keep ~1 s, or
    # controlsd still requesting the keep-alive blinker). A latched stalk
    # clears _alc_keep and is not this window.
    alc_confirm = bool(self.blinker_lat_hold._alc_keep) or (cc_left != cc_right)
    direction = int(self.blinker_lat_hold._alc_direction or 0)
    if direction not in (1, 2):
      direction = 1 if cc_left and not cc_right else (2 if cc_right and not cc_left else 0)
    emergency = is_emergency_yank(
      torque_nm=torque_nm, hands_on_level=hands, fast_rise=fast_rise,
      over_torque=self._yank.over_torque, alc_direction=direction if alc_confirm else 0)
    same_direction = torque_is_same_direction(torque_nm, direction)
    # Confirm: do not steering-disengage, even if the lamp is in a
    # flash-dark gap and the hold has not latched blocks yet.
    confirm = alc_confirm and same_direction and not emergency
    release = alc_confirm and tipped_lane_change_driver_release(
      same_direction=same_direction, emergency=emergency)
    blocks = blinker_turn_blocks_steering_disengage(
      getattr(CS, 'leftBlinker', False), getattr(CS, 'rightBlinker', False),
      getattr(CS, 'turnSignalStalkState', 0), self.blinker_lat_hold,
      emergency=emergency, alc_confirm=alc_confirm)
    disengage_edge = bool(CS.steeringDisengage and not CS_prev.steeringDisengage)
    # Pre-AP: a wheel yank cancels only while OP is in full lateral control
    # (A). With lateral yielded (B) it is a driver maneuver. The card
    # stashes that on steeringTorqueEps; see opendbc preap/lat_yield.py.
    lat_full_control = True
    if self.CP.carFingerprint == "TESLA_MODEL_S_PREAP":
      lat_full_control = stash_full_control(getattr(CS, 'steeringTorqueEps', 0.0))
    if steer_disengage_this_frame(
        confirm=confirm, release=release, release_prev=self._yank_release_prev,
        disengage_edge=disengage_edge, blocks=blocks,
        lat_full_control=lat_full_control):
      events.add(EventName.steerDisengage)
    self._yank_release_prev = release
    if CS.brakePressed and CS.standstill:
      events.add(EventName.preEnableStandstill)
    if CS.gasPressed:
      events.add(EventName.gasPressedOverride)
    if CS.vehicleSensorsInvalid:
      events.add(EventName.vehicleSensorsInvalid)
    if CS.invalidLkasSetting:
      events.add(EventName.invalidLkasSetting)
    if CS.lowSpeedAlert:
      events.add(EventName.belowSteerSpeed)
    if CS.buttonEnable:
      events.add(EventName.buttonEnable)

    # Handle cancel button presses
    for b in CS.buttonEvents:
      # Disable on rising and falling edge of cancel for both stock and OP long
      # TODO: only check the cancel button with openpilot longitudinal on all brands to match panda safety
      if b.type == ButtonType.cancel and (allow_button_cancel or not self.CP.pcmCruise):
        events.add(EventName.buttonCancel)

    # Handle permanent and temporary steering faults
    self.steering_unpressed = 0 if CS.steeringPressed else self.steering_unpressed + 1
    if CS.steerFaultTemporary:
      if CS.steeringPressed and (not CS_prev.steerFaultTemporary or self.no_steer_warning):
        self.no_steer_warning = True
      else:
        self.no_steer_warning = False

        # if the user overrode recently, show a less harsh alert
        if self.silent_steer_warning or CS.standstill or self.steering_unpressed < int(1.5 / DT_CTRL):
          self.silent_steer_warning = True
          events.add(EventName.steerTempUnavailableSilent)
        else:
          events.add(EventName.steerTempUnavailable)
    else:
      self.no_steer_warning = False
      self.silent_steer_warning = False
    if CS.steerFaultPermanent:
      events.add(EventName.steerUnavailable)

    # we engage when pcm is active (rising edge)
    # enabling can optionally be blocked by the car interface
    if pcm_enable:
      if CS.cruiseState.enabled and not CS_prev.cruiseState.enabled and not CS.blockPcmEnable:
        events.add(EventName.pcmEnable)
      elif not CS.cruiseState.enabled:
        events.add(EventName.pcmDisable)

    return events
