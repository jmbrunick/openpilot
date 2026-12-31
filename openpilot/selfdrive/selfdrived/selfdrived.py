#!/usr/bin/env python3
import os
import time
import threading

import openpilot.cereal.messaging as messaging

from openpilot.cereal import log
from opendbc.car.structs import car
from openpilot.cereal.visionipc import VisionStreamType
from msgq.visionipc import VisionIpcClient


from openpilot.common.params import Params
from openpilot.common.realtime import config_realtime_process, Priority, Ratekeeper, DT_CTRL
from openpilot.common.swaglog import cloudlog
from openpilot.common.gps import get_gps_location_service

from openpilot.selfdrive.car.car_events import CarEvents
from openpilot.selfdrive.controls.lib.blinker_lateral_pause import (
  preap_blinker_pause_hides_controls_mismatch,
)
from openpilot.selfdrive.locationd.helpers import PoseCalibrator, Pose
from openpilot.selfdrive.selfdrived.events import Events, ET
from openpilot.selfdrive.nap.blinker_turn_desire.cancel_reminder import (
  BlinkerCancelReminder, lane_change_state_from_model, set_chime_stage,
)
from openpilot.selfdrive.controls.lib.lat_low_visibility import PROLONGED_S as LOW_VIS_PROLONGED_S
from openpilot.selfdrive.selfdrived.helpers import ExcessiveActuationCheck, preap_not_in_drive_clears_mismatch
from openpilot.selfdrive.controls.lib.preap_driver_brake import (
  BrakeLongOverlap,
  brake_signal_disables,
  driver_brake_applied,
  preap_pedal_long,
)
from openpilot.selfdrive.selfdrived.valid_hold import InvalidHold
from openpilot.selfdrive.selfdrived.housekeeping_comm import (
  HOUSEKEEPING_SERVICES,
  classify_comm_issue,
  device_health_events,
  device_state_seen,
  housekeeping_silent_services,
)
from openpilot.selfdrive.selfdrived.preap_regen import (
  PreAPChimeState, RegenDemandCheck, gas_should_user_disable, orphan_pull_requests_enable,
  update_preap_chimes,
)
from openpilot.selfdrive.selfdrived.state import StateMachine
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager, set_offroad_alert

from openpilot.common.version import get_build_metadata
from openpilot.common.hardware import HARDWARE
from openpilot.system.manager.optional_procs import missing_required_processes

REPLAY = "REPLAY" in os.environ
SIMULATION = "SIMULATION" in os.environ
TESTING_CLOSET = "TESTING_CLOSET" in os.environ

LONGITUDINAL_PERSONALITY_MAP = {v: k for k, v in log.LongitudinalPersonality.schema.enumerants.items()}

ThermalStatus = log.DeviceState.ThermalStatus
State = log.SelfdriveState.OpenpilotState
PandaType = log.PandaState.PandaType
LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection
EventName = log.OnroadEvent.EventName
ButtonType = car.CarState.ButtonEvent.Type
SafetyModel = car.CarParams.SafetyModel
AlertLevel = log.DriverMonitoringState.AlertLevel
MonitoringPolicy = log.DriverMonitoringState.MonitoringPolicy

IGNORED_SAFETY_MODES = (SafetyModel.silent, SafetyModel.noOutput)


class SelfdriveD:
  def __init__(self, CP=None):
    self.params = Params()

    # Ensure the current branch is cached, otherwise the first cycle lags
    build_metadata = get_build_metadata()

    if CP is None:
      cloudlog.info("selfdrived is waiting for CarParams")
      self.CP = messaging.log_from_bytes(self.params.get("CarParams", block=True), car.CarParams)
      cloudlog.info("selfdrived got CarParams")
    else:
      self.CP = CP

    self.car_events = CarEvents(self.CP)

    self.pose_calibrator = PoseCalibrator()
    self.calibrated_pose: Pose | None = None
    self.excessive_actuation_check = ExcessiveActuationCheck(fingerprint=self.CP.carFingerprint)
    self.excessive_actuation = self.params.get("Offroad_ExcessiveActuation") is not None
    self.big_model_loading = False
    self.big_model_active = False
    self.big_model_failed = False
    self.big_model_ready_t = 0.

    # Setup sockets
    self.pm = messaging.PubMaster(['selfdriveState', 'onroadEvents'])

    self.gps_location_service = get_gps_location_service(self.params)
    self.gps_packets = [self.gps_location_service]
    self.sensor_packets = ["accelerometer", "gyroscope"]
    self.camera_packets = ["narrowRoadCameraState", "cabinCameraState", "wideRoadCameraState"]

    # TODO: de-couple selfdrived with card/conflate on carState without introducing controls mismatches
    self.car_state_sock = messaging.sub_sock('carState', timeout=20)

    ignore = self.sensor_packets + self.gps_packets + ['alertDebug', 'lateralManeuverPlan', 'pathObstacleNAP', 'pathObstacleVisionNAP']
    if SIMULATION:
      ignore += ['cabinCameraState', 'managerState']
    if REPLAY:
      # no vipc in replay will make them ignored anyways
      # sanitized fixtures omit cabinCameraState/managerState; ignore them in replay
      ignore += ['narrowRoadCameraState', 'wideRoadCameraState', 'cabinCameraState', 'managerState']
    # deviceState and managerState are housekeeping. A few seconds of silence
    # there must not fail the strict alive/freq/valid checks (commIssue).
    # A real death is handled below with a 10 s receive-timestamp window.
    ignore += list(HOUSEKEEPING_SERVICES)
    self.sm = messaging.SubMaster(['deviceState', 'pandaStates', 'peripheralState', 'modelV2', 'extrinsicsCalibration',
                                   'carOutput', 'driverMonitoringState', 'longitudinalPlan', 'deviceMotion', 'lateralDelay',
                                   'managerState', 'vehicleParameters', 'radarState', 'lateralTorqueParameters',
                                   'controlsState', 'carControl', 'driverAssistance', 'alertDebug', 'userBookmark',
                                   'audioFeedback', 'lateralManeuverPlan', 'pathObstacleVisionNAP'] + \
                                   self.camera_packets + self.sensor_packets + self.gps_packets,
                                  ignore_alive=ignore, ignore_avg_freq=ignore,
                                  ignore_valid=ignore, frequency=int(1/DT_CTRL))

    # read params
    self.is_metric = self.params.get_bool("IsMetric")
    self._low_vis_s = 0.0
    self.is_ldw_enabled = self.params.get_bool("IsLdwEnabled")
    self.disengage_on_accelerator = self.params.get_bool("DisengageOnAccelerator")
    self.chestnut_loading = self.params.get_bool("ChestnutLoading")
    self.chestnut_active = self.params.get("ChestnutActive")
    openpilot_enabled = self.params.get_bool("OpenpilotEnabledToggle")
    self.one_pedal_long = self.params.get_bool("EVOnePedalLong")
    self.nap_model_speed = self.params.get_bool("EVModelSpeed")  # replaces the ExperimentalMode gate (Pre-AP blend alerts)
    self.blinker_cancel_reminder = BlinkerCancelReminder()  # EV: "Cancel Turn Signal" after a finished turn / off-ramp
    self.obstacle_chime = True
    try:
      self.obstacle_chime = bool(self.params.get_bool("EVObstacleChime"))
    except Exception:
      self.obstacle_chime = True

    car_recognized = self.CP.brand != 'mock'

    # cleanup old params
    if not self.CP.alphaLongitudinalAvailable:
      self.params.remove("AlphaLongitudinalEnabled")

    self.CS_prev = car.CarState.new_message()
    self.AM = AlertManager()
    self.events = Events()

    self.initialized = False
    self.enabled = False
    self.active = False
    self.mismatch_counter = 0
    self.cruise_mismatch_counter = 0
    self.last_steering_pressed_frame = 0
    self.distance_traveled = 0
    self.last_functional_fan_frame = 0
    self.events_prev = []
    self.logged_comm_issue = None
    self._valid_hold = InvalidHold()      # NAP: a one-frame valid=False blip is not a commIssue
    self._locationd_hold = InvalidHold()  # NAP: same for locationdTemporaryError
    self.not_running_prev = None
    self.personality = self._personality_param = self.params.get("LongitudinalPersonality", return_default=True)
    self._follow_hud_dist = None
    self._follow_hud_until = 0.0
    self._wiper_hud_until = 0.0
    self.recalibrating_seen = False
    self.startup_cruise_checked = False
    self.dm_lockout_set = False
    self.dm_uncertain_alerted = False
    self.state_machine = StateMachine()
    self.rk = Ratekeeper(100, print_delay_threshold=None)
    self.prev_preap_chimes = PreAPChimeState()
    self._coop_exit_chime = None  # NAP co-op braking turn/exit chime detector (lazy import)
    self.preap_regen_demand = RegenDemandCheck()
    self.preap_brake_long = BrakeLongOverlap()

    # Determine startup event
    self.startup_event = EventName.startup if build_metadata.openpilot.comma_remote and build_metadata.tested_channel else EventName.startupMaster
    if HARDWARE.get_device_type() == 'mici':
      self.startup_event = None
    if not car_recognized:
      self.startup_event = EventName.startupNoCar
    elif car_recognized and self.CP.passive:
      self.startup_event = EventName.startupNoControl
    elif self.CP.secOcRequired and not self.CP.secOcKeyAvailable:
      self.startup_event = EventName.startupNoSecOcKey

    set_offroad_alert("Offroad_CarUnrecognized", not car_recognized)
    if not car_recognized and openpilot_enabled:
      self.events.add(EventName.carUnrecognized, static=True)
    elif self.CP.passive:
      self.events.add(EventName.dashcamMode, static=True)

  def update_events(self, CS):
    """Compute onroadEvents from carState"""

    self.events.clear()

    if self.sm['controlsState'].lateralControlState.which() == 'debugState':
      self.events.add(EventName.joystickDebug)
      self.startup_event = None

    loading = self.chestnut_loading
    if self.big_model_loading and not loading:
      self.big_model_ready_t = time.monotonic()
    self.big_model_loading = loading
    if self.big_model_loading:
      self.events.add(EventName.bigModelLoading)

    big_active = self.chestnut_active
    chestnut_present = self.sm['deviceState'].chestnutPresent
    model_unavailable = big_active is True and self.sm.seen['modelV2'] and not self.sm.alive['modelV2']
    big_failed = big_active is False or model_unavailable or (self.big_model_active and not chestnut_present)
    if big_failed and not self.big_model_failed:
      self.events.add(EventName.bigModelFailed)
      self.big_model_ready_t = time.monotonic()
    self.big_model_failed = big_failed

    # soft disable if the big model fails
    if big_active:
      self.big_model_active = True
    if not self.enabled and not model_unavailable:
      self.big_model_active = False

    if self.sm.recv_frame['lateralManeuverPlan'] > 0:
      self.events.add(EventName.lateralManeuver)
      self.startup_event = None
    elif self.sm.recv_frame['alertDebug'] > 0:
      self.events.add(EventName.longitudinalManeuver)
      self.startup_event = None

    # Add startup event
    if self.startup_event is not None:
      self.events.add(self.startup_event)
      self.startup_event = None

    # Don't add any more events if not initialized
    if not self.initialized:
      self.events.add(EventName.selfdriveInitializing)
      return

    # Check for user bookmark press
    if self.sm.updated['userBookmark']:
      prime_type = self.params.get("PrimeType")
      paired = prime_type is not None and int(prime_type) >= 0
      self.events.add(EventName.userBookmark if paired else EventName.userBookmarkNotPaired)

    # NAP bookmarkd voice note in progress
    if self.sm.updated['audioFeedback']:
      self.events.add(EventName.audioFeedback)

    # Don't add any more events while in dashcam mode
    if self.CP.passive:
      return

    # Block resume if cruise never previously enabled
    resume_pressed = any(be.type in (ButtonType.accelCruise, ButtonType.resumeCruise) for be in CS.buttonEvents)
    if not self.CP.pcmCruise and CS.vCruise > 250 and resume_pressed:
      self.events.add(EventName.resumeBlocked)

    # Handle DM
    if not self.CP.notCar:
      # Block engaging until lockout times out or ignition reset
      if self.sm['driverMonitoringState'].lockout and not self.dm_lockout_set:
        self.params.put_bool("DriverTooDistracted", True)
        self.dm_lockout_set = True
      elif not self.sm['driverMonitoringState'].lockout and self.dm_lockout_set:
        self.params.remove("DriverTooDistracted")
        self.dm_lockout_set = False
      # No entry conditions
      if self.sm['driverMonitoringState'].lockout or self.sm['driverMonitoringState'].alwaysOnLockout:
        self.events.add(EventName.tooDistracted)
      # Alerts
      if self.sm.updated['driverMonitoringState'] and self.sm['driverMonitoringState'].visionPolicyState.alwaysOnSleep.warning and \
         self.sm['driverMonitoringState'].alertLevel == AlertLevel.none:
        self.events.add(EventName.sleepWarning)
      vision_dm = self.sm['driverMonitoringState'].activePolicy == MonitoringPolicy.vision
      if self.sm['driverMonitoringState'].alertLevel == AlertLevel.one:
        self.events.add(EventName.driverDistracted1 if vision_dm else EventName.driverUnresponsive1)
      elif self.sm['driverMonitoringState'].alertLevel == AlertLevel.two:
        self.events.add(EventName.driverDistracted2 if vision_dm else EventName.driverUnresponsive2)
      elif self.sm['driverMonitoringState'].alertLevel == AlertLevel.three:
        self.events.add(EventName.driverDistracted3 if vision_dm else EventName.driverUnresponsive3)
      # Warn consistent DM uncertainty
      if self.sm['driverMonitoringState'].visionPolicyState.uncertainOffroadAlertPercent >= 100 and not self.dm_uncertain_alerted:
        set_offroad_alert("Offroad_DriverMonitoringUncertain", True)
        self.dm_uncertain_alerted = True

    # Add car events, ignore if CAN isn't valid
    if CS.canValid:
      car_events = self.car_events.update(CS, self.CS_prev, self.sm['carControl']).to_msg()
      self.events.add_from_msg(car_events)

      # Tesla Pre-AP lat/long engage and disengage prompts. Long follows
      # enableLongControl (stalk intent), not interceptor handshake and
      # not gas override. Brake / One-Pedal Long gas-from-rest are silent
      # long pauses (lat stays); a latched driver turn does not drop
      # long. Full cancel still chimes pedalCruiseDisabled. Override
      # (toggle Off) keeps enableLongControl true.
      if (self.CP.brand == "tesla"
          and self.CP.carFingerprint == "TESLA_MODEL_S_PREAP"
          and self.CP.openpilotLongitudinalControl
          and not self.CP.pcmCruise):
        pedal_long_active = bool(CS.cruiseState.enabled and getattr(CS, 'pedalLongActive', False))
        chimes, self.prev_preap_chimes = update_preap_chimes(
          lat_engaged=bool(CS.cruiseState.enabled),
          long_engaged=bool(getattr(CS, 'enableLongControl', False)),
          prev=self.prev_preap_chimes,
        )
        if chimes.long_engage:
          self.events.add(EventName.pedalCruiseEnabled)
        elif chimes.long_disengage and self.enabled:
          # A session openpilot never took (startup / noEntry) must reset
          # quietly. A real cancel still chimes: self.enabled is still true
          # until the state machine runs after this.
          self.events.add(EventName.pedalCruiseDisabled)
        # NAP co-op braking: lifting off while moving after a turn or exit
        # drops to steering-only; long is already paused, so chime here.
        if self._coop_exit_chime is None:
          from openpilot.selfdrive.nap.coop_braking.coop_braking import ExitChimeDetector
          self._coop_exit_chime = ExitChimeDetector()
        if self._coop_exit_chime.update(CS) and self.enabled:
          self.events.add(EventName.pedalCruiseDisabled)
        set_press = any(be.type == ButtonType.setCruise and be.pressed for be in CS.buttonEvents)
        use_pedal = True
        if set_press:
          try:
            use_pedal = bool(self.params.get_bool("NAPPedalEnabled"))
          except Exception:
            use_pedal = True
        if orphan_pull_requests_enable(
            cruise_enabled=bool(CS.cruiseState.enabled),
            op_enabled=bool(self.enabled),
            set_pressed=set_press,
            use_pedal=use_pedal,
            long_on=bool(getattr(CS, "enableLongControl", False)),
        ):
          self.events.add(EventName.pcmEnable)

        # Two shapes of "regen is not enough, add friction brake": the carstate
        # flag covers weak regen under-delivering an in-envelope request; the
        # demand check covers a planned deceleration the envelope cannot cover,
        # which the clamped actuator request hides from the car entirely. It
        # only triggers while the post-guard command is also at the rail.
        regen_demand_overflow = self.preap_regen_demand.update(
          pedal_long_active=pedal_long_active,
          brake_pressed=driver_brake_applied(CS),
          a_target=float(self.sm['longitudinalPlan'].aTarget),
          v_ego=CS.vEgo,
          a_cmd=float(self.sm['carControl'].actuators.accel),
        )
        if getattr(CS, 'pedalMaxRegen', False) or regen_demand_overflow:
          self.events.add(EventName.pedalMaxRegen)
        # Pedal RELEASE is the next 50 Hz command. Longer overlap is a
        # regression. Log it; do not alert or chime.
        fault, rising = self.preap_brake_long.update(
          driver_brake=driver_brake_applied(CS),
          pedal_long_active=bool(getattr(CS, "pedalLongActive", False)),
          dt=DT_CTRL,
        )
        if fault:
          self.events.add(EventName.preapBrakeLongActive)
          if rising:
            cloudlog.error("preapBrakeLongActive: driver brake down while pedal long still active")
      else:
        self.prev_preap_chimes = PreAPChimeState()
        self.preap_brake_long.reset()

      if self.CP.notCar:
        # wait for everything to init first
        if self.sm.frame > int(2. / DT_CTRL) and self.initialized:
          # body always wants to enable
          self.events.add(EventName.pcmEnable)

      # Disable on rising edge of accelerator or brake. Also disable on brake when speed > 0.
      #
      # Tesla Pre-AP hotfix:
      # On brake/regen press, keep lateral active but drop longitudinal only.
      # This mirrors expected "steering-only on brake" behavior for pedal-long cars.
      # One-Pedal Long On: rising gas is that same silent long pause, never
      # EventName.pedalPressed USER_DISABLE / full session cancel.
      # Pre-AP reads driverBrakeApplied. brakePressed stays false so this
      # path cannot see the pedal, and a true brakePressed must not be
      # treated as the switch. The Pre-AP branch below is long-only
      # (gasPressedOverride): lateral stays, a stalk pull resumes long.
      preap_steering_only_brake = preap_pedal_long(self.CP)
      brake_or_regen_disable = brake_signal_disables(
        preap_pedal=preap_steering_only_brake,
        driver_brake=driver_brake_applied(CS),
        prev_driver_brake=driver_brake_applied(self.CS_prev),
        brake_pressed=bool(CS.brakePressed),
        prev_brake_pressed=bool(self.CS_prev.brakePressed),
        regen_braking=bool(CS.regenBraking),
        prev_regen_braking=bool(self.CS_prev.regenBraking),
        standstill=bool(CS.standstill),
      )
      gas_disable = (
        CS.gasPressed and not self.CS_prev.gasPressed
        and gas_should_user_disable(
          disengage_on_accelerator=self.disengage_on_accelerator,
          one_pedal_long=preap_steering_only_brake and self.one_pedal_long,
        )
      )
      if gas_disable:
        self.events.add(EventName.pedalPressed)
      elif brake_or_regen_disable:
        if preap_steering_only_brake:
          self.events.add(EventName.gasPressedOverride)
        else:
          self.events.add(EventName.pedalPressed)

      # Audible alert when stock cruise was already on at startup, since openpilot will cancel it
      if not self.startup_cruise_checked:
        self.startup_cruise_checked = True
        if CS.cruiseState.enabled and not self.events.contains(ET.ENABLE) and not REPLAY:
          self.events.add(EventName.startupCruiseCanceled)

    # Temperature, disk space, and memory come from the last deviceState.
    # SubMaster keeps that sample while hardwared's publish loop stalls;
    # alive/freq going false must not zero these or hide a real overheat.
    ds = self.sm['deviceState']
    ds_seen = device_state_seen(self.sm.recv_time['deviceState'], self.sm.logMonoTime['deviceState'])
    if ds_seen:
      for health_name in device_health_events(
        ds.thermalStatus, ds.freeSpacePercent, ds.memoryUsagePercent,
        simulation=SIMULATION, overheated=ThermalStatus.overheated,
      ):
        self.events.add(getattr(EventName, health_name))

    # Alert if fan isn't spinning for 5 seconds
    if self.sm['peripheralState'].pandaType != log.PandaState.PandaType.unknown:
      fan_desired = ds.fanSpeedPercentDesired if ds_seen else 0
      if self.sm['peripheralState'].fanSpeedRpm < 500 and fan_desired > 50:
        # allow enough time for the fan controller in the panda to recover from stalls
        if (self.sm.frame - self.last_functional_fan_frame) * DT_CTRL > 15.0:
          self.events.add(EventName.fanMalfunction)
      else:
        self.last_functional_fan_frame = self.sm.frame

    # Handle calibration status
    cal_status = self.sm['extrinsicsCalibration'].calStatus
    if cal_status != log.ExtrinsicsCalibration.Status.calibrated:
      if getattr(self, '_lane_trim_offroad', False):
        set_offroad_alert("Offroad_LaneCenterTrim", False)
        self._lane_trim_offroad = False
      if cal_status == log.ExtrinsicsCalibration.Status.uncalibrated:
        self.events.add(EventName.calibrationIncomplete)
      elif cal_status == log.ExtrinsicsCalibration.Status.recalibrating:
        if not self.recalibrating_seen:
          set_offroad_alert("Offroad_Recalibration", True)
        self.recalibrating_seen = True
        self.events.add(EventName.calibrationRecalibrating)
      else:
        self.events.add(EventName.calibrationInvalid)

    # Lane departure warning
    if self.is_ldw_enabled and self.sm.valid['driverAssistance']:
      if self.sm['driverAssistance'].leftLaneDeparture or self.sm['driverAssistance'].rightLaneDeparture:
        self.events.add(EventName.ldw)

    # Model or camera cannot see the road. Lateral is easing toward the
    # driver in controlsd; this does not disengage and does not touch long.
    # A degrade latched past LOW_VIS_PROLONGED_S is never silent: it swaps
    # to a distinct, louder alert until it releases.
    if self.enabled and bool(getattr(self.sm['controlsState'], 'lowVisibility', False)):
      self._low_vis_s += DT_CTRL
      low_vis = getattr(EventName, 'lowVisibility', None)
      prolonged = getattr(EventName, 'lowVisibilityProlonged', None)
      if prolonged is not None and self._low_vis_s + 1e-9 >= LOW_VIS_PROLONGED_S:
        self.events.add(prolonged)
      elif low_vis is not None:
        self.events.add(low_vis)
    else:
      self._low_vis_s = 0.0

    # NAP cone_avoid take-over (controlsd only sets it in Active mode).
    if self.enabled and bool(getattr(self.sm['controlsState'], 'coneAvoidTakeOver', False)):
      cone_to = getattr(EventName, 'coneTakeOver', None)
      if cone_to is not None:
        self.events.add(cone_to)

    # NAP roundabout template alerts (controlsd holds ringTemplateAlert ~3 s).
    if self.enabled:
      rb_alert = int(getattr(self.sm['controlsState'], 'ringTemplateAlert', 0) or 0)
      rb_ev = {1: 'roundaboutTemplateLap', 2: 'roundaboutTemplateHandback', 3: 'roundaboutTemplateRefused'}.get(rb_alert)
      rb_ev = getattr(EventName, rb_ev, None) if rb_ev else None
      if rb_ev is not None:
        self.events.add(rb_ev)

    # NAP lane-center trim: once-per-drive recalibrate banner (no sound, no disengage).
    if bool(getattr(self.sm['controlsState'], 'laneCenterTrimAlert', False)):
      ev = getattr(EventName, 'laneCenterTrimRecalibrate', None)
      if ev is not None:
        self.events.add(ev)
      if not getattr(self, '_lane_trim_offroad', False):
        set_offroad_alert("Offroad_LaneCenterTrim", True)
        self._lane_trim_offroad = True

    # NAP model-speed blend: "Stopping for red light / stop sign" (confirmed stops only).
    if self.enabled and self.nap_model_speed:
      mb_stop = int(getattr(self.sm['longitudinalPlan'], 'napModelBlendStop', 0) or 0)
      mb_ev = {1: 'napStoppingRedLight', 2: 'napStoppingStopSign'}.get(mb_stop)
      mb_ev = getattr(EventName, mb_ev, None) if mb_ev else None
      if mb_ev is not None:
        self.events.add(mb_ev)

    # EV blinker turn auto-cancel fallback: turn / off-ramp finished but the blinker is still on.
    if self.enabled and self.sm.seen['modelV2']:
      model_v2 = self.sm['modelV2']
      # carState is not in selfdrived's SubMaster; it arrives on its own socket as CS.
      if self.blinker_cancel_reminder.update(
          CS, engaged=True, lane_change_state=lane_change_state_from_model(model_v2),
          dt=DT_CTRL, model=model_v2):
        ev = getattr(EventName, 'blinkerCancelReminder', None)
        if ev is not None:
          self.events.add(ev)
    elif not self.enabled:
      self.blinker_cancel_reminder.reset()
    set_chime_stage(self.blinker_cancel_reminder.chime)

    # Animal or person chime. Permanent, so it sounds engaged or not.
    # It does not enter the state machine as a disable or a no-entry.
    if self.obstacle_chime:
      try:
        from openpilot.selfdrive.controls.lib.path_obstacle import should_raise_chime
        if self.sm.updated['pathObstacleVisionNAP']:
          obs = self.sm['pathObstacleVisionNAP']
          if should_raise_chime(obs.chimed, obs.objectClass):
            chime = getattr(EventName, 'obstacleChime', None)
            if chime is not None:
              self.events.add(chime)
      except Exception:
        pass

    # ******************************************************************************************
    #  NOTE: To fork maintainers.
    #  Disabling or nerfing safety features will get you and your users banned from our servers.
    #  We recommend that you do not change these numbers from the defaults.
    if self.sm.updated['extrinsicsCalibration']:
      self.pose_calibrator.feed_extrinsics_calibration(self.sm['extrinsicsCalibration'])
    if self.sm.updated['deviceMotion']:
      device_motion = Pose.from_device_motion(self.sm['deviceMotion'])
      self.calibrated_pose = self.pose_calibrator.build_calibrated_pose(device_motion)

    if self.calibrated_pose is not None and not self.CP.notCar:
      excessive_actuation = self.excessive_actuation_check.update(self.sm, CS, self.calibrated_pose)
      if not self.excessive_actuation and excessive_actuation is not None:
        set_offroad_alert("Offroad_ExcessiveActuation", True, extra_text=str(excessive_actuation))
        self.excessive_actuation = True

    if self.excessive_actuation:
      self.events.add(EventName.excessiveActuation)
    # ******************************************************************************************

    # Handle lane change
    if self.sm['modelV2'].meta.laneChangeState == LaneChangeState.preLaneChange:
      direction = self.sm['modelV2'].meta.laneChangeDirection
      if (CS.leftBlindspot and direction == LaneChangeDirection.left) or \
         (CS.rightBlindspot and direction == LaneChangeDirection.right):
        self.events.add(EventName.laneChangeBlocked)
      else:
        if direction == LaneChangeDirection.left:
          self.events.add(EventName.preLaneChangeLeft)
        else:
          self.events.add(EventName.preLaneChangeRight)
    elif self.sm['modelV2'].meta.laneChangeState in (LaneChangeState.laneChangeStarting,
                                                    LaneChangeState.laneChangeFinishing):
      self.events.add(EventName.laneChange)

    # While not in Drive (R/P/other): hold the 3X/OP mismatch latch clear
    # so it is already gone before Drive return. Same cleanup as stalk
    # cancel. In-Drive checks and engagement are unchanged.
    if preap_not_in_drive_clears_mismatch(
        fingerprint=self.CP.carFingerprint,
        gear=CS.gearShifter,
    ):
      self.mismatch_counter = 0
      self.cruise_mismatch_counter = 0

    for i, pandaState in enumerate(self.sm['pandaStates']):
      # All pandas must match the list of safetyConfigs, and if outside this list, must be silent or noOutput
      if i < len(self.CP.safetyConfigs):
        safety_mismatch = pandaState.safetyModel != self.CP.safetyConfigs[i].safetyModel or \
                          pandaState.safetyParam != self.CP.safetyConfigs[i].safetyParam or \
                          pandaState.alternativeExperience != self.CP.alternativeExperience
      else:
        safety_mismatch = pandaState.safetyModel not in IGNORED_SAFETY_MODES

      # safety mismatch allows some time for pandad to set the safety mode and publish it back from panda.
      # Do not turn a blinker-turn hands-on override into controlsMismatch / full cancel.
      blinker_hides_mismatch = preap_blinker_pause_hides_controls_mismatch(
        brand=self.CP.brand, fingerprint=self.CP.carFingerprint,
        blocks_steer_disengage=self.car_events.blinker_lat_hold.blocks_steer_disengage)
      if ((safety_mismatch and self.sm.frame*DT_CTRL > 10.) or pandaState.safetyRxChecksInvalid or
          (self.mismatch_counter >= 200 and not blinker_hides_mismatch)):
        self.events.add(EventName.controlsMismatch)

      if log.PandaState.FaultType.relayMalfunction in pandaState.faults:
        self.events.add(EventName.relayMalfunction)

    # Handle HW and system malfunctions
    # Order is very intentional here. Be careful when modifying this.
    # All events here should at least have NO_ENTRY and SOFT_DISABLE.
    num_events = len(self.events)

    if self.big_model_active and big_failed:
      self.events.add(EventName.bigModelFailed)

    not_running = set(missing_required_processes(self.sm['managerState'].processes))
    if self.sm.recv_frame['managerState'] and len(not_running):
      if not_running != self.not_running_prev:
        cloudlog.event("process_not_running", not_running=not_running, error=True)
      self.not_running_prev = not_running
    if self.sm.recv_frame['managerState'] and not_running:
      self.events.add(EventName.processNotRunning)
    else:
      if not SIMULATION and not self.rk.lagging:
        if not self.sm.all_alive(self.camera_packets):
          self.events.add(EventName.cameraMalfunction)
        elif not self.sm.all_freq_ok(self.camera_packets):
          self.events.add(EventName.cameraFrameRate)
    if not REPLAY and self.rk.lagging:
      self.events.add(EventName.selfdrivedLagging)
    if self.CP.openpilotLongitudinalControl:
      if self.sm['radarState'].radarErrors.canError:
        self.events.add(EventName.canError)
      elif self.sm['radarState'].radarErrors.radarUnavailableTemporary:
        self.events.add(EventName.radarTempUnavailable)
      elif any(self.sm['radarState'].radarErrors.to_dict().values()):
        self.events.add(EventName.radarFault)
      elif getattr(self.sm['radarState'], "radarPreferFallback", False):
        fallback_evt = getattr(EventName, "radarPreferFallback", None)
        if fallback_evt is not None:
          self.events.add(fallback_evt)
      if getattr(self.sm['radarState'], "radarAlignAlert", False):
        align_evt = getattr(EventName, "radarAlignNeedsAdjustment", None)
        if align_evt is not None:
          self.events.add(align_evt)
    if CS.canTimeout:
      self.events.add(EventName.canBusMissing)
    elif not CS.canValid:
      self.events.add(EventName.canError)

    # generic catch-all. ideally, a more specific event should be added above instead
    has_disable_events = self.events.contains(ET.NO_ENTRY) and (self.events.contains(ET.SOFT_DISABLE) or self.events.contains(ET.IMMEDIATE_DISABLE))
    no_system_errors = (not has_disable_events) or (len(self.events) == num_events)
    # SIMULATION and REPLAY already omit managerState from the strict checks
    # because it is not published there. Don't newly require it.
    housekeeping_skip = ("managerState",) if (SIMULATION or REPLAY) else ()
    housekeeping_silent = housekeeping_silent_services(
      self.sm.recv_time, self.sm.logMonoTime, time.monotonic(),
      frame=self.sm.frame, dt=DT_CTRL, skip=housekeeping_skip,
    )
    # all_checks ignores deviceState and managerState. Driving services
    # still use the strict alive / freq / valid results below.
    # NAP: only a valid=False that holds for VALID_HOLD_S counts; evaluated every cycle so the timer never goes stale
    valid_ok = not self._valid_hold.update(not self.sm.all_valid(), self.sm.frame * DT_CTRL)
    comm_kind = None
    warmup_sec = 5.
    big_model_settling = self.big_model_loading or time.monotonic() < self.big_model_ready_t + warmup_sec
    if no_system_errors and not big_model_settling:  # the load holds modelV2 and friends back on purpose
      comm_kind = classify_comm_issue(
        all_alive=self.sm.all_alive(),
        all_freq_ok=self.sm.all_freq_ok(),
        all_valid=valid_ok,
        housekeeping_silent=housekeeping_silent,
      )
    if comm_kind == "commIssue":
      self.events.add(EventName.commIssue)
    elif comm_kind == "commIssueAvgFreq":
      self.events.add(EventName.commIssueAvgFreq)

    if comm_kind is not None:
      logs = {
        'invalid': [s for s, valid in self.sm.valid.items() if not valid],
        'not_alive': [s for s, alive in self.sm.alive.items() if not alive],
        'not_freq_ok': [s for s, freq_ok in self.sm.freq_ok.items() if not freq_ok],
        'housekeeping_silent': housekeeping_silent,
      }
      if logs != self.logged_comm_issue:
        cloudlog.event("commIssue", error=True, **logs)
        self.logged_comm_issue = logs
    else:
      self.logged_comm_issue = None

    if not self.CP.notCar and not big_model_settling:  # localization has nothing to work with during the load
      # the defaults of a message that was never received are not a localizer failure
      if self.sm.seen['deviceMotion'] and not self.sm['deviceMotion'].posenetOK:
        self.events.add(EventName.posenetInvalid)
      locationd_bad = self.sm.seen['deviceMotion'] and not self.sm['deviceMotion'].inputsOK
      if self._locationd_hold.update(bool(locationd_bad), self.sm.frame * DT_CTRL):
        self.events.add(EventName.locationdTemporaryError)
      if (self.sm.seen['vehicleParameters'] and not self.sm['vehicleParameters'].valid and cal_status == log.ExtrinsicsCalibration.Status.calibrated and
          not TESTING_CLOSET and (not SIMULATION or REPLAY)):
        self.events.add(EventName.paramsdTemporaryError)

    # conservative HW alert. if the data or frequency are off, locationd will throw an error
    if any((self.sm.frame - self.sm.recv_frame[s])*DT_CTRL > 10. for s in self.sensor_packets):
      self.events.add(EventName.sensorDataInvalid)

    if not REPLAY:
      # Check for mismatch between openpilot and car's PCM.
      # Pre-AP Tesla manages cruiseState.enabled via software FSM (not hardware PCM),
      # so treat it the same as pcmCruise for this check.
      preap_sw_cruise = (self.CP.brand == "tesla" and self.CP.carFingerprint == "TESLA_MODEL_S_PREAP"
                         and self.CP.openpilotLongitudinalControl and not self.CP.pcmCruise)
      effective_pcm_cruise = self.CP.pcmCruise or preap_sw_cruise
      cruise_mismatch = CS.cruiseState.enabled and (not self.enabled or not effective_pcm_cruise)
      self.cruise_mismatch_counter = self.cruise_mismatch_counter + 1 if cruise_mismatch else 0
      if self.cruise_mismatch_counter > int(6. / DT_CTRL):
        self.events.add(EventName.cruiseMismatch)

    # Send a "steering required alert" if saturation count has reached the limit
    if CS.steeringPressed:
      self.last_steering_pressed_frame = self.sm.frame
    recent_steer_pressed = (self.sm.frame - self.last_steering_pressed_frame)*DT_CTRL < 2.0
    controlstate = self.sm['controlsState']
    lac = getattr(controlstate.lateralControlState, controlstate.lateralControlState.which())
    if lac.active and not recent_steer_pressed and not self.CP.notCar:
      clipped_speed = max(CS.vEgo, 0.3)
      actual_lateral_accel = controlstate.curvature * (clipped_speed**2)
      desired_lateral_accel = self.sm['modelV2'].action.desiredCurvature * (clipped_speed**2)
      undershooting = abs(desired_lateral_accel) / abs(1e-3 + actual_lateral_accel) > 1.2
      turning = abs(desired_lateral_accel) > 1.0
      # TODO: lac.saturated includes speed and other checks, should be pulled out
      if undershooting and turning and lac.saturated:
        self.events.add(EventName.steerSaturated)

    # Check for FCW
    stock_long_is_braking = self.enabled and not self.CP.openpilotLongitudinalControl and CS.aEgo < -1.25
    model_fcw = self.sm['modelV2'].meta.hardBrakePredicted and not CS.brakePressed and not stock_long_is_braking
    planner_fcw = self.sm['longitudinalPlan'].fcw and self.enabled
    if (planner_fcw or model_fcw) and not self.CP.notCar:
      self.events.add(EventName.fcw)

    # GPS checks
    gps_ok = self.sm.recv_frame[self.gps_location_service] > 0 and (self.sm.frame - self.sm.recv_frame[self.gps_location_service]) * DT_CTRL < 2.0
    if not gps_ok and self.sm['deviceMotion'].inputsOK and (self.distance_traveled > 1500):
      self.events.add(EventName.noGps)
    if gps_ok:
      self.distance_traveled = 0
    self.distance_traveled += abs(CS.vEgo) * DT_CTRL

    # TODO: fix simulator
    if not SIMULATION or REPLAY:
      if self.sm['modelV2'].frameDropPerc > 1 and not big_model_settling:
        self.events.add(EventName.modeldLagging)

    # Decrement personality on distance button press
    if self.CP.openpilotLongitudinalControl:
      if any(not be.pressed and be.type == ButtonType.gapAdjustCruise for be in CS.buttonEvents):
        self.personality = (self.personality - 1) % 3
        self.params.put('LongitudinalPersonality', self.personality)
        self.events.add(EventName.personalityChanged)

    # Stock Follow Distance 1–7 HUD, same affordance as personalityChanged.
    # Read the param every frame (stalk writes it from card). First sample
    # only seeds; every later 1–7 change fires the 1.5 s toast.
    follow_dist = None
    try:
      raw = self.params.get("NAPFollowDistance", return_default=True)
      if raw is not None and raw != "":
        follow_dist = int(raw)
    except (TypeError, ValueError):
      follow_dist = None
    if follow_dist is None or follow_dist <= 0:
      try:
        plan_d = int(self.sm["longitudinalPlan"].napFollowDistance)
      except (TypeError, ValueError, KeyError):
        plan_d = 0
      if plan_d > 0:
        follow_dist = plan_d
    try:
      from openpilot.selfdrive.controls.lib.hypermile import poll_follow_distance_hud
      self._follow_hud_dist, announce = poll_follow_distance_hud(self._follow_hud_dist, follow_dist)
    except Exception:
      announce = (
        self._follow_hud_dist is not None
        and follow_dist is not None
        and int(follow_dist) != int(self._follow_hud_dist)
      )
      if follow_dist is not None:
        self._follow_hud_dist = int(follow_dist)
    try:
      if self.params.get_bool("NAPFollowHudPending"):
        announce = True
        self.params.put_bool("NAPFollowHudPending", False)
    except Exception:
      pass
    if announce:
      self._follow_hud_until = time.monotonic() + 1.5
    if time.monotonic() < self._follow_hud_until:
      follow_evt = getattr(EventName, "hypermileFollowChanged", None) or getattr(EventName, "followDistanceChanged", None)
      if follow_evt is not None:
        self.events.add(follow_evt)

    # NAP wiper Off↔Auto HUD. card/body sets NAPWiperHudPending on the
    # collar 0→1→0 flick; hold the toast ~2.5 s (same affordance as Follow).
    try:
      if self.params.get_bool("NAPWiperHudPending"):
        from openpilot.selfdrive.car.tesla.preap_body_controls import WIPER_HUD_DURATION_S
        self._wiper_hud_until = time.monotonic() + float(WIPER_HUD_DURATION_S)
        self.params.put_bool("NAPWiperHudPending", False)
    except Exception:
      pass
    if time.monotonic() < self._wiper_hud_until:
      wiper_evt = getattr(EventName, "napWiperChanged", None)
      if wiper_evt is not None:
        self.events.add(wiper_evt)

    # Gap lock bottom banner only while the planner is pulsing it.
    # Engaged is ~2 s (GAP_LOCK_ENGAGED_BANNER_S). Unavailable / lost stay
    # their short pulse. Soft clears publish no code. The under-MAX chip
    # reads gapLockM for the whole latch and does not use this event.
    gap_evt = getattr(EventName, "gapLock", None)
    if gap_evt is not None:
      gap_ev = 0
      try:
        gap_ev = int(getattr(self.sm["longitudinalPlan"], "gapLockEvent", 0) or 0)
      except Exception:
        gap_ev = 0
      from openpilot.selfdrive.controls.lib.gap_lock import gap_lock_banner_active
      if gap_lock_banner_active(gap_ev):
        self.events.add(gap_evt)

  def data_sample(self):
    _car_state = messaging.recv_one(self.car_state_sock)
    CS = _car_state.carState if _car_state else self.CS_prev

    self.sm.update(0)

    if not self.initialized:
      all_valid = CS.canValid and self.sm.all_checks()
      timed_out = self.sm.frame * DT_CTRL > 6.
      if all_valid or timed_out or (SIMULATION and not REPLAY):
        available_streams = VisionIpcClient.available_streams("camerad", block=False)
        if VisionStreamType.VISION_STREAM_NARROW_ROAD not in available_streams:
          self.sm.ignore_alive.append('narrowRoadCameraState')
          self.sm.ignore_valid.append('narrowRoadCameraState')
        if VisionStreamType.VISION_STREAM_WIDE_ROAD not in available_streams:
          self.sm.ignore_alive.append('wideRoadCameraState')
          self.sm.ignore_valid.append('wideRoadCameraState')

        if REPLAY and any(ps.controlsAllowed for ps in self.sm['pandaStates']):
          self.state_machine.state = State.enabled

        self.initialized = True
        cloudlog.event(
          "selfdrived.initialized",
          dt=self.sm.frame*DT_CTRL,
          timeout=timed_out,
          canValid=CS.canValid,
          invalid=[s for s, valid in self.sm.valid.items() if not valid],
          not_alive=[s for s, alive in self.sm.alive.items() if not alive],
          not_freq_ok=[s for s, freq_ok in self.sm.freq_ok.items() if not freq_ok],
          error=True,
        )

    # When the panda and selfdrived do not agree on controls_allowed
    # we want to disengage openpilot. However the status from the panda goes through
    # another socket other than the CAN messages and one can arrive earlier than the other.
    # Therefore we allow a mismatch for two samples, then we trigger the disengagement.
    if not self.enabled:
      self.mismatch_counter = 0

    # All pandas not in silent mode must have controlsAllowed when openpilot is enabled.
    # tesla_preap also drops controls_allowed on hands-on >= 2. A blinker-latched
    # driver turn already released lat; that disagreement is not a cancel.
    if self.enabled and any(not ps.controlsAllowed for ps in self.sm['pandaStates']
           if ps.safetyModel not in IGNORED_SAFETY_MODES):
      if preap_blinker_pause_hides_controls_mismatch(
          brand=self.CP.brand, fingerprint=self.CP.carFingerprint,
          blocks_steer_disengage=self.car_events.blinker_lat_hold.blocks_steer_disengage):
        self.mismatch_counter = 0
      else:
        self.mismatch_counter += 1

    return CS

  def update_alerts(self, CS):
    clear_event_types = set()
    if ET.WARNING not in self.state_machine.current_alert_types:
      clear_event_types.add(ET.WARNING)
    if self.enabled:
      clear_event_types.add(ET.NO_ENTRY)

    pers = LONGITUDINAL_PERSONALITY_MAP[self.personality]
    alerts = self.events.create_alerts(self.state_machine.current_alert_types, [self.CP, CS, self.sm, self.is_metric,
                                                                                self.state_machine.soft_disable_timer, pers])
    self.AM.add_many(self.sm.frame, alerts)
    self.AM.process_alerts(self.sm.frame, clear_event_types)

  def publish_selfdriveState(self, CS):
    # selfdriveState
    ss_msg = messaging.new_message('selfdriveState')
    ss_msg.valid = True
    ss = ss_msg.selfdriveState
    ss.enabled = self.enabled
    ss.active = self.active
    ss.state = self.state_machine.state
    ss.engageable = not self.events.contains(ET.NO_ENTRY)
    ss.personality = self.personality

    ss.alertText1 = self.AM.current_alert.alert_text_1
    ss.alertText2 = self.AM.current_alert.alert_text_2
    ss.alertSize = self.AM.current_alert.alert_size
    ss.alertStatus = self.AM.current_alert.alert_status
    ss.alertType = self.AM.current_alert.alert_type
    ss.alertSound = self.AM.current_alert.audible_alert
    ss.alertHudVisual = self.AM.current_alert.visual_alert

    self.pm.send('selfdriveState', ss_msg)

    # onroadEvents - logged every second or on change
    if (self.sm.frame % int(1. / DT_CTRL) == 0) or (self.events.names != self.events_prev):
      ce_send = messaging.new_message('onroadEvents', len(self.events))
      ce_send.valid = True
      ce_send.onroadEvents = self.events.to_msg()
      self.pm.send('onroadEvents', ce_send)
    self.events_prev = self.events.names.copy()

  def step(self):
    CS = self.data_sample()
    self.update_events(CS)
    if not self.CP.passive and self.initialized:
      self.enabled, self.active = self.state_machine.update(self.events)
    self.update_alerts(CS)

    self.publish_selfdriveState(CS)

    self.CS_prev = CS

  # file reads can block for 100+ ms when the disk is busy, so keep them off the 100 Hz loop
  def params_thread(self, evt):
    while not evt.is_set():
      self.chestnut_loading = self.params.get_bool("ChestnutLoading")
      self.chestnut_active = self.params.get("ChestnutActive")
      self.is_metric = self.params.get_bool("IsMetric")
      self.is_ldw_enabled = self.params.get_bool("IsLdwEnabled")
      self.disengage_on_accelerator = self.params.get_bool("DisengageOnAccelerator")
      self.one_pedal_long = self.params.get_bool("EVOnePedalLong")
      self.nap_model_speed = self.params.get_bool("EVModelSpeed")
      try:
        self.obstacle_chime = bool(self.params.get_bool("EVObstacleChime"))
      except Exception:
        self.obstacle_chime = True
      personality = self.params.get("LongitudinalPersonality", return_default=True)
      if personality != self._personality_param:
        self.personality = self._personality_param = personality
      time.sleep(0.1)

  def run(self):
    e = threading.Event()
    t = threading.Thread(target=self.params_thread, args=(e, ))
    try:
      t.start()
      while True:
        self.step()
        self.rk.monitor_time()
    finally:
      e.set()
      t.join()


def main():
  config_realtime_process(4, Priority.CTRL_HIGH)
  s = SelfdriveD()
  s.run()

if __name__ == "__main__":
  main()
