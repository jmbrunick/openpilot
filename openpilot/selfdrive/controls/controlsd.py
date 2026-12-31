#!/usr/bin/env python3
import math
from numbers import Number

from openpilot.cereal import log
from opendbc.car.structs import car
import openpilot.cereal.messaging as messaging
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.realtime import config_realtime_process, DT_CTRL, Priority, Ratekeeper
from openpilot.common.swaglog import cloudlog

from opendbc.car.car_helpers import interfaces
from opendbc.car.vehicle_model import VehicleModel
from openpilot.selfdrive.controls.lib.blinker_lateral_pause import BlinkerLateralHold, lat_active_with_blinker_pause
from openpilot.selfdrive.controls.lib.driver_lateral_handoff import (
  PARAM_DRIVER_LAT_HANDOFF, DriverLateralHandoff, apply_lat_authority,
  cs_hands_on_level, cs_real_brake_pressed, handoff_enabled,
  handoff_new_desired_curvature, lat_active_after_handoff,
  pin_desired_curvature_to_measured)
from opendbc.car.tesla.preap.lat_yield import UNDERTRACK_CURVATURE, roundabout_yield_context
from openpilot.selfdrive.controls.lib.cone_line import lane_room_m
from openpilot.selfdrive.controls.lib.path_object_response import AvoidShift, confirmed_from_msg
from openpilot.selfdrive.nap.cone_avoid.hook import ConeAvoid  # NAP cone_avoid (removable)
from openpilot.selfdrive.nap.lane_center_trim.trim import LaneCenterTrim  # NAP lane-center trim (removable)
from openpilot.selfdrive.nap.sharp_turn_offtrack.offtrack import SharpTurnOfftrack  # NAP sharp-turn off-tracking (removable)
from openpilot.selfdrive.nap.steer_blend.steer_blend import SteerBlendHook  # EV steer blend (Release / Blend)
from openpilot.selfdrive.controls.lib.cone_line_hold import PARAM_CONE_LINE_HOLD, ConeLineHold, lane_offset_from_model, lookahead_m
from openpilot.selfdrive.controls.lib.lat_low_visibility import (
  PARAM_LOW_VIS_BACKOFF, LowVisibility, fade_curvature, sun_ahead_from_fix)
from openpilot.selfdrive.controls.lib.radar_path_gate import model_path_xy
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.selfdrive.controls.lib.lane_change_nudge import TippedLaneChangeTorque
from openpilot.selfdrive.controls.lib.lane_change_turn import LaneChangeTurnHold, blinker_with_turn_hold
from openpilot.selfdrive.controls.lib.drive_helpers import MAX_LATERAL_ACCEL_NO_ROLL, clip_curvature
from openpilot.common.nap_preap import is_preap_car
from openpilot.selfdrive.mapd.roundabout import (
  live_map_roundabout_hint, roundabout_lateral_curvature_bias,
)
from openpilot.selfdrive.controls.lib.roundabout_guide import RoundaboutAssist
from openpilot.selfdrive.controls.lib.nap_roundabout_template import RoundaboutTemplateHook
from openpilot.selfdrive.controls.lib.latcontrol import LatControl
from openpilot.selfdrive.controls.lib.latcontrol_pid import LatControlPID
from openpilot.selfdrive.controls.lib.latcontrol_angle import LatControlAngle, STEER_ANGLE_SATURATION_THRESHOLD
from openpilot.selfdrive.controls.lib.latcontrol_curvature import LatControlCurvature
from openpilot.selfdrive.controls.lib.latcontrol_torque import LatControlTorque
from openpilot.selfdrive.controls.lib.gap_lock import slack_for_guard
from openpilot.selfdrive.controls.lib.longcontrol import LongControl
from openpilot.selfdrive.controls.lib.preap_lowspeed_pedal import PreAPLaunchCapBoost
from openpilot.selfdrive.controls.lib.preap_driver_brake import (
  driver_brake_applied,
  preap_longitudinal_active,
  preap_pedal_long,
  published_long_accel,
)
from openpilot.selfdrive.modeld.modeld import LAT_SMOOTH_SECONDS
from openpilot.selfdrive.locationd.helpers import PoseCalibrator, Pose
from openpilot.selfdrive.nap.pose_pitch_guard import PosePitchGuard

State = log.SelfdriveState.OpenpilotState
LaneChangeState = log.LaneChangeState

ACTUATOR_FIELDS = tuple(car.CarControl.Actuators.schema.fields.keys())


class Controls:
  def __init__(self) -> None:
    self.params = Params()
    self.cone_avoid = ConeAvoid(self.params)  # NAP cone_avoid
    self.lane_trim = LaneCenterTrim(self.params)  # NAP lane-center trim
    self.sharp_turn = SharpTurnOfftrack(self.params)  # NAP sharp-turn off-tracking
    cloudlog.info("controlsd is waiting for CarParams")
    self.CP = messaging.log_from_bytes(self.params.get("CarParams", block=True), car.CarParams)
    cloudlog.info("controlsd got CarParams")

    self.CI = interfaces[self.CP.carFingerprint](self.CP)

    self.sm = messaging.SubMaster(['lateralDelay', 'vehicleParameters', 'lateralTorqueParameters', 'modelV2', 'selfdriveState',
                                   'extrinsicsCalibration', 'deviceMotion', 'longitudinalPlan', 'lateralManeuverPlan', 'carState', 'carOutput',
                                   'driverMonitoringState', 'onroadEvents', 'driverAssistance', 'liveMapDataNAP', 'radarState',
                                   'gpsLocation', 'gpsLocationExternal', 'narrowRoadCameraState', 'coneLineNAP', 'pathObstacleVisionNAP'],
                                  poll='selfdriveState',
                                  ignore_alive=['narrowRoadCameraState', 'coneLineNAP', 'pathObstacleVisionNAP'],
                                  ignore_avg_freq=['narrowRoadCameraState', 'coneLineNAP', 'pathObstacleVisionNAP'],
                                  ignore_valid=['narrowRoadCameraState', 'coneLineNAP', 'pathObstacleVisionNAP'])
    self.pm = messaging.PubMaster(['carControl', 'controlsState'])

    self.steer_limited_by_safety = False
    self._is_preap = is_preap_car(self.CP)
    # Roundabout Steering Assist (EVRoundaboutAssist, Pre-AP only, default Off).
    self.rb_assist = RoundaboutAssist(self._is_preap, self.params)
    self.rb_template = RoundaboutTemplateHook(self._is_preap, self.params)  # NAP roundabout template
    self.curvature = 0.0
    self.desired_curvature = 0.0
    self.blinker_lat_hold = BlinkerLateralHold()
    self._lane_change_torque = TippedLaneChangeTorque()
    # Lane change -> driver turn: blinker hold + manual-turn lat pause.
    self._lane_change_turn = LaneChangeTurnHold()
    self._lat_active_prev = False
    self.steer_blend = SteerBlendHook(self.params, self._is_preap, DT_CTRL)  # EV steer blend
    # Default On (EVDriverLatHandoff=1) for Pre-AP. Re-read each cycle so
    # Settings → NAP can turn it Off immediately if gravel/wind misbehave.
    self.lat_handoff = DriverLateralHandoff(
      enabled=handoff_enabled(
        fingerprint=self.CP.carFingerprint,
        param_on=bool(self.params.get_bool(PARAM_DRIVER_LAT_HANDOFF))))
    self._lat_handoff = self.lat_handoff.update(
      engaged=False, lat_would_be_active=False,
      steering_torque=0.0, steering_rate_deg=0.0)
    # napStalkSeq rides the carState subscription above. Do not add another.
    self._nap_stalk_seq = 0
    self._nap_stalk_seen = False
    # Low-visibility fade. Default On. Does not touch longitudinal.
    self.low_vis = LowVisibility()
    self._low_vis = self.low_vis.update(enabled=False)
    self._raw_model_curvature = 0.0
    # Previous cycle's yield context. Card sends the same bits to panda
    # after this loop, so the next hands edge sees what panda already has.
    self._cmd_angle_prev = None
    self._under_prev = False
    self._rb_yield_prev = False
    # Cone-line offset hold. Default On. Identity until a real push.
    self.cone_hold = ConeLineHold()
    self.obstacle_avoid = AvoidShift()
    self._avoid_offset = 0.0
    self._cone_zone = False
    self._cone_out = self.cone_hold.update(
      enabled=False, engaged=False, cone=None, torque_nm=0.0, measured_k=0.0,
      model_k=0.0, path_x=None, path_y=None, v_ego=0.0, yielded=False,
      lat_active=False, dt=DT_CTRL)

    self.pose_calibrator = PoseCalibrator()
    self.calibrated_pose: Pose | None = None
    self.pose_pitch_guard = PosePitchGuard()
    self._last_pose_t: float | None = None
    self._guarded_pitch: float | None = None

    self.LoC = LongControl(self.CP)
    self._preap_launch_cap = PreAPLaunchCapBoost()
    self.VM = VehicleModel(self.CP)
    self.LaC: LatControl
    if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
      self.LaC = LatControlAngle(self.CP, self.CI, DT_CTRL)
    elif self.CP.steerControlType == car.CarParams.SteerControlType.curvature:
      self.LaC = LatControlCurvature(self.CP, self.CI, DT_CTRL)
    elif self.CP.lateralTuning.which() == 'pid':
      self.LaC = LatControlPID(self.CP, self.CI, DT_CTRL)
    elif self.CP.lateralTuning.which() == 'torque':
      self.LaC = LatControlTorque(self.CP, self.CI, DT_CTRL)

  def update(self):
    self.sm.update(15)
    if self.sm.updated["extrinsicsCalibration"]:
      self.pose_calibrator.feed_extrinsics_calibration(self.sm['extrinsicsCalibration'])
    if self.sm.updated["deviceMotion"]:
      device_motion = Pose.from_device_motion(self.sm['deviceMotion'])
      self.calibrated_pose = self.pose_calibrator.build_calibrated_pose(device_motion)
      if self._is_preap:
        pose_t = float(self.sm.logMonoTime['deviceMotion']) * 1e-9
        pose_dt = 0.05 if self._last_pose_t is None else max(0.02, min(0.25, pose_t - self._last_pose_t))
        self._last_pose_t = pose_t
        v_pose = float(self.calibrated_pose.velocity.x) if self.sm['deviceMotion'].velocityDevice.valid else None
        self._guarded_pitch = self.pose_pitch_guard.update(
          float(self.calibrated_pose.orientation.y), float(self.sm['carState'].vEgo), v_pose, pose_dt,
        )

  def _update_low_visibility(self, engaged: bool):
    """Scale lateral authority when the camera or the model cannot see the road.

    Longitudinal is not read or written here. Off (or disengaged) is identity.
    """
    try:
      param_on = bool(self.params.get_bool(PARAM_LOW_VIS_BACKOFF))
    except Exception:
      param_on = True
    model = self.sm['modelV2']
    try:
      lane_probs = [float(p) for p in model.laneLineProbs]
    except Exception:
      lane_probs = []
    try:
      edge_stds = [float(s) for s in model.roadEdgeStds]
    except Exception:
      edge_stds = []
    try:
      path_t = [float(t) for t in model.position.t]
      path_y = [float(y) for y in model.position.yStd]
    except Exception:
      path_t, path_y = [], []
    integ = None
    if self.sm.recv_frame.get('narrowRoadCameraState', 0) > 0:
      try:
        integ = int(self.sm['narrowRoadCameraState'].integLines)
      except Exception:
        integ = None
    sun_ahead = False
    for key in ('gpsLocationExternal', 'gpsLocation'):
      if self.sm.recv_frame.get(key, 0) <= 0:
        continue
      fix = self.sm[key]
      ahead = sun_ahead_from_fix(
        latitude=fix.latitude, longitude=fix.longitude,
        unix_timestamp_millis=fix.unixTimestampMillis,
        bearing_deg=fix.bearingDeg,
        horizontal_accuracy_m=fix.horizontalAccuracy)
      if ahead is not None:
        sun_ahead = bool(ahead)
        break
    # Same carState subscription controlsd already has. No new socket.
    # Measured curvature is self.curvature (steered). Model curvature is
    # the desired curvature this loop already reads for the lateral target.
    try:
      cs = self.sm['carState']
      v_ego = float(cs.vEgo)
      blinker = bool(cs.leftBlinker or cs.rightBlinker)
    except Exception:
      v_ego = 0.0
      blinker = False
    try:
      if self.sm.valid['lateralManeuverPlan']:
        model_k = float(self.sm['lateralManeuverPlan'].desiredCurvature)
      else:
        model_k = float(model.action.desiredCurvature)
    except Exception:
      model_k = 0.0
    # Same liveMapDataNAP read the lateral-yield roundabout flag uses.
    # In or within 40 m: roundabout_yield_context. No new socket.
    try:
      md = self.sm['liveMapDataNAP'] if self.sm.alive.get('liveMapDataNAP', False) else None
      hint = live_map_roundabout_hint(md)
      near_roundabout = bool(
        hint is not None and roundabout_yield_context(
          hint.on_roundabout, hint.approaching, hint.distance_m))
    except Exception:
      near_roundabout = False
    return self.low_vis.update(
      enabled=bool(engaged) and param_on,
      lane_probs=lane_probs, edge_stds=edge_stds,
      path_t=path_t, path_y_std=path_y, integ_lines=integ,
      sun_ahead=sun_ahead, dt=DT_CTRL,
      v_ego=v_ego, blinker=blinker,
      yielded=bool(self._lat_handoff.yielded),
      measured_curvature=float(self.curvature),
      model_curvature=model_k,
      near_roundabout=near_roundabout)

  def _cone_curvature(self, model_k: float, CS) -> float:
    """Shift the lateral target onto the driver's line after a cone-line push.

    Returns model_k unchanged until that push has already yielded lateral.
    Does not read or write longitudinal.
    """
    # Load (Oct 14 route 196, core 4 saturated): param read at 1 Hz, not 100 Hz.
    self._lc_frame = getattr(self, "_lc_frame", -1) + 1
    if self._lc_frame % 100 == 0 or not hasattr(self, "_cone_hold_enabled"):
      try:
        self._cone_hold_enabled = bool(self.params.get_bool(PARAM_CONE_LINE_HOLD))
      except Exception:
        self._cone_hold_enabled = True
    enabled = self._cone_hold_enabled
    cone = None
    if self.sm.seen.get("coneLineNAP", False) and self.sm.alive.get("coneLineNAP", False):
      cone = self.sm["coneLineNAP"]
    cone_active = bool(getattr(cone, "active", False)) if cone is not None else False
    cone_releasing = bool(getattr(cone, "releasing", False)) if cone is not None else False
    # Inside a cone corridor the low-visibility fade must not undo the cone shift.
    self._cone_zone = cone_active or cone_releasing or self.cone_hold.busy
    path_x = path_y = None
    lane_offset = lane_centre = None
    cone_shift = 0.0
    # Bug fix (Oct 21 route 1b8 seg 11): the cone would-steer shift used to be read only in the
    # else branch below, i.e. only when the cone zone was inactive, so it was
    # always 0 exactly when needed. Read it unconditionally and log it. It stays
    # log-only: the legacy shift is NOT passed to the hold (cone_shift stays 0);
    # actuation belongs to selfdrive/nap/cone_avoid behind EVConeAvoid.
    try:
      self._legacy_cone_shift_log = float(getattr(cone, "wouldSteer", 0.0)) if cone is not None else 0.0
    except (TypeError, ValueError):
      self._legacy_cone_shift_log = 0.0
    if self._cone_zone:
      # Model geometry changes at 20 Hz (modelV2); recompute only then.
      cone_geom = getattr(self, "_cone_geom", None)
      if self.sm.updated.get("modelV2", False) or cone_geom is None:
        px, py = model_path_xy(self.sm["modelV2"])
        try:
          lo, lc = lane_offset_from_model(self.sm["modelV2"], lookahead_m(float(CS.vEgo)))
        except Exception:
          lo = lc = None
        cone_geom = (px, py, lo, lc)
        self._cone_geom = cone_geom
      path_x, path_y, lane_offset, lane_centre = cone_geom
    else:
      self._cone_geom = None
    self._cone_out = self.cone_hold.update(
      enabled=enabled,
      shift_enabled=True,  # automatic cone corridor shift, independent of Hold my line
      engaged=bool(self.sm["selfdriveState"].enabled),
      cone=cone,
      torque_nm=float(CS.steeringTorque),
      measured_k=float(self.curvature),
      model_k=float(model_k),
      path_x=path_x,
      path_y=path_y,
      v_ego=float(CS.vEgo),
      yielded=bool(self._lat_handoff.yielded),
      lat_active=bool(self._lat_active_prev),
      dt=DT_CTRL,
      lane_offset=lane_offset,
      lane_center_la=lane_centre,
      cone_shift=cone_shift,
      steering_pressed=bool(CS.steeringPressed),
    )
    return float(self._cone_out.curvature)

  def _obstacle_avoid_curvature(self, model_k: float, CS, lat_active: bool) -> float:
    """Gentle in-lane shift away from a radar+vision confirmed roadside object.

    Steer zone only (beyond ~1 ft of our path edge, inside the chime zones).
    Not while a cone shift / hold is steering. Wheel push or gas override.
    """
    # Load (Oct 14 route 196): decode the object / lane room only when a new
    # pathObstacleVisionNAP or modelV2 arrives (<= 20 Hz), not every 100 Hz loop.
    if self.sm.updated.get("pathObstacleVisionNAP", False) or self.sm.updated.get("modelV2", False) \
        or not hasattr(self, "_avoid_in"):
      obj = None
      try:
        if self.sm.seen.get("pathObstacleVisionNAP", False):
          age = (self.sm.logMonoTime["carState"] - self.sm.logMonoTime["pathObstacleVisionNAP"]) * 1e-9
          obj = confirmed_from_msg(self.sm["pathObstacleVisionNAP"], float(age))
      except Exception:
        obj = None
      room = None
      if obj is not None:
        try:
          # Object right (lateral > 0) -> move left: room toward the left lane line (side -1 helper).
          room = lane_room_m(self.sm["modelV2"], -1 if obj.lateral > 0 else 1)
        except Exception:
          room = None
      self._avoid_in = (obj, room)
    obj, room = self._avoid_in
    cone_busy = bool(self._cone_out.active)
    av = self.obstacle_avoid
    # Idle fast path: nothing confirmed and the shift is fully at rest.
    if obj is None and av.shift == 0.0 and not av._releasing and av._hold_s == 0.0 and av._gain == 1.0:
      self._avoid_offset = 0.0
      return model_k
    shift = self.obstacle_avoid.update(
      None if cone_busy else obj, v_ego=float(CS.vEgo), gas_pressed=bool(CS.gasPressed),
      steering_pressed=bool(CS.steeringPressed) or bool(self._lat_handoff.yielded),
      lat_active=lat_active, dt=DT_CTRL, lane_room=room)
    self._avoid_offset = 0.0 if cone_busy else float(shift)
    if self._avoid_offset == 0.0:
      return model_k
    x = max(lookahead_m(float(CS.vEgo)), 1.0)
    delta_k = max(-0.02, min(0.02, 2.0 * self._avoid_offset / (x * x)))
    return model_k + delta_k

  def state_control(self):
    CS = self.sm['carState']

    # Update VehicleModel
    lp = self.sm['vehicleParameters']
    x = max(lp.stiffnessFactor, 0.1)
    sr = max(lp.steerRatio, 0.1)
    self.VM.update_params(x, sr)

    steer_angle_without_offset = math.radians(CS.steeringAngleDeg - lp.angleOffsetDeg)
    self.curvature = -self.VM.calc_curvature(steer_angle_without_offset, CS.vEgo, lp.roll)

    # Update Torque Params
    if isinstance(self.LaC, LatControlTorque):
      torque_params = self.sm['lateralTorqueParameters']
      if self.sm.all_checks(['lateralTorqueParameters']) and torque_params.useParams:
        self.LaC.update_torque_parameters(torque_params.latAccelFactorFiltered, torque_params.latAccelOffsetFiltered,
                                           torque_params.frictionCoefficientFiltered)

    long_plan = self.sm['longitudinalPlan']
    model_v2 = self.sm['modelV2']

    CC = car.CarControl.new_message()
    CC.enabled = self.sm['selfdriveState'].enabled

    # Check which actuators can be enabled
    standstill = abs(CS.vEgo) <= max(self.CP.minSteerSpeed, 0.3) or CS.standstill
    # Driver-turn lamps latch through flash gaps. Soft-lat Off still pauses
    # lat on that latch; Soft-lat On keeps latActive and lets handoff
    # inhibit re-enable. ALC keep-alive flashes must not latch a driver
    # turn: gate while laneChangeState != off, and on a stalk tip
    # (LEFT/RIGHT then IDLE within 0.40s) so latActive stays up for
    # DesireHelper. A held stalk past that window is a turn at any speed
    # when ALC is not latched. During ALC / leftover keep-alive,
    # same-direction stalk must stay on >1.0s to steal ALC as a turn.
    alc_active = model_v2.meta.laneChangeState != LaneChangeState.off
    # Tipped ALC stays armed through lamp flash-dark gaps. Same-direction
    # torque is the confirm, not a soft-lat release. An emergency yank
    # still frees the EPS immediately.
    lc_state = model_v2.meta.laneChangeState
    tipped_alc = lc_state in (
      LaneChangeState.preLaneChange,
      LaneChangeState.laneChangeStarting,
      LaneChangeState.laneChangeFinishing,
    )
    if model_v2.meta.laneChangeDirection == log.LaneChangeDirection.left:
      nudge_dir = 1
    elif model_v2.meta.laneChangeDirection == log.LaneChangeDirection.right:
      nudge_dir = 2
    else:
      nudge_dir = 0
    # Emergency (spike / opposite) or a sustained same-direction takeover
    # (held until the hands come off) yields lateral now; only the
    # emergency also disengages (car_specific steerDisengage).
    # Resting EPAS offset (~+0.25 Nm on this car). Relative torque keeps a
    # hands-off reading from looking like a left-lane nudge.
    driver_tq = float(CS.steeringTorque) - float(self.lat_handoff.rest_bias)
    self._lane_change_torque.update(
      torque_nm=driver_tq, hands_on_level=cs_hands_on_level(CS),
      direction=nudge_dir, tipped=tipped_alc, dt=DT_CTRL)
    lane_change_confirm = self._lane_change_torque.confirm
    # Turning the wheel well past a lane change in its direction ends the
    # change (DesireHelper) and becomes a manual driver turn here: keep the
    # blinker until the turn completes, pause lat like a latched stalk.
    turn_hold_dir = self._lane_change_turn.update(
      lc_state=lc_state, lc_direction=nudge_dir, steering_angle_deg=float(CS.steeringAngleDeg),
      torque_nm=driver_tq, lat_active=self._lat_active_prev,
      v_ego=float(CS.vEgo), stalk_state=getattr(CS, 'turnSignalStalkState', 0),
      engaged=bool(CC.enabled), dt=DT_CTRL)
    # Soft yield frees the EPS the same way blinker pause does (latActive
    # false → DAS_steeringControlType=0). Do not keep latActive and track
    # measured angle — that is follow-the-rim holding, not a free wheel.
    # Handoff still sees the pre-yield bit so it does not reset itself.
    # Longitudinal / enabled are untouched. ALC is not this path.
    # Soft-lat On: lamp latch must not clear latActive. Soft-lat Off:
    # keep today's blinker lat-pause so a held turn still frees the wheel.
    self.lat_handoff.enabled = handoff_enabled(
      fingerprint=self.CP.carFingerprint,
      param_on=bool(self.params.get_bool(PARAM_DRIVER_LAT_HANDOFF)))
    lat_would_be_active = lat_active_with_blinker_pause(
      active=self.sm['selfdriveState'].active,
      steer_fault_temporary=CS.steerFaultTemporary,
      steer_fault_permanent=CS.steerFaultPermanent,
      standstill=standstill,
      steer_at_standstill=self.CP.steerAtStandstill,
      left_blinker=CS.leftBlinker,
      right_blinker=CS.rightBlinker,
      steering_pressed=CS.steeringPressed,
      steering_disengage=bool(getattr(CS, 'steeringDisengage', False)),
      engaged=bool(self.sm['selfdriveState'].enabled),
      hold=self.blinker_lat_hold,
      alc_active=alc_active,
      v_ego=CS.vEgo,
      stalk_state=getattr(CS, 'turnSignalStalkState', 0),
      soft_lat_on=self.lat_handoff.enabled,
      driver_turn=self._lane_change_turn.turning,
    )
    # Pre-AP: brake and a long pause keep lateral, but must not log longActive
    # or a decel the interceptor is not executing. Other cars keep the stock
    # formula (enabled, no longitudinal override, openpilot longitudinal).
    preap_pedal = preap_pedal_long(self.CP)
    CC.longActive = preap_longitudinal_active(
      enabled=CC.enabled,
      longitudinal_override=any(e.overrideLongitudinal for e in self.sm['onroadEvents']),
      openpilot_longitudinal=self.CP.openpilotLongitudinalControl,
      preap_pedal=preap_pedal,
      enable_long_control=bool(getattr(CS, "enableLongControl", False)),
      driver_brake=driver_brake_applied(CS),
    )
    # turn_active is the latched driver-turn blinker (not ALC, not the
    # post-turn hand-on hold). Soft-lat ORs that with v_ego < 10 mph
    # as re-enable inhibit + falling-edge enter-yield. Soft-lat Off
    # ignores it (identity).
    # In-session stalk pull: clear a lateral yield. Seq lives on carState.
    stalk_seq = int(getattr(CS, "napStalkSeq", 0) or 0) & 0xFF
    if self._nap_stalk_seen and stalk_seq != self._nap_stalk_seq:
      self.lat_handoff.driver_resume_request()
    self._nap_stalk_seen = True
    self._nap_stalk_seq = stalk_seq
    # EV steer blend: in Blend mode the release/yield never starts (the blend
    # below handles driver pushes instead). Release mode is unchanged.
    self.steer_blend.check_escape(CS, engaged=bool(CC.enabled),
                                 blinker_turn=bool(self.blinker_lat_hold.turn_active))
    steer_blend_on = self.steer_blend.suppress_release()
    self._lat_handoff = self.lat_handoff.update(
      engaged=bool(CC.enabled),
      lat_would_be_active=bool(lat_would_be_active),
      steering_torque=float(CS.steeringTorque),
      steering_rate_deg=float(CS.steeringRateDeg),
      alc_active=alc_active,
      blinker_paused=bool(self.blinker_lat_hold.turn_active),
      hands_on_level=cs_hands_on_level(CS),
      tracking_error=float(self.desired_curvature - self.curvature),
      brake_applied=cs_real_brake_pressed(CS),
      a_ego=float(CS.aEgo),
      v_ego=float(CS.vEgo),
      emergency_yank=bool(self._lane_change_torque.release),
      lane_change_confirm=bool(lane_change_confirm),
      commanded_angle_deg=self._cmd_angle_prev,
      roundabout_yield=bool(self._rb_yield_prev),
      undertrack=bool(self._under_prev),
      ring_hold=bool(self.rb_template.ring_hold),
      steering_angle_deg=float(CS.steeringAngleDeg),
      steering_pressed=bool(CS.steeringPressed),
      model_curvature=float(self._raw_model_curvature),
      measured_curvature=float(self.curvature),
    )
    if self.steer_blend.escape_entered():
      # Past-the-cap escape: free the wheel now through Release.
      self.lat_handoff.force_yield()
      self._lat_handoff = self.lat_handoff.output()
    elif steer_blend_on:
      # Blend mode: drop any yield / take-back and report full authority.
      # Resting-torque offsets learned above are kept.
      self.lat_handoff.reset()
      self._lat_handoff = self.lat_handoff._identity()
    self.steer_blend.note_handoff(
      engaged=bool(CC.enabled), yielded=bool(self._lat_handoff.yielded),
      authority=float(self._lat_handoff.authority),
      blinker_turn=bool(self.blinker_lat_hold.turn_active))
    self._low_vis = self._update_low_visibility(bool(CC.enabled))
    CC.latActive = lat_active_after_handoff(
      lat_would_be_active, self._lat_handoff.yielded)
    self._lat_active_prev = bool(CC.latActive)

    actuators = CC.actuators
    actuators.longControlState = self.LoC.long_control_state

    # Keep the indicator flashing while ALC is armed or in progress. Pre-AP
    # carcontroller TXes DAS_bodyControls from CC.leftBlinker / rightBlinker.
    CC.leftBlinker, CC.rightBlinker = blinker_with_turn_hold(
      DesireHelper.lane_change_keep_blinker(
        model_v2.meta.laneChangeState, model_v2.meta.laneChangeDirection),
      turn_hold_dir)

    if not CC.latActive:
      self.LaC.reset()
    if not CC.longActive:
      self.LoC.reset()

    # accel PID loop
    pid_accel_limits = self.CI.get_pid_accel_limits(self.CP, CS.vEgo, CS.vCruise * CV.KPH_TO_MS)
    lead_v_rel = lead_d_rel = lead_slack = lead_a_lead = None
    lead_obj = None
    if self.sm.valid['radarState'] and self.sm['radarState'].leadOne.present:
      lead = self.sm['radarState'].leadOne
      lead_obj = lead
      lead_d_rel = float(lead.dRel)
      lead_v_rel = float(CS.vEgo) - float(lead.vLead)
      gap_lock_m = getattr(long_plan, "gapLockM", 0.0)
      lead_slack = slack_for_guard(lead_d_rel, float(lead.vLead), float(long_plan.tFollow), gap_lock_m)
      lead_a_lead = float(lead.aLeadK)
    if self._is_preap:
      pid_accel_limits = self._preap_launch_cap.apply(
        pid_accel_limits, dt=DT_CTRL, long_active=bool(CC.longActive),
        should_stop=bool(long_plan.shouldStop), fcw=bool(long_plan.fcw),
        v_ego=float(CS.vEgo), a_target=float(long_plan.aTarget), t_follow=float(long_plan.tFollow),
        lead_present=lead_obj is not None,
        lead_v=float(lead_obj.vLead) if lead_obj is not None else 0.0,
        lead_d=float(lead_obj.dRel) if lead_obj is not None else 0.0,
        lead_model_prob=float(getattr(lead_obj, "modelProb", 0.0)) if lead_obj is not None else 0.0,
      )
    actuators.accel = published_long_accel(
      long_active=bool(CC.longActive),
      preap_pedal=preap_pedal,
      loc_accel=self.LoC.update(
        CC.longActive, CS, long_plan.aTarget, long_plan.shouldStop, pid_accel_limits,
        lead_v_rel=lead_v_rel, lead_d_rel=lead_d_rel, lead_slack=lead_slack,
        lead_fcw=bool(long_plan.fcw),
        lead_v_ego=float(CS.vEgo), lead_v_cruise=float(CS.vCruise) * CV.KPH_TO_MS,
        lead_a_lead=lead_a_lead,
      ),
    )

    # Steering PID loop and lateral MPC
    # Reset desired curvature to current to avoid violating the limits on engage.
    # Yield (and soft-lat Off blinker pause) clear latActive (EPS free).
    # Pin to the wheel while lat is down so resume clips from there.
    # Soft-lat On does not drop lat on lamp latch; after a yielded turn
    # the falling blinker enters yield and the normal 0.15 s confirm +
    # 1 s blend owns take-back. Hands still on stay yielded.
    if self.sm.valid['lateralManeuverPlan']:
      model_or_plan_curvature = self.sm['lateralManeuverPlan'].desiredCurvature
    else:
      model_or_plan_curvature = model_v2.action.desiredCurvature
    rb_hint = live_map_roundabout_hint(self.sm['liveMapDataNAP'] if self.sm.valid.get('liveMapDataNAP', False) else None)
    is_rhd = bool(self.sm['driverMonitoringState'].isRHD) if self.sm.valid.get('driverMonitoringState', False) else False
    # Map-guided ring curvature blend (identity unless the toggle is On near a mapped ring).
    # The hint is read by alive, not valid: liveMapDataNAP is invalid without a speed match.
    rb_assist_hint = rb_hint
    if rb_assist_hint is None and self.sm.alive.get('liveMapDataNAP', False):
      rb_assist_hint = live_map_roundabout_hint(self.sm['liveMapDataNAP'])
    yaw_rate = float(self.calibrated_pose.angular_velocity.z) if self.calibrated_pose is not None else 0.0
    model_or_plan_curvature = self.rb_assist.update(
      self.sm, t=float(self.sm.logMonoTime['carState']) * 1e-9, v_ego=float(CS.vEgo), yaw_rate=yaw_rate,
      model_k=float(model_or_plan_curvature), lat_active=bool(CC.latActive) and not bool(self._lat_handoff.yielded),
      maneuver_active=bool(self.sm.valid['lateralManeuverPlan']), lane_change_active=bool(alc_active),
      hint=rb_assist_hint, model_v2=model_v2, stalk_state=int(getattr(CS, 'turnSignalStalkState', 0) or 0),
      steering_pressed=bool(CS.steeringPressed), steering_torque=float(CS.steeringTorque))
    model_or_plan_curvature = self.rb_template.update(  # NAP roundabout template (identity unless steering a ring)
      self.sm, CS, t=float(self.sm.logMonoTime['carState']) * 1e-9, yaw_rate=yaw_rate,
      model_k=float(model_or_plan_curvature), k_in=float(model_or_plan_curvature),
      lat_active=bool(CC.latActive) and not bool(self._lat_handoff.yielded), yielded=bool(self._lat_handoff.yielded),
      lane_change=bool(alc_active) or bool(self.sm.valid['lateralManeuverPlan']), hint=rb_assist_hint,
      assist_active=bool(self.rb_assist.active))
    rb_bias = roundabout_lateral_curvature_bias(
      rb_hint, is_rhd=is_rhd,
    )
    rb_bias = 0.0 if self.rb_template.active else rb_bias
    # The legacy outer bias never stacks on the assist.
    model_or_plan_curvature = float(model_or_plan_curvature) + (0.0 if self.rb_assist.active else rb_bias)
    # Raw model curvature feeds the fight-hold resume (not the faded command).
    self._raw_model_curvature = float(model_or_plan_curvature)
    # Cone-line hold, after a real push, aims the re-take at the driver's
    # line. Identity otherwise. Longitudinal accel above is unchanged.
    model_or_plan_curvature = self._cone_curvature(float(model_or_plan_curvature), CS)
    model_or_plan_curvature = self._obstacle_avoid_curvature(float(model_or_plan_curvature), CS, bool(CC.latActive))
    model_or_plan_curvature = self.cone_avoid.apply(model_or_plan_curvature, CS, self.sm, dt=DT_CTRL,  # NAP cone_avoid
      lat_active=bool(CC.latActive) and not bool(self._lat_handoff.yielded), lane_change=bool(alc_active))
    cal_ok = (not self.sm.valid['extrinsicsCalibration'] or
              self.sm['extrinsicsCalibration'].calStatus == log.ExtrinsicsCalibration.Status.calibrated)
    model_or_plan_curvature = self.lane_trim.apply(  # NAP lane-center trim (steady offset only)
      model_or_plan_curvature, model_v2, float(CS.vEgo), bool(CC.latActive) and not bool(self._lat_handoff.yielded),
      bool(alc_active) or self._cone_zone or abs(self.cone_avoid.dk) > 1e-6 or bool(self.rb_assist.active) or
      bool(self.rb_template.active) or bool(self.sm.valid['lateralManeuverPlan']) or bool(CS.steeringPressed) or
      bool(CS.leftBlinker) or bool(CS.rightBlinker), bool(self.sm.updated['modelV2']),
      calibrated=cal_ok)
    # Sharp-turn delay comes after the trim so the delayed turn-in is the
    # curvature actually commanded, including any standing center correction.
    model_or_plan_curvature = self.sharp_turn.apply(  # NAP sharp-turn off-tracking (<25 mph, |k|>0.005 only)
      model_or_plan_curvature, float(CS.vEgo), bool(CC.latActive) and not bool(self._lat_handoff.yielded),
      bool(alc_active) or self._cone_zone or abs(self.cone_avoid.dk) > 1e-6 or bool(self.rb_assist.active) or
      bool(self.rb_template.active) or bool(self.sm.valid['lateralManeuverPlan']) or bool(CS.steeringPressed))
    # Low visibility eases the lateral target toward the wheel. Longitudinal
    # accel above is unchanged, and latActive / enabled are unchanged.
    # Not inside a cone corridor (Oct 14 seg 25: the alert was on while the cones closed in).
    low_vis_auth = 1.0 if self._cone_zone else float(self._low_vis.authority)
    model_or_plan_curvature = fade_curvature(
      model_or_plan_curvature, self.curvature, low_vis_auth)
    new_desired_curvature = handoff_new_desired_curvature(
      yielded=bool(self._lat_handoff.yielded),
      lat_active=bool(CC.latActive),
      model_curvature=model_or_plan_curvature,
      measured_curvature=self.curvature,
    )
    if pin_desired_curvature_to_measured(
        self._lat_handoff.yielded, bool(CC.latActive)):
      self.desired_curvature = self.curvature
      curvature_limited = False
    else:
      self.desired_curvature, curvature_limited = clip_curvature(
        CS.vEgo, self.desired_curvature, new_desired_curvature, lp.roll,
        self.rb_template.max_lat_accel_no_roll(MAX_LATERAL_ACCEL_NO_ROLL))  # NAP roundabout cap (stock unless active)
    lat_delay = self.sm["lateralDelay"].lateralDelay + LAT_SMOOTH_SECONDS

    actuators.curvature = self.desired_curvature
    steer, steeringAngleDeg, lac_log = self.LaC.update(CC.latActive, CS, self.VM, lp,
                                                       self.steer_limited_by_safety, self.desired_curvature,
                                                       curvature_limited, lat_delay)
    # Blend only while lat is actually requesting and authority < 1.
    # While yielded, latActive is false — do not follow-measured-angle.
    # Do not write blended values back into desired_curvature.
    if CC.latActive and self._lat_handoff.authority < 1.0:
      steer, steeringAngleDeg, blended_curvature = apply_lat_authority(
        self._lat_handoff.authority, steer, steeringAngleDeg, CS.steeringAngleDeg,
        self.desired_curvature, self.curvature)
      actuators.torque = float(steer)
      actuators.steeringAngleDeg = float(steeringAngleDeg)
      actuators.curvature = float(blended_curvature)
    else:
      actuators.torque = float(steer)
      if self.CP.steerControlType == car.CarParams.SteerControlType.curvature:
        actuators.curvature = float(steeringAngleDeg)  # LatControlCurvature returns curvature here
      else:
        actuators.steeringAngleDeg = float(steeringAngleDeg)
    if low_vis_auth < 1.0:
      actuators.torque = float(actuators.torque) * low_vis_auth
    # EV steer blend (Blend mode): torque blend + mirrored return on the angle
    # command, upstream of the carcontroller's apply_steer_angle_limits_vm.
    if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
      actuators.steeringAngleDeg = self.steer_blend.apply(
        actuators.steeringAngleDeg, CS, engaged=bool(CC.enabled), lat_active=bool(CC.latActive),
        lat_authority=float(self._lat_handoff.authority),
        lat_handoff_paused=bool(self._lat_handoff.ui_paused),
        rest_bias=float(self.lat_handoff.rest_bias), angle_control=True,
        blinker=bool(self.blinker_lat_hold.turn_active), vm=self.VM)
    # Latch what this cycle will tell panda (0x561) for the next hands edge.
    self._cmd_angle_prev = float(actuators.steeringAngleDeg)
    self._under_prev = abs(float(actuators.curvature) - float(self.curvature)) > UNDERTRACK_CURVATURE
    _md = self.sm['liveMapDataNAP'] if self.sm.alive.get('liveMapDataNAP', False) else None
    _hint = live_map_roundabout_hint(_md)
    self._rb_yield_prev = bool(
      _hint is not None and roundabout_yield_context(
        _hint.on_roundabout, _hint.approaching, _hint.distance_m))
    # Ensure no NaNs/Infs
    for p in ACTUATOR_FIELDS:
      attr = getattr(actuators, p)
      if not isinstance(attr, Number):
        continue

      if not math.isfinite(attr):
        cloudlog.error(f"actuators.{p} not finite {actuators.to_dict()}")
        setattr(actuators, p, 0.0)

    return CC, lac_log

  def publish(self, CC, lac_log):
    CS = self.sm['carState']

    # Orientation and angle rates can be useful for carcontroller
    # Only calibrated (car) frame is relevant for the carcontroller
    CC.currentCurvature = self.curvature
    CC.ringCapNAP = bool(CC.latActive and self.rb_template.cap_active)  # NAP roundabout cap (opendbc + panda gate)
    if self.calibrated_pose is not None:
      ori = self.calibrated_pose.orientation.xyz.tolist()
      if self._is_preap and len(ori) >= 2 and self._guarded_pitch is not None:
        ori[1] = self._guarded_pitch
      CC.orientationNED = ori
      CC.angularVelocity = self.calibrated_pose.angular_velocity.xyz.tolist()

    CC.cruiseControl.override = CC.enabled and not CC.longActive and self.CP.openpilotLongitudinalControl
    # Soft-lat emergency hard-brake: request the normal cancel path (stock
    # CC spoof / session teardown). Distinct from silent long pause.
    emergency_cancel = bool(
      self.lat_handoff.enabled and self._lat_handoff.emergency_cancel)
    CC.cruiseControl.cancel = CS.cruiseState.enabled and (
      not CC.enabled or not self.CP.pcmCruise or emergency_cancel)
    CC.cruiseControl.resume = CC.enabled and CS.cruiseState.standstill and not self.sm['longitudinalPlan'].shouldStop

    hudControl = CC.hudControl
    hudControl.setSpeed = float(CS.vCruiseCluster * CV.KPH_TO_MS)
    hudControl.speedVisible = CC.enabled
    hudControl.lanesVisible = CC.enabled
    hudControl.leadVisible = self.sm['longitudinalPlan'].hasLead
    hudControl.leadDistanceBars = self.sm['selfdriveState'].personality.raw + 1
    hudControl.visualAlert = self.sm['selfdriveState'].alertHudVisual

    hudControl.rightLaneVisible = True
    hudControl.leftLaneVisible = True
    if self.sm.valid['driverAssistance']:
      hudControl.leftLaneDepart = self.sm['driverAssistance'].leftLaneDeparture
      hudControl.rightLaneDepart = self.sm['driverAssistance'].rightLaneDeparture

    if self.sm['selfdriveState'].active:
      CO = self.sm['carOutput']
      if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
        self.steer_limited_by_safety = abs(CC.actuators.steeringAngleDeg - CO.actuatorsOutput.steeringAngleDeg) > \
                                              STEER_ANGLE_SATURATION_THRESHOLD
      else:
        self.steer_limited_by_safety = abs(CC.actuators.torque - CO.actuatorsOutput.torque) > 1e-2

    # TODO: both controlsState and carControl valids should be set by
    #       sm.all_checks(), but this creates a circular dependency

    # controlsState
    dat = messaging.new_message('controlsState')
    dat.valid = CS.canValid
    cs = dat.controlsState

    cs.curvature = self.curvature
    cs.longitudinalPlanMonoTime = self.sm.logMonoTime['longitudinalPlan']
    cs.lateralPlanMonoTime = self.sm.logMonoTime['modelV2']
    cs.desiredCurvature = self.desired_curvature
    if self.lat_handoff.enabled:
      cs.latAuthority = float(self._lat_handoff.authority)
      cs.latHandoffPaused = bool(self._lat_handoff.ui_paused)
    cs.lowVisibility = bool(self._low_vis.alert)
    cs.coneLineHold = bool(self._cone_out.active)
    cs.coneLineOffset = float(self._cone_out.offset_m)
    cs.obstacleAvoidOffset = float(self._avoid_offset)
    ca = self.cone_avoid.out  # NAP cone_avoid
    cs.coneAvoidOffset, cs.coneAvoidApplied, cs.coneAvoidClear = float(ca.offset_m), float(ca.applied_m), float(ca.clear_m)
    cs.coneAvoidTakeOver, cs.coneAvoidLowConf, cs.coneAvoidMode = bool(ca.take_over and ca.mode == 2), bool(ca.low_conf), int(ca.mode)
    cs.coneLegacyWouldSteer = float(getattr(self, "_legacy_cone_shift_log", 0.0))
    cs.laneCenterTrimAlert = bool(self.lane_trim.alert)  # NAP lane-center trim
    self.rb_template.publish(cs)  # NAP roundabout template
    cs.longControlState = self.LoC.long_control_state
    cs.upAccelCmd = float(self.LoC.pid.p)
    cs.uiAccelCmd = float(self.LoC.pid.i)
    cs.ufAccelCmd = float(self.LoC.pid.f)
    cs.forceDecel = bool(self.sm['driverMonitoringState'].noResponseForceDecel or
                         (self.sm['selfdriveState'].state == State.softDisabling))

    # trigger the car's stock driver monitoring escalation
    CC.driverMonitoringEscalation = cs.forceDecel

    lat_tuning = self.CP.lateralTuning.which()
    if self.CP.steerControlType == car.CarParams.SteerControlType.angle:
      cs.lateralControlState.angleState = lac_log
    elif self.CP.steerControlType == car.CarParams.SteerControlType.curvature:
      cs.lateralControlState.curvatureState = lac_log
    elif lat_tuning == 'pid':
      cs.lateralControlState.pidState = lac_log
    elif lat_tuning == 'torque':
      cs.lateralControlState.torqueState = lac_log

    self.pm.send('controlsState', dat)

    # carControl
    cc_send = messaging.new_message('carControl')
    cc_send.valid = CS.canValid
    cc_send.carControl = CC
    self.pm.send('carControl', cc_send)

  def run(self):
    rk = Ratekeeper(100, print_delay_threshold=None)
    while True:
      self.update()
      CC, lac_log = self.state_control()
      self.publish(CC, lac_log)
      rk.monitor_time()


def main():
  config_realtime_process(4, Priority.CTRL_HIGH)
  controls = Controls()
  controls.run()


if __name__ == "__main__":
  main()
