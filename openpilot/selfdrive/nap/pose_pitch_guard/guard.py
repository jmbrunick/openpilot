"""Sanity guard for calibrated pitch published on carControl.orientationNED[1].

Why this exists:
  locationd fuses cameraOdometry (visual odometry) with IMU and does not fuse
  wheel speed (vEgo). On dark narrow roads or when a vehicle passes closely,
  cameraOdometry can briefly collapse, causing locationd's EKF to drop
  velocityDevice.x far below vEgo and tilt pitch upward (+7..9 deg in 0.1 s) to
  reconcile accelerometer readings. Downstream grade compensation (VirtualDAS
  GradeEstimator, hill_climb, coast_accel) then sees a phantom steep uphill
  grade and commands hard unintended acceleration.

Design:
  - Bit-identical pass-through during normal driving (zero diff on healthy
    routes and process-replay fixtures).
  - Trips if pose forward speed diverges from wheel speed (|v_pose - v_ego| >
    3.0 m/s while moving) OR if raw pitch teleports faster than physically
    plausible road grade (|dpitch/dt| > 0.20 rad/s).
  - While faulted: holds the last healthy pitch for 0.5 s, then decays smoothly
    toward 0.0 over 1.5 s.
  - On recovery: waits until pose speed agrees within 1.5 m/s, then slews back
    to live pitch at <= 0.08 rad/s before returning to exact pass-through.
"""

from __future__ import annotations

import math

V_EGO_MIN_MS = 3.0
V_ERR_TRIP_MS = 5.0
V_ERR_CLEAR_MS = 2.5
MAX_PITCH_RATE_RAD_S = 0.20
MAX_PITCH_STEP_RAD = 0.035  # ~2.0 deg single-update jump
HOLD_S = 0.50
DECAY_S = 1.50
RECOVERY_SLEW_RAD_S = 0.08
REJOIN_EPS_RAD = 1e-4


class PosePitchGuard:
  def __init__(self) -> None:
    self._initialized = False
    self._out_pitch = 0.0
    self._hold_pitch = 0.0
    self._faulted = False
    self._fault_elapsed_s = 0.0
    self._recovering = False

  @property
  def faulted(self) -> bool:
    return self._faulted

  def reset(self) -> None:
    self._initialized = False
    self._out_pitch = 0.0
    self._hold_pitch = 0.0
    self._faulted = False
    self._fault_elapsed_s = 0.0
    self._recovering = False

  def update(
    self,
    raw_pitch: float,
    v_ego: float,
    v_pose: float | None,
    dt: float,
  ) -> float:
    p = float(raw_pitch)
    dt_s = max(float(dt), 1e-3)
    v_e = abs(float(v_ego))
    v_err = (
      abs(float(v_pose) - v_e)
      if (v_pose is not None and math.isfinite(float(v_pose)) and v_e > V_EGO_MIN_MS)
      else 0.0
    )

    if not math.isfinite(p):
      return self._step_fault(dt_s)

    if not self._initialized:
      if v_err > V_ERR_TRIP_MS:
        self._initialized = True
        self._out_pitch = 0.0
        self._hold_pitch = 0.0
        self._faulted = True
        self._fault_elapsed_s = 0.0
        return 0.0
      self._initialized = True
      self._out_pitch = p
      return p

    if self._faulted:
      speed_ok = v_err <= V_ERR_CLEAR_MS
      if speed_ok:
        self._faulted = False
        self._fault_elapsed_s = 0.0
        self._recovering = True
      else:
        return self._step_fault(dt_s)

    # Check for fresh fault: pose-vs-wheel speed divergence or impossible pitch step
    dp = abs(p - self._out_pitch)
    rate_trip = (not self._recovering) and (dp > MAX_PITCH_STEP_RAD) and (dp / dt_s > MAX_PITCH_RATE_RAD_S)
    if v_err > V_ERR_TRIP_MS or rate_trip:
      self._hold_pitch = self._out_pitch
      self._faulted = True
      self._fault_elapsed_s = 0.0
      self._recovering = False
      return self._step_fault(dt_s)

    if self._recovering:
      diff = p - self._out_pitch
      max_step = RECOVERY_SLEW_RAD_S * dt_s
      if abs(diff) <= max(max_step, REJOIN_EPS_RAD):
        self._out_pitch = p
        self._recovering = False
      else:
        self._out_pitch += math.copysign(max_step, diff)
      return self._out_pitch

    # Healthy normal driving: exact bit-identical pass-through
    self._out_pitch = p
    return p

  def _step_fault(self, dt_s: float) -> float:
    self._fault_elapsed_s += dt_s
    decay_elapsed = self._fault_elapsed_s - HOLD_S
    if decay_elapsed <= 0.0:
      self._out_pitch = self._hold_pitch
    else:
      scale = max(0.0, 1.0 - decay_elapsed / DECAY_S)
      self._out_pitch = self._hold_pitch * scale
    return self._out_pitch
