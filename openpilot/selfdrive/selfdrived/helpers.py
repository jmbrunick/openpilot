from __future__ import annotations

import math
from enum import StrEnum, auto
from typing import TYPE_CHECKING

from openpilot.cereal import messaging
from opendbc.car.structs import car
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.locationd.helpers import Pose
from opendbc.car import ACCELERATION_DUE_TO_GRAVITY
from opendbc.car.lateral import ISO_LATERAL_ACCEL
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.selfdrive.selfdrived.lane_change_alerts import install_lane_change_alerts
from openpilot.selfdrive.nap.lc_early_reversal.alert import install_early_reversal_alert

if TYPE_CHECKING:
  from opendbc.car.structs import car
  from openpilot.cereal import messaging
  from openpilot.selfdrive.locationd.helpers import Pose

MIN_EXCESSIVE_ACTUATION_COUNT = int(0.25 / DT_CTRL)
MIN_ENGAGE_BUFFER = int(1 / DT_CTRL)

PREAP_FINGERPRINT = "TESLA_MODEL_S_PREAP"

# selfdrived imports this module: swap in the armed lane change prompts that
# can say "Lane lines unclear" (see lane_change_alerts).
install_lane_change_alerts()
install_early_reversal_alert()  # NAP lc_early_reversal: "Lane change cancelled"

# Stock comma: 2× ISO 11270 (6.0 m/s², ~0.61 g) and 2× planner accel clip
# (4.0 / −7.0 m/s²). That is meant to catch a true emergency actuation, but
# on Pre-AP Model S it false-trips a faster-but-legal ramp or firm decel
# ("excessive" / emergency-maneuver knockoff).
EXCESSIVE_LAT_ACCEL = ISO_LATERAL_ACCEL * 2.0          # 6.0 m/s²
EXCESSIVE_LONG_ACCEL_POS = ACCEL_MAX * 2.0             # 4.0 m/s²
EXCESSIVE_LONG_ACCEL_NEG = ACCEL_MIN * 2.0             # -7.0 m/s²

# Pre-AP / NAP: raise a fair amount (3×) so ~0.5–0.75 g corners stay in.
# 9.0 m/s² (~0.92 g) / 6.0 / −10.5 still trip a real emergency swerve or
# panic stop. Do not disable this path; locationd / camera soft-disables
# are unchanged.
PREAP_EXCESSIVE_LAT_ACCEL = ISO_LATERAL_ACCEL * 3.0    # 9.0 m/s²
PREAP_EXCESSIVE_LONG_ACCEL_POS = ACCEL_MAX * 3.0       # 6.0 m/s²
PREAP_EXCESSIVE_LONG_ACCEL_NEG = ACCEL_MIN * 3.0       # -10.5 m/s²


def excessive_actuation_limits(fingerprint: str = "") -> tuple[float, float, float]:
  """Return (lat, long_pos, long_neg) thresholds for this car."""
  if fingerprint == PREAP_FINGERPRINT:
    return (PREAP_EXCESSIVE_LAT_ACCEL,
            PREAP_EXCESSIVE_LONG_ACCEL_POS,
            PREAP_EXCESSIVE_LONG_ACCEL_NEG)
  return (EXCESSIVE_LAT_ACCEL, EXCESSIVE_LONG_ACCEL_POS, EXCESSIVE_LONG_ACCEL_NEG)


class ExcessiveActuationType(StrEnum):
  LONGITUDINAL = auto()
  LATERAL = auto()


class ExcessiveActuationCheck:
  def __init__(self, fingerprint: str = ""):
    self._excessive_counter = 0
    self._long_engaged_counter = 0
    self._lat_engaged_counter = 0
    # NAP: Pre-AP gets the raised (3x) limits; every other car keeps comma's 2x.
    self._lat_limit, self._long_pos, self._long_neg = excessive_actuation_limits(fingerprint)

  def update(self, sm: messaging.SubMaster, CS: car.CarState, calibrated_pose: Pose) -> ExcessiveActuationType | None:
    # CS.aEgo can be noisy to bumps in the road, transitioning from standstill, losing traction, etc.
    # longitudinal
    accel_calibrated = calibrated_pose.acceleration.x
    self._long_engaged_counter = self._long_engaged_counter + 1 if sm['carControl'].longActive else 0
    excessive_long_actuation = self._long_engaged_counter > MIN_ENGAGE_BUFFER and (accel_calibrated > self._long_pos or accel_calibrated < self._long_neg)

    # lateral
    yaw_rate = calibrated_pose.angular_velocity.yaw
    roll = sm['vehicleParameters'].roll
    roll_compensated_lateral_accel = (CS.vEgo * yaw_rate) - (math.sin(roll) * ACCELERATION_DUE_TO_GRAVITY)

    # A loose mount can give a false yaw rate, so the steering angle must agree. Both need a valid paramsd roll and angle offset
    steering_lateral_accel = (CS.vEgo ** 2 * sm['controlsState'].curvature) - (math.sin(roll) * ACCELERATION_DUE_TO_GRAVITY)
    steering_agrees = roll_compensated_lateral_accel * steering_lateral_accel > 0 and abs(steering_lateral_accel) > ISO_LATERAL_ACCEL

    # Prevent false positives after overriding
    excessive_lat_actuation = False
    self._lat_engaged_counter = self._lat_engaged_counter + 1 if sm['carControl'].latActive and not CS.steeringPressed and sm['vehicleParameters'].valid else 0
    if self._lat_engaged_counter > MIN_ENGAGE_BUFFER:
      if abs(roll_compensated_lateral_accel) > self._lat_limit and steering_agrees:
        excessive_lat_actuation = True

    # deviceMotion acceleration can be noisy due to bad mounting or aliased deviceMotion measurements
    device_motion_valid = abs(CS.aEgo - accel_calibrated) < 2
    self._excessive_counter = self._excessive_counter + 1 if device_motion_valid and (excessive_long_actuation or excessive_lat_actuation) else 0

    excessive_type = None
    if self._excessive_counter > MIN_EXCESSIVE_ACTUATION_COUNT:
      if excessive_long_actuation:
        excessive_type = ExcessiveActuationType.LONGITUDINAL
      else:
        excessive_type = ExcessiveActuationType.LATERAL

    return excessive_type


def _gear_is_drive(gear) -> bool:
  name = getattr(gear, "name", gear)
  return name == "drive" or gear == "drive"


def preap_not_in_drive_clears_mismatch(*, fingerprint: str, gear) -> bool:
  """True while Pre-AP gear is not Drive.

  Hold the 3X/OP controls-mismatch counters at 0 for the whole R/P
  (gear-out) period so the latch is already gone before Drive return.
  Same cleanup spirit as stalk cancel. Do not clear on Drive entry:
  in-Drive engagement uses the normal live panda/selfdrived checks.
  """
  if fingerprint != PREAP_FINGERPRINT:
    return False
  return not _gear_is_drive(gear)
