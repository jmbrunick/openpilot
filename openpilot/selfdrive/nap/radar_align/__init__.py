"""Online radar-to-camera auto-alignment (NAP module).

Learns the radar's horizontal yaw angle and constant lateral offset relative
to camera-confirmed leads on straight roads, persists the estimate in Params
so it applies from startup, corrects radar yRel before fusion / early lead /
obstacle avoidance, and raises a once-per-drive informational alert when
physical radar adjustment is needed.

Param EVRadarAutoAlign (BOOL, default On). Off = no correction, no learning, no alert.
"""

from openpilot.selfdrive.nap.radar_align.align import (
  ALERT_COMBINED_60M,
  ALERT_LAT_M,
  ALERT_YAW_DEG,
  MAX_LAT_M,
  MAX_YAW_DEG,
  MIN_RANGE_SPREAD_M,
  MIN_SAMPLES,
  PARAM_ENABLED,
  PARAM_STATE,
  RadarAutoAlign,
  fit_huber_line,
)

__all__ = [
  "ALERT_COMBINED_60M",
  "ALERT_LAT_M",
  "ALERT_YAW_DEG",
  "MAX_LAT_M",
  "MAX_YAW_DEG",
  "MIN_RANGE_SPREAD_M",
  "MIN_SAMPLES",
  "PARAM_ENABLED",
  "PARAM_STATE",
  "RadarAutoAlign",
  "fit_huber_line",
]
