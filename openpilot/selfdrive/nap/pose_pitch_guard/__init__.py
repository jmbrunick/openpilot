"""Guard calibrated car pitch against locationd visual-odometry/EKF glitches."""

from openpilot.selfdrive.nap.pose_pitch_guard.guard import PosePitchGuard

__all__ = ["PosePitchGuard"]
