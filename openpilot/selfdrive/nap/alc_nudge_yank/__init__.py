"""NAP ALC nudge vs. yank line (steering only, removable).

Problem (Dec 5 2026, 1:10:28 PM CT, route 0000004c, ev-alpha 0e96cbe5f): at ~68 mph Justin tipped the stalk
left and pushed the wheel left to confirm the lane change. Torque went +0.33 -> +1.68 -> +2.24 Nm (10 Hz
qlog) and held >= 2.2 Nm for 0.10 s, which is the "fast torque rise" emergency-yank line in
lane_change_nudge.EmergencyYankTracker. That cancelled steering AND speed (steerDisengage, USER_DISABLE).
The same push at 43 mph three minutes earlier peaked at +1.36 Nm and stayed engaged.

Fix: while a lane change is tipped/active, a fast rise in the SAME direction as the lane change is a
confirm, not a yank, as long as |torque| <= SAME_DIR_YANK_NM. Everything else is untouched:
  * opposite-direction fast rise, opposite over-torque, opposite hands-on level 3: still cancel
  * same-direction fast rise above SAME_DIR_YANK_NM: still cancels
  * no lane change (alc_direction 0): unchanged
  * same-direction over-torque held 0.30 s is still a driver takeover (yield, no cancel), unchanged

SAME_DIR_YANK_NM = 3.3 Nm. Why 3.3: lane_change_nudge's own logs put hard confirms at peaks of 2.3-3.3 Nm,
so the line sits at the top of the logged confirm range. The repo's reference hard yank (0 -> 3.5 Nm in
50 ms, test_hard_same_direction_yank_releases_promptly) is above it and still cancels. A same-direction
pull between 3.3 and 3.5 is not separable from a firm confirm in the data we have; if it is a real
takeover it is yielded (not cancelled) by the 0.30 s takeover rule.

lane_change_nudge.is_emergency_yank makes one call to `same_direction_nudge_is_confirm`. That function is
shared by car_events (card), controlsd, DesireHelper and the Pre-AP card hook, so they all agree.
"""
from __future__ import annotations

from opendbc.car.tesla.values import STEER_THRESHOLD

# Same-direction torque at or below this, during a tipped lane change, is a confirm even on a fast rise.
SAME_DIR_YANK_NM = 3.3 * float(STEER_THRESHOLD)


def same_direction_nudge_is_confirm(*, torque_nm: float, same_direction: bool, alc_direction: int) -> bool:
  """True when a fast torque rise must NOT count as an emergency yank.

  alc_direction is 1 (left) / 2 (right) only while a lane change is tipped, armed or in progress, else 0.
  same_direction is torque_is_same_direction(torque_nm, alc_direction).
  """
  if int(alc_direction or 0) not in (1, 2) or not same_direction:
    return False
  return abs(float(torque_nm)) <= SAME_DIR_YANK_NM
