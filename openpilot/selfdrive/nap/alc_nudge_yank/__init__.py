"""NAP ALC nudge vs. yank lines (steering only, removable).

Problem (Dec 5 2026, 1:10:28 PM CT, route 0000004c, ev-alpha 0e96cbe5f): at ~68 mph Justin tipped the stalk
left and pushed the wheel left to confirm the lane change. Torque went +0.33 -> +1.68 -> +2.24 Nm (10 Hz
qlog) and held >= 2.2 Nm for 0.10 s, which is the "fast torque rise" emergency-yank line in
lane_change_nudge.EmergencyYankTracker. That cancelled steering AND speed (steerDisengage, USER_DISABLE).
The same push at 43 mph three minutes earlier peaked at +1.36 Nm and stayed engaged.

Fix, only while a lane change is tipped/active (alc_direction 1/2):

  * SAME direction as the turn signal / lane change: a fast rise is a confirm, not a yank, as long as
    |torque| <= SAME_DIR_YANK_NM (4.0 Nm). Above that, it still cancels. The 2.5 Nm / 0.30 s
    same-direction takeover (yield, no cancel) is unchanged.
  * OPPOSITE direction: a fast rise to OPP_DIR_YANK_NM (1.5 Nm), held 0.10 s, cancels immediately.
    Small wheel bounce stays under this line and does not cancel.

Outside a lane change (alc_direction 0) the original 2.2 Nm fast-rise / 2.5 Nm over-torque lines apply
unchanged.

SAME_DIR_YANK_NM = 4.0 Nm. Justin asked for 4 Nm in the turn-signal direction. It is above the repo's
logged hard-confirm peaks (2.3-3.3 Nm) and the 1:10:28 sample (+2.24 Nm). The old 0 -> 3.5 Nm in 50 ms
reference yank now sits under this line, so same-direction cancel tests use a spike above 4.0 Nm.

OPP_DIR_YANK_NM = 1.5 Nm. Why 1.5: route 0000004b segs 12-15 and 0000004c segs 6-9 qlogs (10 Hz) have
hands-off |torque| p99.9 = 0.61 Nm (max isolated unpressed bump 0.62 Nm); opposite-to-blinker torque
during those changes never exceeded 0.12 Nm. lane_change_nudge documents hands-off lane-keep p99.9
~0.5 Nm, single-sample bumps up to 1.0 Nm, and washboard +/-0.8 Nm. 1.5 Nm sits above that bounce
band and at the bottom of a deliberate opposite yank (about 1.5-2 Nm, held briefly). The 0.10 s
sustain is the same as the existing emergency line, so a 100 ms 1.0 Nm bump does not cancel and a
1.5+ Nm yank held 0.10 s does, with no fight.

lane_change_nudge.is_emergency_yank calls same_direction_nudge_is_confirm and opposite_direction_is_yank.
EmergencyYankTracker also tracks the 1.5 Nm opposite rise (fast_rise_opp). Those are shared by
car_events, controlsd, DesireHelper and the Pre-AP card hook, so they all agree.
"""
from __future__ import annotations

from opendbc.car.tesla.values import STEER_THRESHOLD

# Same-direction torque at or below this, during a tipped lane change, is a confirm even on a fast rise.
SAME_DIR_YANK_NM = 4.0 * float(STEER_THRESHOLD)

# Opposite-direction fast rise to this, held 0.10 s, during a tipped lane change is an emergency yank.
OPP_DIR_YANK_NM = 1.5 * float(STEER_THRESHOLD)


def same_direction_nudge_is_confirm(*, torque_nm: float, same_direction: bool, alc_direction: int) -> bool:
  """True when a fast torque rise must NOT count as an emergency yank.

  alc_direction is 1 (left) / 2 (right) only while a lane change is tipped, armed or in progress, else 0.
  same_direction is torque_is_same_direction(torque_nm, alc_direction).
  """
  if int(alc_direction or 0) not in (1, 2) or not same_direction:
    return False
  return abs(float(torque_nm)) <= SAME_DIR_YANK_NM


def opposite_direction_is_yank(*, same_direction: bool, alc_direction: int, opp_fast_rise: bool) -> bool:
  """True when an opposite-direction fast rise to OPP_DIR_YANK_NM should cancel.

  Only during a tipped/active lane change. Outside a lane change the original 2.2 Nm line applies.
  """
  if int(alc_direction or 0) not in (1, 2) or same_direction:
    return False
  return bool(opp_fast_rise)
