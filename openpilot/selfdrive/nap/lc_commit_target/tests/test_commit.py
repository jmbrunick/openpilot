"""NAP lc_commit_target: a committed lane change keeps going through a lane-line fade.

Replay: Dec 5 2026 6:30:40 PM CT, route 0000004e--3214166842 segs 99-100 (qlog), ev-alpha 02661ac0e.
Logged: left change started 6:30:40.5, lane lines faded while straddling the dashed line, the 1.0 s
low-confidence cancel fired (laneChangeState off by 6:30:43.9), the model steered back toward the
old lane and Justin pushed it over (latActive stayed on until his push yielded it at 6:30:45.3).

The qlog has drivingModelData at 2 Hz and carState at 10 Hz, so the replay holds each sample until
the next one (no invented in-between values). The turn-signal stalk is not in the qlog; a 0.25 s
LEFT tip is synthesized at the logged lamp-on time (6:30:39.7). Everything after the logged cancel
is what the car actually did (driver push), not what the fix would have done.
"""
import json
import os

import pytest

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.blinker_lateral_pause import (
  POST_ALC_LAMP_GRACE_S,
  BlinkerLateralHold,
  lat_active_with_blinker_pause,
)
from openpilot.selfdrive.controls.lib.desire_helper import (
  DT_MDL,
  OPPOSITE_PULL_SUSTAIN_S,
  DesireHelper,
  LaneChangeState,
)
from openpilot.selfdrive.controls.lib.lane_change_nudge import EMERGENCY_SUSTAIN_S
from openpilot.selfdrive.controls.lib.lane_change_target import LOW_CONFIDENCE_CANCEL_S
from openpilot.selfdrive.controls.lib.tests.test_lane_change_target import (
  FIRM_NUDGE_NM,
  _CS,
  _Model,
  _drive_to,
  _start,
  _step,
)
from openpilot.selfdrive.nap.alc_nudge_yank import OPP_DIR_YANK_NM, SAME_DIR_YANK_NM
from openpilot.selfdrive.nap.lc_commit_target.commit import (
  COMMIT_ACTIVE_S,
  DEAD_RECKON_MAX_S,
  PARAM_ENABLED,
  EnabledParam,
)

DATA = os.path.join(os.path.dirname(__file__), "data", "lc_20261205_183040.json")
LOGGED_OFF_AFTER_S = 4.439   # last logged laneChangeStarting sample (6:30:43.44)
LOGGED_OFF_BY_S = 4.938      # first logged off sample (6:30:43.94)


def _dh(enabled=True):
  dh = DesireHelper()
  dh._commit_param.get = lambda now=None: enabled
  return dh


# ---------------------------------------------------------------- replay

class _RCS:
  pass


class _L:
  def __init__(self, y):
    self.y = [y]


class _M:
  def __init__(self, ly, ry, lp, rp):
    self.laneLines = [_L(-5.9), _L(ly), _L(ry), _L(5.9)]
    self.laneLineProbs = [0.0, lp, rp, 0.0]


def _last(rows, t):
  r = rows[0]
  for x in rows:
    if x[0] <= t + 1e-6:
      r = x
    else:
      break
  return r


def _replay(enabled, until=13.0, no_soft=False, tail_centered_s=0.0):
  with open(DATA) as f:
    d = json.load(f)
  dh = _dh(enabled)
  rows = []
  t = 0.0
  while t < until + tail_centered_s:
    c = _last(d["carState"], t)
    m = _last(d["drivingModelData"], t)
    k = _last(d["carControl"], t)
    cs = _RCS()
    cs.vEgo, cs.steeringAngleDeg, cs.steeringTorque, cs.napRestTorqueNm = c[1], c[2], c[3], c[4]
    cs.steeringPressed, cs.leftBlinker, cs.rightBlinker = bool(c[5]), bool(c[6]), bool(c[7])
    cs.brakePressed = bool(c[8])
    cs.leftBlindspot = cs.rightBlindspot = False
    cs.handsOnLevel = 2 if c[5] else 0
    cs.turnSignalStalkState = 1 if 0.70 <= t < 0.95 else 0
    ly, ry, lp, rp = m[1], m[2], m[3], m[4]
    lat = bool(k[1])
    if t >= until:
      # Synthetic tail: centered in the new lane, hands off (lines confident).
      ly, ry, lp, rp = -1.8, 1.8, 0.95, 0.95
      cs.steeringPressed, cs.steeringTorque, cs.napRestTorqueNm, cs.handsOnLevel = False, 0.0, 0.0, 0
      lat = True
    if no_soft:
      lp = lp if lp >= 0.4 else 0.0
      rp = rp if rp >= 0.4 else 0.0
    dh.update(cs, lat, 0.0, model=_M(ly, ry, lp, rp), engaged=bool(k[2]))
    tg = dh.target
    rows.append((round(t, 2), dh.lane_change_state, None if tg is None else tg.line_y,
                 None if tg is None else tg.commit.mode, dh.desire))
    t += DT_MDL
  return dh, rows


def _first(rows, state):
  return next((r[0] for r in rows if r[1] == state), None)


def test_replay_183040_commit_off_cancels_like_the_log():
  """Replay fidelity: with the module Off the 1.0 s fade cancel fires where the car's did."""
  dh, rows = _replay(enabled=False)
  t_off = next(r[0] for r in rows if r[0] > 1.5 and r[1] == LaneChangeState.off)
  assert LOGGED_OFF_AFTER_S - 0.5 <= t_off <= LOGGED_OFF_BY_S + 0.1, t_off
  assert dh.end_reason == "low_conf_precommit"


@pytest.mark.parametrize("no_soft", [False, True])
def test_replay_183040_commit_on_keeps_going_into_the_left_lane(no_soft):
  _, rows = _replay(enabled=True, no_soft=no_soft)
  started = _first(rows, LaneChangeState.laneChangeStarting)
  assert started is not None and 1.4 <= started <= 1.8   # logged 6:30:40.5
  after = [r for r in rows if r[0] >= started]
  # Never cancelled through the fade (logged cancel was at ~4.4-4.9 s).
  assert all(r[1] != LaneChangeState.off for r in after), next(r for r in after if r[1] == LaneChangeState.off)
  # Desire stays laneChangeLeft except while lat is down (driver yield 6.3-8.6 s) or a 1-frame re-pulse.
  fade = [r for r in after if 3.5 <= r[0] <= 5.9]
  assert sum(r[4] == log.Desire.laneChangeLeft for r in fade) >= len(fade) - 1
  # When the lines come back (6:30:44.94, left line -0.549 at prob 0.89) the target is the same line.
  back = next(r for r in rows if abs(r[0] - 6.0) < 1e-6)
  assert abs(back[2] - (-0.549)) < 0.05 and back[3] == "seen"
  # Crossed into the target lane: laneChangeFinishing (logged crossing ~6:30:47.1).
  fin = _first(rows, LaneChangeState.laneChangeFinishing)
  assert fin is not None and 7.5 <= fin <= 8.6, fin
  # After the crossing the tracked line is the new lane's right line (+0.08 m at 8.45 s).
  r845 = next(r for r in rows if abs(r[0] - 8.5) < 1e-6)
  assert abs(r845[2] - 0.08) < 0.1


def test_replay_183040_commit_on_finishes_when_centered():
  """Recorded car settles 0.33 m off center (the left-lane hug), outside the 0.30 m finish
  tolerance; a short centered tail completes it normally."""
  dh, rows = _replay(enabled=True, until=10.0, tail_centered_s=1.5)
  assert rows[-1][1] == LaneChangeState.off
  assert dh.end_reason == "reached"
  assert dh.lc_debug["committed"] and dh.lc_debug["dr_total_s"] > 1.0 and dh.lc_debug["reacquired"] >= 1


# ---------------------------------------------------------------- synthetic

def _fade_drive(dh, y0, y1, speed=0.8, prob=0.0):
  """Car keeps moving left at ``speed`` m/s while all lane lines are unseen."""
  y = y0
  step = speed * DT_MDL * (1 if y1 >= y0 else -1)
  while (y1 - y) * step > 0 and dh.lane_change_state != LaneChangeState.off:
    y += step
    _step(dh, y, prob=prob)
  return y


def test_committed_full_fade_finishes_into_target_lane():
  dh = _dh()
  _start(dh)
  y, _ = _drive_to(dh, 0.0, -0.6, speed=0.8)
  assert dh.target.committed
  # Lines completely gone (prob 0) for 3 s while the car keeps going over.
  y = _fade_drive(dh, y, -3.0, speed=0.8)
  assert dh.lane_change_state in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing)
  assert dh.target.crossed            # dead-reckoned estimate says it is across
  y, _ = _drive_to(dh, y, -3.7, speed=0.8)
  for _ in range(30):
    if dh.lane_change_state == LaneChangeState.off:
      break
    _step(dh, y)
  assert dh.lane_change_state == LaneChangeState.off
  assert dh.end_reason == "reached"


def test_committed_fade_past_bound_and_across_finishes():
  dh = _dh()
  _start(dh)
  y, _ = _drive_to(dh, 0.0, -2.6, speed=0.8)   # across the line, not centered yet
  for _ in range(int(round(DEAD_RECKON_MAX_S / DT_MDL)) + 2):
    _step(dh, y, prob=0.0)
  assert dh.lane_change_state == LaneChangeState.off
  assert dh.end_reason in ("reached", "dr_expired_crossed")


def test_committed_fade_past_bound_not_across_aborts_without_cancel_tip():
  dh = _dh()
  _start(dh)
  y, _ = _drive_to(dh, 0.0, -0.5, speed=0.8)
  assert dh.target.committed
  # Car stops moving (e.g. model held it) and lines stay gone past the bound.
  dh.target.commit.line_rate = 0.0
  n = int(round(DEAD_RECKON_MAX_S / DT_MDL))
  for _ in range(n - 2):
    _step(dh, y, prob=0.0)
    assert dh.lane_change_state != LaneChangeState.off
  for _ in range(6):
    _step(dh, y, prob=0.0)
  assert dh.lane_change_state == LaneChangeState.off
  assert dh.end_reason == "dr_expired_abort"
  assert dh.desire == log.Desire.none


def test_uncommitted_fade_still_cancels():
  """Lock, but lateral never active (suspended) so not committed: the 1.0 s fade cancel stays."""
  dh = _dh()
  _start(dh)
  for _ in range(int(round(LOW_CONFIDENCE_CANCEL_S / DT_MDL)) + 2):
    _step(dh, 0.0, lat=False, prob=0.0)
  assert COMMIT_ACTIVE_S > 0.0
  assert dh.lane_change_state == LaneChangeState.off
  assert dh.end_reason == "low_conf_precommit"


def _committed_in_fade(dh):
  _start(dh)
  y, _ = _drive_to(dh, 0.0, -0.9, speed=0.8)
  assert dh.target.committed
  for _ in range(10):
    _step(dh, y, prob=0.0)
  assert dh.target.commit.mode == "dead_reckon"
  return y


def test_driver_opposite_pull_still_cancels_during_fade():
  dh = _dh()
  y = _committed_in_fade(dh)
  pull = _CS(left=True, steering_pressed=True, steering_torque=-FIRM_NUDGE_NM, hands_on=1)
  for _ in range(int(round(OPPOSITE_PULL_SUSTAIN_S / DT_MDL))):
    dh.update(pull, True, 0.0, model=_Model(y, 0.0), engaged=True)
  assert dh.lane_change_state == LaneChangeState.off
  assert dh.end_reason in ("opposite_pull", "emergency_yank")


def test_driver_opposite_yank_still_cancels_during_fade():
  dh = _dh()
  y = _committed_in_fade(dh)
  yank = _CS(left=True, steering_pressed=True, steering_torque=-(OPP_DIR_YANK_NM + 0.5), hands_on=2)
  for _ in range(int(round(EMERGENCY_SUSTAIN_S / DT_MDL)) + 1):
    dh.update(yank, True, 0.0, model=_Model(y, 0.0), engaged=True)
  assert dh.lane_change_state == LaneChangeState.off


def test_driver_same_direction_hard_yank_still_cancels_during_fade():
  dh = _dh()
  y = _committed_in_fade(dh)
  yank = _CS(left=True, steering_pressed=True, steering_torque=SAME_DIR_YANK_NM + 0.25, hands_on=3)
  for _ in range(int(round(EMERGENCY_SUSTAIN_S / DT_MDL)) + 1):
    dh.update(yank, False, 0.0, model=_Model(y, 0.0), engaged=True)
  assert dh.lane_change_state == LaneChangeState.off
  assert dh.end_reason == "emergency_yank"


def test_same_direction_confirm_push_does_not_cancel_during_fade():
  dh = _dh()
  y = _committed_in_fade(dh)
  push = _CS(left=True, steering_pressed=True, steering_torque=1.5, hands_on=1)
  for _ in range(10):
    dh.update(push, True, 0.0, model=_Model(y, 0.0), engaged=True)
  assert dh.lane_change_state != LaneChangeState.off


def test_opposite_stalk_still_cancels_during_fade():
  dh = _dh()
  y = _committed_in_fade(dh)
  dh.update(_CS(right=True, lever=2), True, 0.0, model=_Model(y, 0.0), engaged=True)
  dh.update(_CS(right=True, lever=0), True, 0.0, model=_Model(y, 0.0), engaged=True)
  assert dh.lane_change_state == LaneChangeState.off
  assert dh.end_reason == "opposite_stalk"


def test_disengage_still_cancels_during_fade():
  dh = _dh()
  y = _committed_in_fade(dh)
  dh.update(_CS(), False, 0.0, model=_Model(y, 0.0), engaged=False)
  assert dh.lane_change_state == LaneChangeState.off
  assert dh.end_reason == "disengaged"


def test_below_20_mph_still_ends_during_fade():
  dh = _dh()
  y = _committed_in_fade(dh)
  dh.update(_CS(v_ego=5.0), True, 0.0, model=_Model(y, 0.0), engaged=True)
  assert dh.lane_change_state == LaneChangeState.off
  assert dh.end_reason == "below_speed"


def test_param_reader_defaults_on_and_follows_param():
  class _P:
    def __init__(self, v):
      self.v = v

    def get_bool(self, k):
      assert k == PARAM_ENABLED
      return self.v
  p = _P(False)
  e = EnabledParam(params=p, period_s=1.0)
  assert e.get(0.0) is False
  p.v = True
  assert e.get(0.5) is False      # rate limited
  assert e.get(1.0) is True

  class _Broken:
    def get_bool(self, k):
      raise RuntimeError
  assert EnabledParam(params=_Broken()).get(0.0) is True


# ---------------------------------------------------------------- leftover lamp after the change

def _hold_lat(hold, left, right, alc, stalk=0, pressed=False, soft_lat_on=False):
  return lat_active_with_blinker_pause(
    active=True, steer_fault_temporary=False, steer_fault_permanent=False, standstill=False,
    steer_at_standstill=False, left_blinker=left, right_blinker=right, steering_pressed=pressed,
    hold=hold, alc_active=alc, v_ego=26.8, stalk_state=stalk, engaged=True, soft_lat_on=soft_lat_on)


@pytest.mark.parametrize("dark_gap_s", [0.0, 0.5, 1.2, 2.0])
def test_leftover_lamp_after_lane_change_never_pauses_steering(dark_gap_s):
  """ALC ends with the lamp still lit (or it flashes again after a dark gap, even > 1 s):
  stalk at IDLE, so it is a leftover keep-alive flash. latActive stays on, no driver turn."""
  hold = BlinkerLateralHold()
  dt = 0.01
  for _ in range(200):                               # 2 s of ALC with flashing lamp
    assert _hold_lat(hold, True, False, alc=True)
  for _ in range(int(dark_gap_s / dt)):
    assert _hold_lat(hold, False, False, alc=False)
  for i in range(100):                               # leftover flashes after ALC off
    lamp = (i // 33) % 2 == 0
    assert _hold_lat(hold, lamp, False, alc=False), (dark_gap_s, i)
    assert not hold.turn_active
  assert hold.state_name in ("alc_keep", "idle")


def test_real_stalk_turn_right_after_lane_change_still_pauses():
  hold = BlinkerLateralHold()
  for _ in range(200):
    _hold_lat(hold, True, False, alc=True)
  for _ in range(150):
    _hold_lat(hold, False, False, alc=False)
  # Driver holds the stalk LEFT (a turn, not a tip): lamp on, stalk LEFT > 0.4 s.
  paused = False
  for _ in range(80):
    paused = not _hold_lat(hold, True, False, alc=False, stalk=1)
  assert paused and hold.turn_active
  assert POST_ALC_LAMP_GRACE_S >= 2.0


def test_lines_gone_from_the_start_never_commit_and_cancel():
  """Commitment needs the line actually seen: lines vanishing right at the start still cancel."""
  dh = _dh()
  _start(dh)
  for _ in range(int(round(2.0 / DT_MDL))):
    _step(dh, 0.0, prob=0.05)
  assert dh.lane_change_state == LaneChangeState.off
  assert dh.end_reason == "low_conf_precommit"


def test_change_that_never_moves_does_not_commit():
  """Locked and lat active, but the car has not moved toward the target: a fade still cancels."""
  dh = _dh()
  _start(dh)
  for _ in range(int(round(1.0 / DT_MDL))):
    _step(dh, 0.0)
  assert not dh.target.committed
  for _ in range(int(round(LOW_CONFIDENCE_CANCEL_S / DT_MDL)) + 1):
    _step(dh, 0.0, prob=0.05)
  assert dh.lane_change_state == LaneChangeState.off
  assert dh.end_reason == "low_conf_precommit"
