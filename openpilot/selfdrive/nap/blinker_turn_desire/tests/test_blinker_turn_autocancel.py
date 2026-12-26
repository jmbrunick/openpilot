"""Turn / off-ramp blinker auto-cancel and the "Cancel Turn Signal" reminder."""
import math
from types import SimpleNamespace

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper, DT_MDL
from openpilot.selfdrive.nap.blinker_turn_desire.blinker_turn_desire import BlinkerTurnDesire
from openpilot.selfdrive.nap.blinker_turn_desire.cancel_reminder import BlinkerCancelReminder, REMINDER_GRACE_S
from openpilot.selfdrive.nap.blinker_turn_desire.turn_completion import (
  MIN_HEADING_DEG, STEER_RATIO, WHEELBASE_M, yaw_rate_estimate_dps,
)

D = log.Desire
LCS = log.LaneChangeState
DT_CTRL = 0.01


def cs(lever=0, left=False, right=False, v=10.0, steer=0.0):
  return SimpleNamespace(vEgo=v, leftBlinker=left, rightBlinker=right,
                         steeringPressed=False, steeringTorque=0.0,
                         leftBlindspot=False, rightBlindspot=False,
                         turnSignalStalkState=lever, steeringAngleDeg=steer)


def model(turn_left=0.0, turn_right=0.0, lc_state=LCS.off):
  ds = [0.0] * 7
  ds[int(D.turnLeft)] = turn_left
  ds[int(D.turnRight)] = turn_right
  return SimpleNamespace(meta=SimpleNamespace(desireState=ds, laneChangeState=lc_state))


def steer_for_heading_rate(dps, v):
  """Steering angle (deg, + left) that gives the kinematic heading rate dps at speed v."""
  road = math.atan(math.radians(dps) * WHEELBASE_M / v)
  return math.degrees(road) * STEER_RATIO


class Sim:
  """Drives DesireHelper (modeld, 20 Hz) and the reminder (selfdrived, 100 Hz) together."""

  def __init__(self):
    self.dh = DesireHelper()
    self.rem = BlinkerCancelReminder()
    self.desires = []
    self.alerts = []
    self.heading = 0.0   # integrated true heading, + left
    self.t = 0.0

  @property
  def turn(self) -> BlinkerTurnDesire:
    return self.dh._blinker_turn

  def step(self, seconds, *, lever=0, lamp=0, steer=0.0, v=10.0, m_left=0.0, m_right=0.0,
           flash=True, engaged=True, lc_state=LCS.off):
    """lamp: 0 off, 1 left, 2 right, 3 hazards. flash: lamps blink (0.3 s on / 0.2 s off)."""
    n = int(round(seconds / DT_MDL))
    for _ in range(n):
      on = (not flash) or ((self.t % 0.5) < 0.3)
      left = lamp in (1, 3) and on
      right = lamp in (2, 3) and on
      c = cs(lever=lever, left=left, right=right, v=v, steer=steer)
      m = model(m_left, m_right, lc_state)
      self.dh.update(c, True, 0.0, model=m, engaged=engaged)
      self.desires.append(self.dh.desire)
      a = False
      for _ in range(int(round(DT_MDL / DT_CTRL))):
        a = self.rem.update(c, engaged=engaged, lane_change_state=lc_state, dt=DT_CTRL, model=m)
      self.alerts.append(a)
      self.heading += yaw_rate_estimate_dps(steer, v) * DT_MDL
      self.t += DT_MDL

  def latch(self, lever):
    self.step(0.8, lever=lever, lamp=lever, flash=False)


def offramp(sim, lever=2, early_straight_s=4.0):
  """Latch, cruise straight, peel off ~20 deg to the right, straighten on the ramp."""
  sim.latch(lever)
  sim.step(early_straight_s, lamp=lever)
  sim.step(1.0, lamp=lever, steer=-25.0, v=25.0)                  # turn in
  sim.step(2.0, lamp=lever, steer=-12.0, v=24.0, m_right=0.6)     # arc
  sim.step(1.0, lamp=lever, steer=15.0, v=23.0, m_right=0.3)      # unwind
  sim.step(3.0, lamp=lever, steer=0.0, v=22.0, m_right=0.05)      # straight on ramp


def turn90(sim, lever):
  sgn = 1.0 if lever == 1 else -1.0
  ml, mr = (0.7, 0.0) if lever == 1 else (0.0, 0.7)
  sim.latch(lever)
  sim.step(3.0, lamp=lever, v=8.0)
  sim.step(1.5, lamp=lever, steer=sgn * 180.0, v=5.0, m_left=ml, m_right=mr)
  sim.step(4.5, lamp=lever, steer=sgn * 150.0, v=4.5, m_left=ml, m_right=mr)
  sim.step(1.0, lamp=lever, steer=-sgn * 60.0, v=5.0)
  sim.step(1.5, lamp=lever, steer=0.0, v=7.0)


# ---------------- completion detection ----------------

def test_offramp_completes_after_peel_off_and_straightening():
  s = Sim()
  offramp(s)
  assert -26.0 < s.heading < -15.0
  assert s.turn.active and s.turn.completed
  assert s.turn.completion.heading_deg >= MIN_HEADING_DEG


def test_90_degree_left_turn_completes():
  s = Sim()
  turn90(s, 1)
  assert 75.0 < s.heading < 110.0
  assert s.turn.completed


def test_90_degree_right_turn_completes():
  s = Sim()
  turn90(s, 2)
  assert -110.0 < s.heading < -75.0
  assert s.turn.completed


def test_early_latch_on_straight_never_completes():
  s = Sim()
  s.latch(1)
  s.step(30.0, lamp=1)                       # long straight cruise, blinker latched early
  assert s.turn.active and not s.turn.completed
  assert all(d == D.none for d in s.desires)
  assert not any(s.alerts)


def test_straight_with_small_lane_corrections_never_completes():
  s = Sim()
  s.latch(2)
  for _ in range(20):
    s.step(1.0, lamp=2, steer=-6.0, v=28.0)
    s.step(1.0, lamp=2, steer=6.0, v=28.0)
  assert not s.turn.completed
  assert not any(s.alerts)


def test_no_completion_mid_turn_before_straightening():
  s = Sim()
  s.latch(1)
  s.step(2.0, lamp=1, v=8.0)
  s.step(2.0, lamp=1, steer=150.0, v=5.0, m_left=0.7)
  assert s.turn.completion.started
  assert not s.turn.completed


def test_model_still_showing_turn_waits_for_longer_settle():
  s = Sim()
  s.latch(2)
  s.step(1.0, lamp=2, steer=-25.0, v=25.0)
  s.step(2.0, lamp=2, steer=-12.0, v=24.0, m_right=0.6)
  s.step(0.9, lamp=2, steer=0.0, v=22.0, m_right=0.6)   # straight but model still says turn
  assert not s.turn.completed
  s.step(0.6, lamp=2, steer=0.0, v=22.0, m_right=0.6)
  assert s.turn.completed


# ---------------- turn desire stops after completion ----------------

def test_turn_desire_stops_after_completion_while_blinker_stays_latched():
  s = Sim()
  turn90(s, 1)
  assert s.turn.completed
  n = len(s.desires)
  s.step(8.0, lamp=1)                         # stalk still latched, driving straight after the turn
  assert all(d == D.none for d in s.desires[n:])
  assert s.turn.active                        # latch itself still tracked until blinker off


def test_new_latch_after_blinker_off_turns_again():
  s = Sim()
  turn90(s, 1)
  s.step(1.5, lamp=0, flash=False)
  assert not s.turn.active
  n = len(s.desires)
  s.latch(1)
  s.step(1.0, lamp=1, v=0.5)
  assert D.turnLeft in s.desires[n:]
  assert not s.turn.completed


def test_hazards_reset_completion():
  s = Sim()
  turn90(s, 2)
  assert s.turn.completed
  s.step(0.2, lamp=3, flash=False)
  assert not s.turn.completed
  n = len(s.desires)
  s.latch(2)
  s.step(1.0, lamp=2, v=0.5)
  assert D.turnRight in s.desires[n:]


# ---------------- ALC tips unaffected ----------------

def test_short_tip_lane_change_unaffected():
  dh = DesireHelper()
  seq = []

  def run(c, n, m=None):
    for _ in range(n):
      dh.update(c, True, 0.0, model=m, engaged=True)
      seq.append((dh.desire, dh.lane_change_state))

  run(cs(v=25.0), 2)
  run(cs(lever=1, left=True, v=25.0), 3)
  run(cs(left=True, v=25.0), 2)
  assert dh.lane_change_state == LCS.preLaneChange
  nudge = cs(left=True, v=25.0, steer=8.0)
  nudge.steeringPressed = True
  nudge.steeringTorque = 1.0
  run(nudge, 10)
  # lane change runs, car moves over with small wheel angles, straightens
  for k in range(60):
    run(cs(left=(k % 10) < 6, v=25.0, steer=6.0 if k < 30 else 0.0), 1)
  assert D.laneChangeLeft in [d for d, _ in seq]
  assert D.turnLeft not in [d for d, _ in seq] and D.turnRight not in [d for d, _ in seq]
  assert not dh._blinker_turn.completed


def test_reminder_never_for_alc_tip():
  rem = BlinkerCancelReminder()
  dh = DesireHelper()
  dh.update(cs(v=25.0), True, 0.0, engaged=True)
  for _ in range(3):
    dh.update(cs(lever=1, left=True, v=25.0), True, 0.0, engaged=True)
  alerts = []
  for k in range(1500):
    c = cs(left=(k % 50) < 30, v=25.0, steer=5.0 if k < 200 else 0.0)
    dh.update(c, True, 0.0, engaged=True)
    alerts.append(rem.update(c, engaged=True, lane_change_state=dh.lane_change_state, dt=DT_CTRL))
  assert not any(alerts)


# ---------------- reminder ----------------

def test_reminder_shows_right_away_when_blinker_stays_latched_and_clears_on_off():
  s = Sim()
  turn90(s, 1)
  assert s.turn.completed
  s.step(0.2, lamp=1)
  assert s.alerts[-1]                         # stage 1: reminder up right away
  assert not s.rem.chime                      # silent until REMINDER_GRACE_S
  s.step(REMINDER_GRACE_S, lamp=1)
  assert s.alerts[-1]
  assert s.rem.chime                          # stage 2: gentle ding
  s.step(0.7, lamp=0, flash=False)            # driver cancels the blinker (dark > 0.6 s flash-gap window)
  assert not s.alerts[-1]
  s.step(3.0, lamp=0, flash=False)
  assert not any(s.alerts[-int(3.0 / DT_MDL):])


def test_no_reminder_when_blinker_turns_off_within_grace():
  s = Sim()
  offramp(s, lever=2)
  assert s.turn.completed
  s.step(1.5, lamp=0, flash=False)            # Tesla / driver cancelled promptly
  s.step(6.0, lamp=0, flash=False)
  assert not any(s.alerts[-int(6.0 / DT_MDL):])
  assert not s.rem.chime


def test_reminder_clears_on_disengage():
  s = Sim()
  turn90(s, 2)
  s.step(REMINDER_GRACE_S + 1.0, lamp=2)
  assert s.alerts[-1]
  s.step(0.1, lamp=2, engaged=False)
  assert not s.alerts[-1]


def test_reminder_not_during_early_latched_straight():
  s = Sim()
  s.latch(2)
  s.step(20.0, lamp=2)
  assert not any(s.alerts)


def test_reminder_flash_gaps_do_not_clear_it():
  s = Sim()
  turn90(s, 1)
  s.step(REMINDER_GRACE_S + 1.0, lamp=1, flash=True)
  tail = s.alerts[-int(0.9 / DT_MDL):]
  assert all(tail)
