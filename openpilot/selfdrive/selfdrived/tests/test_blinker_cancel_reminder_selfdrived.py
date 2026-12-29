"""Regression: PR #460 read self.sm['carState'] inside selfdrived.update_events.

selfdrived does not subscribe to carState through its SubMaster (carState
arrives on its own socket and is passed in as CS), so every engaged cycle
raised KeyError('carState') once modelV2 had been seen.

These tests run the real SelfdriveD.update_events with its real SubMaster
service list and real capnp car.CarState / modelV2 messages.
"""
from opendbc.car.structs import car

from openpilot.cereal import log
from openpilot.selfdrive.selfdrived.selfdrived import SelfdriveD

DT_CTRL = 0.01
EV = log.OnroadEvent.EventName
PREAP = 'TESLA_MODEL_S_PREAP'


def make_sd():
  CP = car.CarParams.new_message()
  CP.carFingerprint = PREAP
  sd = SelfdriveD(CP=CP)
  sd.initialized = True
  # The real SubMaster must not know carState; the test is meaningless otherwise.
  assert 'carState' not in sd.sm.data
  assert 'modelV2' in sd.sm.data
  return sd


class Drive:
  def __init__(self):
    self.sd = make_sd()
    self.t = 0.0

  def run(self, seconds, *, lever=0, lamp=0, steer=0.0, v=10.0, m_right=0.0,
          flash=True, engaged=True, seen_model=True):
    """lamp: 0 off, 1 left, 2 right, 3 hazards. Returns reminder flag per cycle."""
    out = []
    for _ in range(int(round(seconds / DT_CTRL))):
      on = (not flash) or ((self.t % 0.5) < 0.3)
      CS = car.CarState.new_message()
      CS.vEgo = v
      CS.steeringAngleDeg = steer
      CS.turnSignalStalkState = lever
      CS.leftBlinker = lamp in (1, 3) and on
      CS.rightBlinker = lamp in (2, 3) and on
      mm = log.ModelDataV2.new_message()
      mm.meta.init('desireState', 7)[int(log.Desire.turnRight)] = m_right
      self.sd.sm.data['modelV2'] = mm.as_reader()
      self.sd.sm.seen['modelV2'] = seen_model
      self.sd.enabled = engaged
      self.sd.update_events(CS)  # must not raise KeyError / AttributeError
      out.append(EV.blinkerCancelReminder in self.sd.events.names)
      self.t += DT_CTRL
    return out

  def offramp_right(self):
    self.run(0.8, lever=2, lamp=2, flash=False)
    self.run(4.0, lamp=2)
    self.run(1.0, lamp=2, steer=-25.0, v=25.0)
    self.run(2.0, lamp=2, steer=-12.0, v=24.0, m_right=0.6)
    self.run(1.0, lamp=2, steer=15.0, v=23.0, m_right=0.3)
    return self.run(3.0, lamp=2, steer=0.0, v=22.0, m_right=0.05)


def test_engaged_cycle_does_not_raise_keyerror():
  d = Drive()
  assert not any(d.run(2.0))
  assert not any(d.run(2.0, lever=2, lamp=2, flash=False))


def test_engaged_before_modelv2_seen_and_disengaged_are_fine():
  d = Drive()
  assert not any(d.run(1.0, lever=2, lamp=2, seen_model=False))
  assert not any(d.run(1.0, lever=2, lamp=2, engaged=False))


def test_reminder_fires_after_finished_offramp_and_clears_when_blinker_off():
  d = Drive()
  d.offramp_right()
  assert d.sd.blinker_cancel_reminder._turn.completed
  held = d.run(6.0, lamp=2, steer=0.0, v=22.0, m_right=0.05)
  assert held[-1], "reminder should show while the blinker stays on after the turn"
  assert held[0], "stage 1 reminder should show right away once the turn is finished"
  off = d.run(1.5, lamp=0, flash=False)
  assert not off[-1], "reminder should clear once the blinker is off"


def test_reminder_clears_on_disengage():
  d = Drive()
  d.offramp_right()
  assert d.run(6.0, lamp=2, steer=0.0, v=22.0, m_right=0.05)[-1]
  assert not any(d.run(0.5, lamp=2, engaged=False))
  assert not d.sd.blinker_cancel_reminder.alert


def test_early_latched_blinker_on_straight_road_no_reminder():
  d = Drive()
  d.run(0.8, lever=2, lamp=2, flash=False)
  assert not any(d.run(30.0, lamp=2, v=25.0))


# ---------------- staged reminder: silent at 0 s, gentle ding at >= 3.5 s ----------------

def reminder_alerts(d):
  """Alerts selfdrived would build for the reminder event (WARNING type, as when active)."""
  from openpilot.selfdrive.selfdrived.events import ET
  alerts = d.sd.events.create_alerts([ET.WARNING], [d.sd.CP, car.CarState.new_message(), d.sd.sm, False, 0, None])
  return [a for a in alerts if a.alert_type.startswith("blinkerCancelReminder/")]


def staged_run(d, seconds, **kw):
  """Like Drive.run, but records (shown, audibleAlert, alertSize) per cycle."""
  out = []
  for _ in range(int(round(seconds / DT_CTRL))):
    shown = d.run(DT_CTRL, **kw)[0]
    al = reminder_alerts(d) if shown else []
    out.append((shown, al[0].audible_alert if al else None, al[0].alert_size if al else None,
                al[0].alert_text_1 if al else None))
  return out


def test_staged_reminder_silent_then_gentle_ding_and_clears_on_blinker_off():
  AA = log.SelfdriveState.AudibleAlert
  d = Drive()
  d.run(0.8, lever=2, lamp=2, flash=False)
  d.run(4.0, lamp=2)
  d.run(1.0, lamp=2, steer=-25.0, v=25.0)
  d.run(2.0, lamp=2, steer=-12.0, v=24.0, m_right=0.6)
  d.run(1.0, lamp=2, steer=15.0, v=23.0, m_right=0.3)
  # straighten on the ramp; find the cycle where the turn completes
  pre = staged_run(d, 3.0, lamp=2, steer=0.0, v=22.0, m_right=0.05)
  post = staged_run(d, 6.0, lamp=2, steer=0.0, v=22.0, m_right=0.05)
  seq = pre + post
  assert d.sd.blinker_cancel_reminder._turn.completed
  shown_idx = [i for i, s in enumerate(seq) if s[0]]
  assert shown_idx, "reminder should show"
  first = shown_idx[0]
  assert seq[first][3] == "Cancel Turn Signal"
  assert seq[first][1] == AA.none, "stage 1 is silent"
  ding_idx = [i for i, s in enumerate(seq) if s[1] == AA.preAlert]
  assert ding_idx, "stage 2 gentle ding should play"
  ding = ding_idx[0]
  delay = (ding - first) * DT_CTRL
  assert 3.4 <= delay <= 3.7, delay
  assert all(seq[i][1] == AA.none for i in range(first, ding))
  assert all(seq[i][0] and seq[i][1] == AA.preAlert for i in range(ding, len(seq)))
  assert all(seq[i][2] == log.SelfdriveState.AlertSize.mid for i in range(first, len(seq)))

  off = d.run(1.5, lamp=0, flash=False)
  assert not off[-1], "reminder clears once the blinker is off"
  assert reminder_alerts(d) == []
  assert not d.sd.blinker_cancel_reminder.chime


def test_staged_reminder_clears_on_disengage_without_crash():
  d = Drive()
  d.offramp_right()
  d.run(6.0, lamp=2, steer=0.0, v=22.0, m_right=0.05)
  assert d.sd.blinker_cancel_reminder.chime
  assert not any(d.run(0.5, lamp=2, engaged=False))
  assert reminder_alerts(d) == []
  assert not d.sd.blinker_cancel_reminder.chime
