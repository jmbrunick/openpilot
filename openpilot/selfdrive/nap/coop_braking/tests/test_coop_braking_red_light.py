"""Co-op braking from-stop release vs the stoplight detector (stoplightNAP)."""
import time

import pytest

from opendbc.car.tesla.values import CruiseButtons
from openpilot.selfdrive.nap.coop_braking import coop_braking as cb
from openpilot.selfdrive.nap.coop_braking.tests.test_coop_braking import Sim


@pytest.fixture(autouse=True)
def _reset_light():
  cb._stoplight.update(seen=False, enabled=False, gated=False, red=False, green=False, t=0.0)
  yield
  cb._stoplight.update(seen=False, enabled=False, gated=False, red=False, green=False, t=0.0)


def light(*, red=False, green=False, enabled=True, gated=True, age=0.0, seen=True):
  cb._stoplight.update(seen=seen, enabled=enabled, gated=gated, red=red, green=green,
                       t=time.monotonic() - age)


def stopped_coop_pause():
  s = Sim(set_mph=35.0, v_mph=15.0)
  s.step(20, slowing=True)
  s.step(200, brake=True, v_mph=0.0)
  assert s.coop.paused
  return s


def test_stopped_red_release_does_not_pull_away():
  s = stopped_coop_pause()
  light(red=True)
  s.step(1, brake=False)
  assert not s.eng.enableLongControl and s.eng.cruiseEnabled
  assert s.coop.red_hold
  assert s.set_mph() == pytest.approx(35.0)
  s.step(300, brake=False)
  light(red=True)
  assert not s.eng.enableLongControl


def test_red_hold_goes_when_light_turns_green():
  s = stopped_coop_pause()
  light(red=True)
  s.step(1, brake=False)
  assert not s.eng.enableLongControl
  light(red=False, green=True)
  s.step(1, brake=False)
  assert s.eng.enableLongControl
  assert not s.coop.red_hold
  assert s.set_mph() == pytest.approx(35.0)


def test_red_hold_set_pull_lets_driver_go():
  s = stopped_coop_pause()
  light(red=True)
  s.step(1, brake=False)
  s.step(1, brake=False, button=CruiseButtons.MAIN)
  s.step(3, brake=False)
  # At a stop one SET arms the usual wait-for-gas resume; it ends the red hold.
  assert not s.coop.red_hold
  light(green=True)
  s.step(3, brake=False)
  assert not s.eng.enableLongControl  # green no longer auto-goes after the SET


def test_red_hold_brake_again_cancels_auto_green_go():
  s = stopped_coop_pause()
  light(red=True)
  s.step(1, brake=False)
  s.step(5, brake=True)
  assert not s.coop.red_hold
  light(green=True)
  s.step(5, brake=True)
  s.step(5, brake=False)
  assert not s.eng.enableLongControl


@pytest.mark.parametrize("state", [
  {"red": False, "green": True},   # green
  {"red": False, "green": False},  # no red detected
])
def test_stopped_green_or_no_red_resumes(state):
  s = stopped_coop_pause()
  light(**state)
  s.step(1, brake=False)
  assert s.eng.enableLongControl
  assert not s.coop.red_hold


@pytest.mark.parametrize("state", [
  {"seen": False},                               # never received
  {"red": True, "age": 5.0},                        # stale
  {"red": True, "enabled": False},                  # detector toggle off
  {"red": True, "gated": False},                    # not stopped-in-Drive gated
])
def test_unavailable_or_stale_detector_falls_back_to_resume(state):
  s = stopped_coop_pause()
  light(**state)
  s.step(1, brake=False)
  assert s.eng.enableLongControl
  assert not s.coop.red_hold


def test_moving_pause_unaffected_by_red():
  s = Sim(set_mph=60.0, v_mph=55.0)
  s.step(20, slowing=True)
  s.step(50, brake=True, v_mph=50.0)
  assert s.coop.paused
  light(red=True)
  s.step(1, brake=False)
  assert s.eng.enableLongControl
  assert not s.coop.red_hold


def test_red_hold_does_not_go_on_green_while_brake_held_or_moving():
  s = stopped_coop_pause()
  light(red=True)
  s.step(1, brake=False)
  light(green=True)
  s.step(5, brake=False, v_mph=6.0)  # rolling (driver crept) -> no auto go
  assert not s.eng.enableLongControl


def test_launch_arm_release_at_red_does_not_pull_away():
  s = Sim(v_mph=0.0)
  e = s.eng
  e.cruiseEnabled = False
  e.enableLongControl = False
  s.coop.last_set_kph = 40.0 * 1.609344
  s.step(1, brake=True, button=CruiseButtons.MAIN)
  s.step(5, brake=True)
  s.step(1, brake=True, button=CruiseButtons.MAIN)
  s.step(2, brake=True)
  assert s.coop.paused
  light(red=True)
  s.step(1, brake=False)
  assert not e.enableLongControl and s.coop.red_hold
