"""Co-op braking from-stop release vs the stoplight detector (stoplightNAP)."""
import time

import pytest

from opendbc.car.tesla.values import CruiseButtons
from openpilot.selfdrive.nap.coop_braking import coop_braking as cb
from openpilot.selfdrive.nap.coop_braking.tests.test_coop_braking import Sim, _install, set_lead  # noqa: F401


@pytest.fixture(autouse=True)
def _reset_light():
  cb._stoplight.update(seen=False, enabled=False, gated=False, red=False, green=False, t=0.0)
  yield
  cb._stoplight.update(seen=False, enabled=False, gated=False, red=False, green=False, t=0.0)


def light(*, red=False, green=False, enabled=True, gated=True, age=0.0, seen=True):
  cb._stoplight.update(seen=seen, enabled=enabled, gated=gated, red=red, green=green,
                       t=time.monotonic() - age)


def stopped_coop_pause(*, with_lead=True):
  s = Sim(set_mph=35.0, v_mph=15.0)
  if with_lead:
    set_lead(v_lead=0.0, v_rel=0.0, d_rel=3.5, model_prob=0.98)
  s.step(200, brake=True, v_mph=0.0)
  assert s.coop.paused
  return s


def test_stopped_red_behind_confirmed_lead_enters_red_hold():
  s = stopped_coop_pause(with_lead=True)
  light(red=True)
  s.step(1, brake=False)
  assert not s.eng.enableLongControl and s.eng.cruiseEnabled
  assert s.coop.red_hold
  assert s.set_mph() == pytest.approx(35.0)
  s.step(300, brake=False)
  light(red=True)
  assert not s.eng.enableLongControl


def test_red_hold_releases_when_confirmed_lead_pulls_away():
  # Fixes Dec 27 3:36 PM stop: confirmed car ahead pulling away releases red_hold.
  s = stopped_coop_pause(with_lead=True)
  light(red=True)
  s.step(1, brake=False)
  assert s.coop.red_hold and not s.eng.enableLongControl
  set_lead(v_lead=1.2, v_rel=1.2, d_rel=4.2, model_prob=0.98)
  s.step(25, brake=False)
  assert s.eng.enableLongControl
  assert not s.coop.red_hold
  assert s.set_mph() == pytest.approx(35.0)


def test_red_hold_green_transitions_to_lead_hold_until_lead_moves():
  s = stopped_coop_pause(with_lead=True)
  light(red=True)
  s.step(1, brake=False)
  assert s.coop.red_hold
  light(red=False, green=True)
  s.step(1, brake=False)
  assert not s.eng.enableLongControl
  assert not s.coop.red_hold and s.coop.lead_hold
  set_lead(v_lead=1.0, v_rel=1.0, d_rel=4.2, model_prob=0.98)
  s.step(25, brake=False)
  assert s.eng.enableLongControl


def test_stopped_red_without_confirmed_lead_stays_paused_until_stalk():
  s = stopped_coop_pause(with_lead=False)
  light(red=True)
  s.step(1, brake=False)
  assert not s.coop.red_hold and not s.eng.enableLongControl
  light(red=False, green=True)
  s.step(20, brake=False)
  assert not s.eng.enableLongControl


def test_red_hold_set_pull_lets_driver_go():
  s = stopped_coop_pause(with_lead=True)
  light(red=True)
  s.step(1, brake=False)
  s.step(1, brake=False, button=CruiseButtons.MAIN)
  s.step(3, brake=False)
  # Swallowed standstill SET keeps the red hold armed for the lead pull-away.
  assert s.coop.red_hold and not s.eng.enableLongControl


def test_red_hold_gas_press_cancels_auto_resume():
  s = stopped_coop_pause(with_lead=True)
  light(red=True)
  s.step(1, brake=False)
  assert s.coop.red_hold
  s.step(2, brake=False, gas=True)
  assert not s.coop.red_hold
  set_lead(v_lead=2.0, v_rel=2.0, d_rel=6.0, model_prob=0.98)
  s.step(30, brake=False, gas=False)
  assert not s.eng.enableLongControl


def test_red_hold_lead_disappears_cancels_auto_resume():
  s = stopped_coop_pause(with_lead=True)
  light(red=True)
  s.step(1, brake=False)
  assert s.coop.red_hold
  set_lead(present=False)
  s.step(120, brake=False)
  assert not s.coop.red_hold
  assert not s.eng.enableLongControl


def test_launch_arm_release_at_red_behind_lead_enters_red_hold():
  s = Sim(v_mph=0.0)
  e = s.eng
  e.cruiseEnabled = False
  e.enableLongControl = False
  s.coop.last_set_kph = 40.0 * 1.609344
  set_lead(v_lead=0.0, v_rel=0.0, d_rel=4.0, model_prob=0.95)
  s.step(1, brake=True, button=CruiseButtons.MAIN)
  s.step(5, brake=True)
  s.step(1, brake=True, button=CruiseButtons.MAIN)
  s.step(2, brake=True)
  assert s.coop.paused
  light(red=True)
  s.step(1, brake=False)
  assert not e.enableLongControl and s.coop.red_hold
