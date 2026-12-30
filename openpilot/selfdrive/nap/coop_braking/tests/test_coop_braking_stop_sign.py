"""Co-op braking from-stop release vs stop signs (stopMapNAP / stopVerifyNAP)."""
import time

import pytest

from opendbc.car.tesla.values import CruiseButtons
from openpilot.selfdrive.nap.coop_braking import coop_braking as cb
from openpilot.selfdrive.nap.coop_braking.tests.test_coop_braking import Sim, _install, set_lead  # noqa: F401
from openpilot.selfdrive.nap.coop_braking.tests.test_coop_braking_red_light import stopped_coop_pause


@pytest.fixture(autouse=True)
def _reset():
  cb._stopmap.update(seen=False, active=False, dist=-1.0, t=0.0)
  cb._stopverify.update(seen=False, active=False, sign=False, t=0.0)
  cb._stoplight.update(seen=False, enabled=False, gated=False, red=False, green=False, t=0.0)
  yield


def mapped(dist, *, active=True, age=0.0):
  cb._stopmap.update(seen=True, active=active, dist=dist, t=time.monotonic() - age)


def camera_sign(*, sign=True, active=True, age=0.0):
  cb._stopverify.update(seen=True, active=active, sign=sign, t=time.monotonic() - age)


def test_stopped_at_mapped_stop_sign_without_lead_goes_on_brake_release():
  # Dec 29 2026: at a stop sign, below 1 mph and then the brake released means go.
  s = stopped_coop_pause(with_lead=False)
  mapped(8.0)
  s.step(40, brake=False)
  assert s.eng.enableLongControl
  assert not s.coop.sign_hold


def test_stop_sign_release_before_below_1mph_stays_paused():
  s = Sim(set_mph=35.0, v_mph=15.0)
  s.step(100, brake=True, v_mph=4.0)
  assert s.coop.paused
  mapped(8.0)
  s.step(40, brake=False, v_mph=4.0)
  assert not s.eng.enableLongControl and s.eng.cruiseEnabled


def test_stopped_at_stop_sign_behind_confirmed_lead_holds_until_pullaway():
  s = stopped_coop_pause(with_lead=True)
  mapped(8.0)
  s.step(1, brake=False)
  assert s.coop.sign_hold and not s.eng.enableLongControl
  set_lead(v_lead=1.2, v_rel=1.2, d_rel=4.2, model_prob=0.98)
  s.step(25, brake=False)
  assert s.eng.enableLongControl and not s.coop.sign_hold


def test_camera_stop_sign_behind_confirmed_lead_holds_until_pullaway():
  s = stopped_coop_pause(with_lead=True)
  camera_sign()
  s.step(1, brake=False)
  assert s.coop.sign_hold and not s.eng.enableLongControl
  set_lead(v_lead=1.2, v_rel=1.2, d_rel=4.2, model_prob=0.98)
  s.step(25, brake=False)
  assert s.eng.enableLongControl and not s.coop.sign_hold


def test_stop_sign_hold_cancels_if_lead_disappears():
  s = stopped_coop_pause(with_lead=True)
  mapped(5.0)
  s.step(1, brake=False)
  assert s.coop.sign_hold
  set_lead(present=False)
  s.step(120, brake=False)
  assert not s.coop.sign_hold and not s.eng.enableLongControl


def test_stop_sign_hold_ends_on_set():
  s = stopped_coop_pause(with_lead=True)
  mapped(5.0)
  s.step(1, brake=False)
  assert s.coop.sign_hold
  s.step(1, brake=False, button=CruiseButtons.MAIN)
  s.step(3, brake=False)
  # Swallowed standstill SET keeps the stop-sign hold armed for the lead pull-away.
  assert s.coop.sign_hold and not s.eng.enableLongControl
