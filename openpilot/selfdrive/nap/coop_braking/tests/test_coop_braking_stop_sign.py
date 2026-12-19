"""Co-op braking from-stop release vs stop signs (stopMapNAP / stopVerifyNAP)."""
import time

import pytest

from opendbc.car.tesla.values import CruiseButtons
from openpilot.selfdrive.nap.coop_braking import coop_braking as cb
from openpilot.selfdrive.nap.coop_braking.tests.test_coop_braking import Sim
from openpilot.selfdrive.nap.coop_braking.tests.test_coop_braking_red_light import light, stopped_coop_pause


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


def test_stopped_at_mapped_stop_sign_does_not_pull_away():
  s = stopped_coop_pause()
  mapped(8.0)
  s.step(1, brake=False)
  assert not s.eng.enableLongControl and s.eng.cruiseEnabled
  assert s.coop.sign_hold
  assert s.set_mph() == pytest.approx(35.0)
  light(green=True)
  s.step(200, brake=False)
  assert not s.eng.enableLongControl  # a stop sign never auto-goes, even on a green flag


def test_stopped_with_camera_stop_sign_does_not_pull_away():
  s = stopped_coop_pause()
  camera_sign()
  s.step(1, brake=False)
  assert not s.eng.enableLongControl and s.coop.sign_hold


def test_stop_sign_hold_ends_on_set():
  s = stopped_coop_pause()
  mapped(5.0)
  s.step(1, brake=False)
  s.step(1, brake=False, button=CruiseButtons.MAIN)
  s.step(3, brake=False)
  assert not s.coop.sign_hold


def test_far_mapped_stop_does_not_block():
  s = stopped_coop_pause()
  mapped(80.0)
  s.step(1, brake=False)
  assert s.eng.enableLongControl


@pytest.mark.parametrize("setup", ["stale_map", "inactive_map", "stale_camera", "inactive_verify", "none"])
def test_stale_or_absent_stop_sign_data_falls_back_to_resume(setup):
  s = stopped_coop_pause()
  if setup == "stale_map":
    mapped(5.0, age=5.0)
  elif setup == "inactive_map":
    mapped(-1.0, active=False)
  elif setup == "stale_camera":
    camera_sign(age=5.0)
  elif setup == "inactive_verify":
    camera_sign(active=False)
  s.step(1, brake=False)
  assert s.eng.enableLongControl
  assert not s.coop.sign_hold


def test_moving_pause_unaffected_by_stop_sign():
  s = Sim(set_mph=60.0, v_mph=55.0)
  s.step(20, slowing=True)
  s.step(50, brake=True, v_mph=50.0)
  mapped(5.0)
  s.step(1, brake=False)
  assert s.eng.enableLongControl
