"""Co-op braking (nap/coop_braking) on the real Pre-AP engagement + card patches."""
import time
from pathlib import Path
from types import SimpleNamespace

import pytest

from opendbc.car.tesla.preap.engagement import PreAPEngagement
from opendbc.car.tesla.values import CruiseButtons
from openpilot.selfdrive.car.tesla.preap_blinker_lat_pause import install_blinker_lat_pause
from openpilot.selfdrive.nap.coop_braking import coop_braking as cb

MPH = 0.44704
DT_MS = 10
ROOT = Path(__file__).resolve().parents[5]


@pytest.fixture(autouse=True)
def _install(monkeypatch):
  install_blinker_lat_pause()
  cb.install_coop_braking()
  monkeypatch.setattr(cb, "coop_braking_enabled", lambda: True)
  cb._lead.update(seen=False, valid=False, present=False, vLead=0.0, vRel=0.0, dRel=0.0,
                  radar=False, modelProb=0.0, t=0.0)
  cb._stoplight.update(seen=False, enabled=False, gated=False, red=False, green=False, t=0.0)
  cb._stopmap.update(seen=False, active=False, dist=-1.0, t=0.0)
  cb._stopverify.update(seen=False, active=False, sign=False, t=0.0)
  cb._map.update(seen=False, alive=False, valid=False, db=False, lat=0.0, lon=0.0,
                 highway="", way=0, dist=0.0, ring=False)
  yield
  cb.uninstall_brake_resume_hook()


def set_lead(*, present=True, v_lead=0.0, v_rel=0.0, d_rel=8.0, model_prob=0.95,
             radar=True, valid=True, age=0.0, seen=True):
  cb._lead.update(seen=seen, valid=valid, present=present, vLead=v_lead, vRel=v_rel,
                  dRel=d_rel, radar=radar, modelProb=model_prob, t=time.monotonic() - age)


class Sim:
  def __init__(self, set_mph=60.0, v_mph=55.0):
    self.eng = PreAPEngagement(double_pull_enabled=True, double_pull_window_ms=400)
    e = self.eng
    e.cruiseEnabled = True
    e.enableLongControl = True
    e.enableJustCC = False
    e.pedal_speed_kph = set_mph * 1.609344
    e._nap_held_max_kph = e.pedal_speed_kph
    self.t = 100000.0
    self.v = v_mph * MPH
    self.a = 0.0
    self.buttons = CruiseButtons.IDLE
    self.brake = False
    self.gas = False
    e._nap_left_blinker = False
    e._nap_right_blinker = False
    e._nap_meas_angle_deg = 0.0
    e._nap_gas_pressed = False

  @property
  def coop(self):
    return cb._coop_for(self.eng)

  def step(self, n=1, *, brake=None, gas=None, button=None, v_mph=None, a=None,
           left=None, right=None, angle=None):
    for _ in range(n):
      self.t += DT_MS
      if brake is not None:
        self.brake = brake
      if gas is not None:
        self.gas = gas
      if v_mph is not None:
        self.v = v_mph * MPH
      if a is not None:
        self.a = a
      if left is not None:
        self.eng._nap_left_blinker = left
      if right is not None:
        self.eng._nap_right_blinker = right
      if angle is not None:
        self.eng._nap_meas_angle_deg = angle
      self.eng._nap_coop_a_ego = self.a
      self.eng._nap_gas_pressed = self.gas
      prev = self.buttons
      self.buttons = CruiseButtons.IDLE if button is None else button
      self.eng.process_buttons(
        self.buttons, prev, int(self.t), self.v, "MPH", True, True, True, self.brake, "OFF")
      button = self.buttons if button is not None and button != CruiseButtons.IDLE else None

  def set_mph(self):
    return self.eng.pedal_speed_kph / 1.609344


def test_brake_pauses_and_resumes_below_20mph_behind_confirmed_moving_lead():
  s = Sim(set_mph=45.0, v_mph=35.0)
  set_lead(v_lead=18.0 * MPH, v_rel=2.0, d_rel=12.0, model_prob=0.95)
  s.step(5, brake=True, v_mph=30.0)
  assert s.coop.paused
  assert s.eng.cruiseEnabled and not s.eng.enableLongControl and s.eng.enableJustCC
  assert s.set_mph() == pytest.approx(45.0)
  # Brake down from 35 mph to 15 mph (<= 20 mph) behind confirmed moving lead.
  s.step(50, brake=True, v_mph=15.0)
  s.step(1, brake=False)
  assert not s.eng.enableLongControl  # anti-feathering settle active
  assert s.coop.resume_settle_ms is not None
  s.step(35, brake=False)  # exact 0.35 s settle completion
  assert s.eng.enableLongControl and s.eng.cruiseEnabled
  assert s.set_mph() == pytest.approx(45.0)
  assert s.eng._nap_set_resume_long


def test_brake_from_45mph_down_to_stop_behind_confirmed_lead_resumes_on_pullaway():
  s = Sim(set_mph=55.0, v_mph=45.0)
  set_lead(v_lead=0.0, v_rel=-20.0, d_rel=40.0, model_prob=0.92)
  s.step(5, brake=True, v_mph=45.0)
  assert s.coop.paused
  set_lead(v_lead=0.0, v_rel=0.0, d_rel=4.0, model_prob=0.98)
  s.step(100, brake=True, v_mph=0.0)
  s.step(1, brake=False)
  assert s.coop.lead_hold and not s.eng.enableLongControl
  set_lead(v_lead=1.0, v_rel=1.0, d_rel=4.6, model_prob=0.98)
  s.step(25, brake=False)
  assert s.eng.enableLongControl
  assert s.set_mph() == pytest.approx(55.0)


def test_brake_release_above_20mph_stays_paused_even_behind_confirmed_lead():
  s = Sim(set_mph=60.0, v_mph=40.0)
  set_lead(v_lead=28.0 * MPH, v_rel=1.0, d_rel=18.0, model_prob=0.99)
  s.step(10, brake=True, v_mph=25.0)
  assert s.coop.paused
  s.step(1, brake=False, v_mph=21.0)
  s.step(60, brake=False, v_mph=21.0)
  assert not s.eng.enableLongControl and s.eng.cruiseEnabled
  assert not s.coop.lead_hold and s.coop.resume_settle_ms is None
  assert s.set_mph() == pytest.approx(60.0)


def test_brake_release_below_20mph_without_confirmed_lead_stays_paused():
  s = Sim(set_mph=35.0, v_mph=15.0)
  s.step(20, brake=True, v_mph=0.0)
  assert s.coop.paused
  s.step(60, brake=False, v_mph=0.0)
  assert not s.eng.enableLongControl and s.eng.cruiseEnabled
  assert s.set_mph() == pytest.approx(35.0)


def test_brake_release_sharp_turn_stays_paused_even_behind_lead():
  s = Sim(set_mph=35.0, v_mph=15.0)
  set_lead(v_lead=16.0 * MPH, v_rel=0.5, d_rel=10.0, model_prob=0.95)
  s.step(10, brake=True, v_mph=12.0, angle=60.0)
  assert s.coop.paused
  s.step(50, brake=False, v_mph=12.0, angle=60.0)
  assert not s.eng.enableLongControl and s.eng.cruiseEnabled


def test_hard_brake_cancels_pause():
  s = Sim(set_mph=35.0, v_mph=15.0)
  set_lead(v_lead=18.0 * MPH, v_rel=1.0, d_rel=12.0, model_prob=0.95)
  s.step(5, brake=True)
  assert s.coop.paused
  s.step(5, brake=True, a=-5.0)
  assert not s.coop.paused
  s.step(50, brake=False)
  assert not s.eng.enableLongControl and s.eng.cruiseEnabled


def test_moving_hold_over_20s_cancels_pause():
  s = Sim(set_mph=35.0, v_mph=15.0)
  set_lead(v_lead=18.0 * MPH, v_rel=1.0, d_rel=12.0, model_prob=0.95)
  s.step(5, brake=True)
  s.step(1900, brake=True)
  assert s.coop.paused
  s.step(200, brake=True)
  assert not s.coop.paused
  s.step(50, brake=False)
  assert not s.eng.enableLongControl


def test_hold_at_stop_over_20s_does_not_cancel():
  s = Sim(set_mph=35.0, v_mph=10.0)
  set_lead(v_lead=0.0, v_rel=0.0, d_rel=4.0, model_prob=0.95)
  s.step(3000, brake=True, v_mph=0.0)
  assert s.coop.paused
  s.step(1, brake=False)
  assert s.coop.lead_hold
  set_lead(v_lead=1.0, v_rel=1.0, d_rel=4.6, model_prob=0.95)
  s.step(25, brake=False)
  assert s.eng.enableLongControl


def test_stopped_with_blinker_keeps_set_speed():
  # The old 5 mph blinker launch cap is gone: set speed stays as the driver set it.
  s = Sim(set_mph=35.0, v_mph=15.0)
  set_lead(v_lead=0.0, v_rel=0.0, d_rel=4.0, model_prob=0.95)
  s.step(200, brake=True, v_mph=0.0)
  s.step(10, brake=True, left=True)
  assert s.set_mph() == pytest.approx(35.0)
  s.step(1, brake=False)
  set_lead(v_lead=1.0, v_rel=1.0, d_rel=4.6, model_prob=0.95)
  s.step(25, brake=False)
  assert s.eng.enableLongControl
  assert s.set_mph() == pytest.approx(35.0)


def test_stalk_pull_while_paused_ends_pause():
  s = Sim(set_mph=35.0, v_mph=15.0)
  set_lead(v_lead=18.0 * MPH, v_rel=1.0, d_rel=12.0, model_prob=0.95)
  s.step(5, brake=True)
  s.step(1, brake=True, button=CruiseButtons.MAIN)
  s.step(5, brake=True)
  assert not s.coop.paused
  s.step(50, brake=False)
  assert not s.eng.enableLongControl


def test_stalk_speed_adjust_while_paused():
  s = Sim(set_mph=35.0, v_mph=15.0)
  set_lead(v_lead=18.0 * MPH, v_rel=1.0, d_rel=12.0, model_prob=0.95)
  s.step(5, brake=True)
  s.step(1, brake=True, button=CruiseButtons.DECEL_SET)
  s.step(1, brake=True)
  assert s.set_mph() == pytest.approx(34.0)
  s.step(40, brake=False)
  assert s.eng.enableLongControl and s.set_mph() == pytest.approx(34.0)


def test_stalk_engage_holding_brake_at_stop_arms_launch_behind_lead():
  s = Sim(set_mph=40.0, v_mph=0.0)
  e = s.eng
  e.cruiseEnabled = False
  e.enableLongControl = False
  e.pedal_speed_kph = 0.0
  s.coop.last_set_kph = 40.0 * 1.609344
  set_lead(v_lead=0.0, v_rel=0.0, d_rel=4.0, model_prob=0.95)
  s.step(1, brake=True, button=CruiseButtons.MAIN)
  s.step(5, brake=True)
  s.step(1, brake=True, button=CruiseButtons.MAIN)
  s.step(2, brake=True)
  assert e.cruiseEnabled and not e.enableLongControl
  assert s.coop.paused and s.coop.launch
  assert s.set_mph() == pytest.approx(40.0)
  s.step(1, brake=False)
  assert s.coop.lead_hold
  set_lead(v_lead=1.0, v_rel=1.0, d_rel=4.6, model_prob=0.95)
  s.step(25, brake=False)
  assert e.enableLongControl
  assert s.set_mph() == pytest.approx(40.0)


def test_launch_defaults_to_25mph_without_prior_set():
  s = Sim(v_mph=0.0)
  e = s.eng
  e.cruiseEnabled = False
  e.enableLongControl = False
  s.step(1, brake=True, button=CruiseButtons.MAIN)
  s.step(5, brake=True)
  s.step(1, brake=True, button=CruiseButtons.MAIN)
  s.step(2, brake=True)
  assert s.coop.paused
  assert s.set_mph() == pytest.approx(25.0)


def test_toggle_off_disables_coop(monkeypatch):
  monkeypatch.setattr(cb, "coop_braking_enabled", lambda: False)
  s = Sim(set_mph=35.0, v_mph=15.0)
  set_lead(v_lead=18.0 * MPH, v_rel=1.0, d_rel=12.0, model_prob=0.95)
  s.step(5, brake=True)
  assert not s.coop.paused
  assert not s.eng.enableLongControl and s.eng.cruiseEnabled
  s.step(50, brake=False)
  assert not s.eng.enableLongControl


def test_cancel_during_pause_clears_it():
  s = Sim(set_mph=35.0, v_mph=15.0)
  s.step(5, brake=True)
  s.step(1, brake=True, button=CruiseButtons.CANCEL)
  assert not s.eng.cruiseEnabled
  assert not s.coop.paused


def test_exit_chime_detector():
  det = cb.ExitChimeDetector()
  assert not det.update(SimpleNamespace(genericToggle=False))
  assert det.update(SimpleNamespace(genericToggle=True))
  assert not det.update(SimpleNamespace(genericToggle=True))


def test_param_default_on_and_registered():
  keys = (ROOT / "openpilot/common/nap_params_keys.h").read_text()
  line = next(ln for ln in keys.splitlines() if '"EVCoopBraking"' in ln)
  assert 'BOOL, "1"' in line


def test_ui_toggle_wired():
  for rel in ("openpilot/selfdrive/ui/layouts/settings/driving_mannerisms.py",
              "openpilot/selfdrive/ui/mici/layouts/settings/driving_mannerisms.py"):
    assert "EV_COOP_BRAKING" in (ROOT / rel).read_text()


def test_note_command_and_card_hook():
  cb.note_command(SimpleNamespace(actuators=SimpleNamespace(accel=-0.8), longActive=True))
  assert cb._cmd["accel"] == pytest.approx(-0.8)
  assert "note_command" in (ROOT / "openpilot/selfdrive/car/card.py").read_text()
