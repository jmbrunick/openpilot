"""Co-op braking (nap/coop_braking) on the real Pre-AP engagement + card patches."""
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
  yield
  # These hooks are process-global; undo them so later suites (one-pedal,
  # gas-lift handoff) still see the stock opendbc methods.
  cb.uninstall_gas_override_hooks()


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
    e._nap_left_blinker = False
    e._nap_right_blinker = False
    e._nap_meas_angle_deg = 0.0

  @property
  def coop(self):
    return cb._coop_for(self.eng)

  def step(self, n=1, *, brake=None, button=None, v_mph=None, a=None, slowing=False,
           left=None, right=None, angle=None):
    for _ in range(n):
      self.t += DT_MS
      if brake is not None:
        self.brake = brake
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
      self.coop.note_slowing(self.t, long_on=bool(self.eng.enableLongControl), brake=self.brake,
                             gas=False, accel_cmd=-1.0 if slowing else 0.2,
                             regen_active=False)
      prev = self.buttons
      self.buttons = CruiseButtons.IDLE if button is None else button
      self.eng.process_buttons(
        self.buttons, prev, int(self.t), self.v, "MPH", True, True, True, self.brake, "OFF")
      button = self.buttons if button is not None and button != CruiseButtons.IDLE else None

  def set_mph(self):
    return self.eng.pedal_speed_kph / 1.609344


def _slowing_then_brake(sim, **kw):
  sim.step(20, slowing=True)
  sim.step(5, brake=True, **kw)


def test_brake_in_window_pauses_keeps_lat_and_set_speed_resumes_moving():
  s = Sim()
  _slowing_then_brake(s)
  assert s.coop.paused
  assert s.eng.cruiseEnabled and not s.eng.enableLongControl and s.eng.enableJustCC
  assert s.set_mph() == pytest.approx(60.0)
  s.step(200, brake=True)
  assert s.coop.paused and not s.eng.enableLongControl
  s.step(1, brake=False)
  assert not s.coop.paused
  assert s.eng.enableLongControl and s.eng.cruiseEnabled
  assert s.set_mph() == pytest.approx(60.0)
  assert s.eng._nap_set_resume_long  # quiet resume at the held MAX


def test_resume_from_stop_restores_set_speed():
  s = Sim(set_mph=35.0, v_mph=20.0)
  s.step(20, slowing=True)
  s.step(300, brake=True, v_mph=0.0)
  assert s.coop.paused
  s.step(1, brake=False)
  assert s.eng.enableLongControl
  assert s.set_mph() == pytest.approx(35.0)


def test_regen_active_opens_window():
  s = Sim()
  for _ in range(5):
    s.t += DT_MS
    s.coop.note_slowing(s.t, long_on=True, brake=False, gas=False, accel_cmd=0.0, regen_active=True)
  s.step(3, brake=True)
  assert s.coop.paused


def test_brake_outside_window_is_normal_pause():
  s = Sim(set_mph=60.0, v_mph=60.0)
  s.step(20, slowing=False)
  s.step(5, brake=True)
  assert not s.coop.paused
  assert not s.eng.enableLongControl and s.eng.cruiseEnabled
  s.step(1, brake=False)
  s.step(50, brake=False)
  assert not s.eng.enableLongControl  # stays paused until a stalk SET


def test_window_expires_after_1_5s():
  s = Sim()
  s.step(20, slowing=True)
  s.step(160, slowing=False)
  s.step(3, brake=True)
  assert not s.coop.paused


def test_hard_brake_cancels_pause():
  s = Sim()
  _slowing_then_brake(s)
  assert s.coop.paused
  s.step(5, brake=True, a=-5.0)
  assert not s.coop.paused
  s.step(1, brake=False)
  s.step(20, brake=False)
  assert not s.eng.enableLongControl and s.eng.cruiseEnabled


def test_moving_hold_over_20s_cancels_pause():
  s = Sim(v_mph=40.0)
  _slowing_then_brake(s)
  s.step(1900, brake=True)
  assert s.coop.paused
  s.step(200, brake=True)
  assert not s.coop.paused
  s.step(5, brake=False)
  assert not s.eng.enableLongControl


def test_hold_at_stop_over_20s_does_not_cancel():
  s = Sim(v_mph=10.0)
  s.step(20, slowing=True)
  s.step(3000, brake=True, v_mph=0.0)
  assert s.coop.paused
  s.step(1, brake=False)
  assert s.eng.enableLongControl


@pytest.mark.parametrize("kind", ["blinker", "wheel", "speed_drop"])
def test_exit_like_liftoff_drops_to_steering_only_with_chime(kind):
  s = Sim(set_mph=67.0, v_mph=60.0)
  s.step(20, slowing=True)
  if kind == "blinker":
    s.step(5, brake=True, right=True)
    s.step(100, brake=True, right=False, v_mph=45.0)
  elif kind == "wheel":
    s.step(5, brake=True)
    s.step(100, brake=True, angle=60.0, v_mph=45.0)
  else:
    s.step(5, brake=True)
    s.step(100, brake=True, v_mph=40.0)
  assert s.coop.paused
  s.step(1, brake=False)
  assert not s.coop.paused
  assert s.eng.cruiseEnabled and not s.eng.enableLongControl
  assert getattr(s.coop, "exit_chime_until_mono", None) is not None
  assert cb.now_publish_ms(s.coop)
  det = cb.ExitChimeDetector()
  assert not det.update(SimpleNamespace(genericToggle=False))
  assert det.update(SimpleNamespace(genericToggle=True))
  assert not det.update(SimpleNamespace(genericToggle=True))


def test_moving_liftoff_without_turn_resumes():
  s = Sim(set_mph=60.0, v_mph=55.0)
  _slowing_then_brake(s)
  s.step(100, brake=True, v_mph=50.0)
  s.step(1, brake=False)
  assert s.eng.enableLongControl
  assert not cb.now_publish_ms(s.coop)


def test_stopped_with_blinker_drops_set_speed_to_5mph():
  s = Sim(set_mph=35.0, v_mph=15.0)
  s.step(20, slowing=True)
  s.step(200, brake=True, v_mph=0.0)
  s.step(10, brake=True, left=True)
  assert s.set_mph() == pytest.approx(5.0)
  s.step(1, brake=False)
  assert s.eng.enableLongControl
  assert s.set_mph() == pytest.approx(5.0)


def test_stalk_pull_while_paused_ends_pause():
  s = Sim()
  _slowing_then_brake(s)
  s.step(1, brake=True, button=CruiseButtons.MAIN)
  s.step(5, brake=True)
  assert not s.coop.paused
  s.step(1, brake=False)
  s.step(20, brake=False)
  assert not s.eng.enableLongControl


def test_stalk_speed_adjust_while_paused():
  s = Sim()
  _slowing_then_brake(s)
  s.step(1, brake=True, button=CruiseButtons.DECEL_SET)
  s.step(1, brake=True)
  assert s.set_mph() == pytest.approx(59.0)
  s.step(1, brake=False)
  assert s.eng.enableLongControl and s.set_mph() == pytest.approx(59.0)


def test_stalk_engage_holding_brake_at_stop_arms_launch():
  s = Sim(set_mph=40.0, v_mph=0.0)
  # session off, stopped, brake held: first pull then second pull
  e = s.eng
  e.cruiseEnabled = False
  e.enableLongControl = False
  e.pedal_speed_kph = 0.0
  s.coop.last_set_kph = 40.0 * 1.609344
  s.step(1, brake=True, button=CruiseButtons.MAIN)
  s.step(5, brake=True)
  s.step(1, brake=True, button=CruiseButtons.MAIN)
  s.step(2, brake=True)
  assert e.cruiseEnabled and not e.enableLongControl
  assert s.coop.paused and s.coop.launch
  assert s.set_mph() == pytest.approx(40.0)
  s.step(1, brake=False)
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
  s = Sim()
  _slowing_then_brake(s)
  assert not s.coop.paused
  assert not s.eng.enableLongControl and s.eng.cruiseEnabled
  s.step(1, brake=False)
  s.step(20, brake=False)
  assert not s.eng.enableLongControl


def test_cancel_during_pause_clears_it():
  s = Sim()
  _slowing_then_brake(s)
  s.step(1, brake=True, button=CruiseButtons.CANCEL)
  assert not s.eng.cruiseEnabled
  assert not s.coop.paused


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
