"""Restored gas-pedal pause, gas-then-brake lead resume, and decel-seeded brake resume."""
from types import SimpleNamespace

import pytest

from opendbc.car.tesla.preap.carcontroller import (
  ENGAGE_GRACE_FRAMES,
  PedalCommandAction,
  PreAPLongController,
)
from opendbc.car.tesla.preap.engagement import PreAPEngagement
from opendbc.car.tesla.values import CruiseButtons
from openpilot.selfdrive.car.tesla.preap_blinker_lat_pause import install_blinker_lat_pause
from openpilot.selfdrive.nap.coop_braking import coop_braking as cb
from openpilot.selfdrive.nap.coop_braking.tests.test_coop_braking import MPH, Sim, _install, set_lead  # noqa: F401


def _fake_cs(eng, *, gas=False, brake=False, v_ego=10.0, a_ego=0.0, di=0.0):
  return SimpleNamespace(
    engagement=eng,
    cruiseEnabled=eng.cruiseEnabled,
    enableLongControl=eng.enableLongControl,
    enableJustCC=eng.enableJustCC,
    pedal_speed_kph=eng.pedal_speed_kph,
    longCtrlEvent=eng.longCtrlEvent,
    real_brake_pressed=brake,
    pedal_interceptor_value=di,
    pedal=SimpleNamespace(torque_level=0.0, state=0, interceptor_value=di),
    cruise_buttons=CruiseButtons.IDLE,
    prev_cruise_buttons=CruiseButtons.IDLE,
    pedal_command_counter=0,
    out=SimpleNamespace(gasPressed=gas, driverBrakeApplied=brake, vEgo=v_ego, aEgo=a_ego),
  )


def _fake_cc(accel=0.0, long_active=True):
  return SimpleNamespace(
    longActive=long_active,
    actuators=SimpleNamespace(accel=accel),
    orientationNED=[0.0, 0.0, 0.0],
  )


def _fake_can():
  return SimpleNamespace(create_pedal_command=lambda cmd, enable=0: (0x551, bytearray(6), 0))


def test_gas_press_at_any_speed_pauses_long_and_lift_does_not_resume():
  # Dec 27 3:50 PM: pressing gas at 42.5 mph pauses long; lifting gas stays paused (no +0.84 m/s^2 jump).
  s = Sim(set_mph=45.0, v_mph=42.5)
  # One frame with foot off so One-Pedal Long sees long-at-rest.
  assert not s.eng.maybe_one_pedal_gas_kick(False, True)
  assert s.eng.enableLongControl
  # Driver presses gas -> pauses long, keeps lat and set speed.
  assert s.eng.maybe_one_pedal_gas_kick(True, True)
  assert s.eng.cruiseEnabled and not s.eng.enableLongControl and s.eng.enableJustCC
  assert s.eng._one_pedal_pause_latched
  assert s.eng._nap_held_max_kph == pytest.approx(45.0 * 1.609344)
  # Driver lifts off gas -> stays paused (no auto-resume, no 0.5 s coast).
  assert not s.eng.maybe_one_pedal_gas_kick(False, True)
  s.step(60, gas=False, brake=False, v_mph=41.2)
  assert not s.eng.enableLongControl and s.eng.cruiseEnabled
  assert s.eng._one_pedal_pause_latched
  # Stalk pull resumes long cleanly.
  s.step(1, button=CruiseButtons.MAIN, v_mph=40.0)
  assert s.eng.enableLongControl and not s.eng._one_pedal_pause_latched


def test_stalk_pull_while_holding_gas_arms_and_engages_on_lift():
  s = Sim(set_mph=45.0, v_mph=40.0)
  s.eng.enableLongControl = False
  s.eng.enableJustCC = True
  s.eng._one_pedal_pause_latched = True
  s.eng._nap_long_resume_pending = True
  # Pull stalk while holding gas: arms long without immediately re-latching pause.
  s.step(1, gas=True, button=CruiseButtons.MAIN, v_mph=40.0)
  assert s.eng.enableLongControl
  assert not s.eng.maybe_one_pedal_gas_kick(True, True)
  assert s.eng.enableLongControl and not s.eng._one_pedal_pause_latched
  # Lift off gas: stays engaged!
  assert not s.eng.maybe_one_pedal_gas_kick(False, True)
  assert s.eng.enableLongControl and not s.eng._one_pedal_pause_latched


def test_gas_then_brake_below_20mph_behind_confirmed_lead_arms_and_resumes():
  # Justin eases down on gas (gas-pause), then uses brake to finish stopping behind a confirmed car.
  s = Sim(set_mph=45.0, v_mph=35.0)
  assert not s.eng.maybe_one_pedal_gas_kick(False, True)
  # Gas press pauses long.
  assert s.eng.maybe_one_pedal_gas_kick(True, True)
  assert not s.eng.enableLongControl and s.eng._one_pedal_pause_latched
  s.step(10, gas=True, v_mph=30.0)
  # Lift gas, coasting down in Tesla regen.
  assert not s.eng.maybe_one_pedal_gas_kick(False, True)
  s.step(20, gas=False, v_mph=22.0)
  assert not s.eng.enableLongControl
  # Now press brake behind a confirmed car down to a stop.
  set_lead(v_lead=0.0, v_rel=-5.0, d_rel=12.0, model_prob=0.96)
  s.step(5, gas=False, brake=True, v_mph=18.0)
  assert s.coop.paused
  set_lead(v_lead=0.0, v_rel=0.0, d_rel=3.5, model_prob=0.98)
  s.step(40, gas=False, brake=True, v_mph=0.0)
  # Release brake -> arms lead_hold!
  s.step(1, gas=False, brake=False, v_mph=0.0)
  assert s.coop.lead_hold and not s.eng.enableLongControl
  # Lead pulls away -> resumes smoothly (and clears prior gas-pause latch)!
  set_lead(v_lead=1.2, v_rel=1.2, d_rel=4.2, model_prob=0.98)
  s.step(25, gas=False, brake=False, v_mph=0.0)
  assert s.eng.enableLongControl and not s.eng._one_pedal_pause_latched
  assert s.set_mph() == pytest.approx(45.0)


def test_gas_then_brake_below_20mph_without_confirmed_lead_stays_paused():
  s = Sim(set_mph=45.0, v_mph=35.0)
  assert not s.eng.maybe_one_pedal_gas_kick(False, True)
  assert s.eng.maybe_one_pedal_gas_kick(True, True)
  s.step(10, gas=True, v_mph=30.0)
  assert not s.eng.maybe_one_pedal_gas_kick(False, True)
  s.step(20, gas=False, brake=True, v_mph=10.0)
  s.step(50, gas=False, brake=False, v_mph=0.0)
  assert not s.eng.enableLongControl and s.eng.cruiseEnabled


def test_brake_resume_skips_engage_ramp_and_preserves_planner_decel(monkeypatch):
  install_blinker_lat_pause()
  cb.install_coop_braking()
  ctrl = PreAPLongController()
  eng = PreAPEngagement(double_pull_enabled=True, double_pull_window_ms=400)
  eng.cruiseEnabled = True
  eng.enableLongControl = True
  eng.enableJustCC = False
  eng.pedal_speed_kph = 50.0
  eng._nap_brake_resume = True

  # Force PedalAuthority to return ACQUIRE on the 50 Hz frame.
  monkeypatch.setattr(ctrl.pedal_authority, "update", lambda req, ped: PedalCommandAction.ACQUIRE)
  captured = {}
  orig_reset = ctrl.vdas.reset

  def spy_reset(measured_accel=0.0, commanded_accel=0.0, pedal_di_init=0.0, preserve_grade=False):
    captured["commanded_accel"] = commanded_accel
    captured["pedal_di_init"] = pedal_di_init
    return orig_reset(measured_accel=measured_accel, commanded_accel=commanded_accel,
                      pedal_di_init=pedal_di_init, preserve_grade=preserve_grade)

  monkeypatch.setattr(ctrl.vdas, "reset", spy_reset)

  # Planner wants deceleration (-1.2 m/s^2) while car is already decelerating (-1.5 m/s^2),
  # foot off pedal (di=0.0). Resume must NOT jump commanded_accel up to 0.0 or DI up to coast!
  cs = _fake_cs(eng, gas=False, brake=False, v_ego=6.0, a_ego=-1.5, di=0.0)
  cc = _fake_cc(accel=-1.2, long_active=True)
  ctrl.update(cc, cs, frame=100, tesla_can=_fake_can(), can_bus_party=0, now_nanos=1_000_000_000)

  assert ctrl.preap_long_engage_frame == 100 - ENGAGE_GRACE_FRAMES  # skipped 0.5 s coast ramp
  assert captured["commanded_accel"] == pytest.approx(-1.2)
  assert captured["pedal_di_init"] == pytest.approx(0.0)
  assert not eng._nap_brake_resume
