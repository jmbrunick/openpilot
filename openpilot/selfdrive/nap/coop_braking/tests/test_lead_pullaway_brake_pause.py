"""Lead pull-away + brake-only pause: gas is a live override, 0.5 s gas-lift float,
brake-only pause, stop-sign brake release, park / red holds unchanged, fast launch."""
from types import SimpleNamespace

import pytest

from opendbc.car.tesla.preap.carcontroller import PreAPLongController
from opendbc.car.tesla.preap.engagement import PreAPEngagement
from opendbc.car.tesla.preap.nap_conf import PEDAL_MAX_VALUES
from opendbc.car.tesla.preap.pedal_feedback import PedalFeedback
from opendbc.car.tesla.preap.teslacan import TeslaCANPreAP
from opendbc.car.tesla.preap.tests.test_pedal_authority import _activate_longitudinal, _decode_pedal_command
from opendbc.car.tesla.values import CruiseButtons
from openpilot.selfdrive.car.tesla.preap_blinker_lat_pause import install_blinker_lat_pause
from openpilot.selfdrive.controls.lib import stop_gap as sg
from openpilot.selfdrive.nap.coop_braking import coop_braking as cb
from openpilot.selfdrive.nap.coop_braking.tests.test_coop_braking import Sim
from openpilot.selfdrive.nap.coop_braking.tests.test_coop_braking_lead_hold import (
  LeadSim, clear_lead, lat_only, set_lead)
from openpilot.selfdrive.nap.coop_braking.tests.test_coop_braking_red_light import light, stopped_coop_pause


@pytest.fixture(autouse=True)
def _install(monkeypatch):
  install_blinker_lat_pause()
  cb.install_coop_braking()
  cb.install_gas_override_hooks()
  monkeypatch.setattr(cb, "coop_braking_enabled", lambda: True)
  clear_lead()
  cb._stopmap.update(seen=False, active=False, dist=-1.0, t=0.0)
  cb._stoplight.update(seen=False, enabled=False, gated=False, red=False, green=False, t=0.0)
  yield
  clear_lead()
  cb.uninstall_gas_override_hooks()


def controller_env(monkeypatch):
  zero = SimpleNamespace(get=lambda _v: 0.0, update=lambda *_a, **_k: None)
  conf = SimpleNamespace(use_pedal=True, pedal_factor=1.0, di_to_pedal=lambda d: d,
                         get_pedal_profile_values=lambda: PEDAL_MAX_VALUES, one_pedal_long=True)
  for mod in ("opendbc.car.tesla.preap.carcontroller", "opendbc.car.tesla.preap.virtual_das"):
    monkeypatch.setattr(mod + ".nap_conf", conf)
    monkeypatch.setattr(mod + ".get_zero_torque", lambda: zero)
  fb = PedalFeedback()
  fb.update({"INTERCEPTOR_GAS": 0.0, "INTERCEPTOR_GAS2": 0.0, "STATE": 0, "IDX": 1}, 0)
  eng = PreAPEngagement(double_pull_enabled=True, double_pull_window_ms=750)
  cs = SimpleNamespace(cruiseEnabled=False, enableLongControl=False, enableJustCC=False, engagement=eng,
                       real_brake_pressed=False, out=SimpleNamespace(vEgo=10.0, aEgo=0.0, gasPressed=False,
                                                                     driverBrakeApplied=False),
                       pedal_interceptor_value=0.0, cruise_buttons=0, prev_cruise_buttons=0, pedal=fb,
                       pedal_timeout=fb.timeout, pccEvent=None, preap_cc_cancel_needed=False)
  cc = SimpleNamespace(actuators=SimpleNamespace(accel=0.8), longActive=False, orientationNED=[])
  c = PreAPLongController()
  _activate_longitudinal(cc, cs)
  return c, cc, cs, TeslaCANPreAP({})


class Driver:
  """Steps the pedal controller at 100 Hz with a simulated clock."""

  def __init__(self, c, cc, cs, can):
    self.c, self.cc, self.cs, self.can = c, cc, cs, can
    self.frame = 0
    self.t = 100.0
    self.last = []

  def step(self, n=1, *, gas=None, brake=None):
    for _ in range(n):
      self.frame += 1
      self.t += 0.01
      if gas is not None:
        self.cs.out.gasPressed = gas
        self.cs.engagement.maybe_one_pedal_gas_kick(gas, True)
        self.cs.enableLongControl = self.cs.engagement.enableLongControl
      if brake is not None:
        self.cs.real_brake_pressed = brake
        self.cs.out.driverBrakeApplied = brake
      self.cc.longActive = (not self.cs.out.gasPressed) and bool(self.cs.enableLongControl)
      out = self.c.update(self.cc, self.cs, frame=self.frame, tesla_can=self.can, can_bus_party=0,
                          now_nanos=int(self.t * 1e9))
      if out:
        self.last = out
    return self.last


# --- 1. gas tap / press never latches a pause ---------------------------------
def test_gas_blip_does_not_pause_long():
  s = Sim(set_mph=40.0, v_mph=20.0)
  s.step(20)
  assert not s.eng.maybe_one_pedal_gas_kick(False, True)
  s.eng.maybe_one_pedal_gas_kick(True, True)  # gas tap
  s.eng.maybe_one_pedal_gas_kick(False, True)  # lift
  assert s.eng.enableLongControl and not s.eng._one_pedal_pause_latched
  s.step(50)
  assert s.eng.enableLongControl and s.eng.cruiseEnabled


def test_gas_press_is_live_override_only(monkeypatch):
  d = Driver(*controller_env(monkeypatch))
  d.step(10)
  d.step(30, gas=True)
  assert d.cs.engagement.enableLongControl  # long stays armed while the driver is on the gas
  assert not d.cs.engagement._one_pedal_pause_latched
  d.step(60, gas=False)
  assert d.cs.engagement.enableLongControl and not d.cs.engagement._one_pedal_pause_latched


# --- 2. 0.5 s coast float after gas lift --------------------------------------
def _pedal(d):
  """(enabled, command) of the last pedal command the controller sent."""
  cmds = [_decode_pedal_command(m) for m in d.last]
  assert cmds, "no pedal command sent"
  return cmds[-1].enabled, cmds[-1].command


def _coasting(d):
  enabled, cmd = _pedal(d)
  return enabled and abs(cmd) < 0.2  # pedal held at zero torque (coast, 0 accel)


def test_gas_lift_floats_half_second_then_resumes(monkeypatch):
  d = Driver(*controller_env(monkeypatch))
  d.step(30)
  assert _pedal(d)[1] > 1.0  # openpilot on the throttle before the driver takes over
  d.step(50, gas=True)
  assert d.cs.engagement.enableLongControl and not d.cs.engagement._one_pedal_pause_latched
  d.step(1, gas=False)
  assert d.c._nap_floating
  for _ in range(4):
    d.step(10)  # 0.1 .. 0.4 s after lift: coast float, openpilot does not push
    assert d.c._nap_floating
    assert _coasting(d), _pedal(d)
  assert d.cc.actuators.accel == pytest.approx(0.8)  # caller's command is not mutated
  d.step(12)  # ~0.52 s after lift: float over
  assert not d.c._nap_floating
  d.step(40)  # openpilot's throttle takes back over, no SET needed
  assert not d.c._nap_floating
  assert d.cs.engagement.enableLongControl and not d.cs.engagement._one_pedal_pause_latched
  enabled, cmd = _pedal(d)
  assert enabled and cmd > 1.0, (enabled, cmd)


def test_gas_lift_then_brake_within_float_pauses_and_brake_lift_resumes_right_away(monkeypatch):
  d = Driver(*controller_env(monkeypatch))
  d.step(30)
  d.step(50, gas=True)
  d.step(1, gas=False)
  d.step(20)  # 0.2 s into the float
  assert d.c._nap_floating and _coasting(d)

  # brake press within the 0.5 s float: ends the float, normal brake-only pause
  s = LeadSim(set_mph=40.0, v_mph=20.0)
  s.step(20, slowing=True)
  s.step(30, brake=True, v_mph=10.0)
  assert s.coop.paused and lat_only(s)
  d.cs.real_brake_pressed = True
  d.cs.out.driverBrakeApplied = True
  d.cs.enableLongControl = d.cs.engagement.enableLongControl = False
  d.step(30)
  assert not d.c._nap_floating
  assert not _pedal(d)[0]  # pedal released while paused on the brake

  # brake release, clear ahead: resumes right away, no extra 0.5 s float
  s.step(1, brake=False)
  assert s.eng.enableLongControl and not s.coop.lead_hold
  d.cs.real_brake_pressed = False
  d.cs.out.driverBrakeApplied = False
  d.cs.enableLongControl = d.cs.engagement.enableLongControl = True
  d.cs.engagement._nap_brake_resume = True  # co-op sets this on every brake / lead resume
  d.step(5)
  assert not d.c._nap_floating
  enabled, cmd = _pedal(d)
  assert enabled and cmd > 0.5, (enabled, cmd)  # throttle back within 0.05 s of brake lift
  d.step(20)
  assert not d.c._nap_floating
  assert _pedal(d)[1] > 1.0


def test_brake_after_float_ended_still_pauses_and_resumes_right_away(monkeypatch):
  d = Driver(*controller_env(monkeypatch))
  d.step(30)
  d.step(50, gas=True)
  d.step(1, gas=False)
  d.step(60)  # float is over, openpilot back on the throttle
  assert not d.c._nap_floating
  d.cs.real_brake_pressed = True
  d.cs.out.driverBrakeApplied = True
  d.cs.enableLongControl = d.cs.engagement.enableLongControl = False
  d.step(30)
  assert not d.c._nap_floating and not _pedal(d)[0]
  d.cs.real_brake_pressed = False
  d.cs.out.driverBrakeApplied = False
  d.cs.enableLongControl = d.cs.engagement.enableLongControl = True
  d.cs.engagement._nap_brake_resume = True
  d.step(5)
  assert not d.c._nap_floating
  enabled, cmd = _pedal(d)
  assert enabled and cmd > 0.5, (enabled, cmd)


# --- 3. brake-only pause: brake lift with / without a stopped lead --------------
def _stop_behind(lead=None):
  s = LeadSim(set_mph=40.0, v_mph=25.0)
  if lead is not None:
    set_lead(**lead)
  s.step(20, slowing=True)
  s.step(150, brake=True, v_mph=0.0)
  s.step(1, brake=False)
  return s


def test_brake_lift_with_stopped_lead_stays_held():
  s = _stop_behind({"v_lead_mph": 0.0, "v_rel_mph": 0.0, "d": 6.0})
  assert s.coop.lead_hold and lat_only(s)
  s.step(300)
  assert s.coop.lead_hold and lat_only(s)


def test_brake_lift_when_clear_resumes():
  s = _stop_behind(None)
  assert not s.coop.lead_hold and s.eng.enableLongControl


def test_brake_lift_lead_hold_ends_when_lead_moves():
  s = _stop_behind({"v_lead_mph": 0.0, "v_rel_mph": 0.0, "d": 6.0})
  assert s.coop.lead_hold
  set_lead(v_lead_mph=3.0, v_rel_mph=3.0, d=6.0)
  s.step(25)
  assert not s.coop.lead_hold and s.eng.enableLongControl


# --- 4. stop sign uses brake release / lead move; park SET-only; red green-gated
def test_stop_sign_brake_lift_clear_goes():
  s = stopped_coop_pause()
  cb._stopmap.update(seen=True, active=True, dist=8.0, t=__import__("time").monotonic())
  s.step(1, brake=False)
  assert s.eng.enableLongControl and not s.coop.sign_hold


def test_stop_sign_brake_lift_behind_stopped_lead_holds_until_lead_moves():
  import time
  s = LeadSim(set_mph=35.0, v_mph=15.0)
  set_lead(v_lead_mph=0.0, v_rel_mph=0.0, d=6.0)
  s.step(20, slowing=True)
  s.step(200, brake=True, v_mph=0.0)
  cb._stopmap.update(seen=True, active=True, dist=8.0, t=time.monotonic())
  s.step(1, brake=False)
  assert lat_only(s)
  set_lead(v_lead_mph=4.0, v_rel_mph=4.0, d=6.2)
  s.step(30)
  assert s.eng.enableLongControl


def test_park_hold_stays_set_only():
  s = stopped_coop_pause()
  cb._map.update(seen=True, alive=True, valid=True, db=True, lat=45.0, lon=-95.0, highway="service",
                 way=5, dist=1.0, ring=False)
  try:
    s.step(1, brake=False)
    assert s.coop.park_hold and lat_only(s)
    s.step(300)
    assert s.coop.park_hold and lat_only(s)
    s.step(1, button=CruiseButtons.MAIN)
    s.step(3)
    assert not s.coop.park_hold
  finally:
    cb._map.update(seen=False)


def test_red_hold_stays_green_gated():
  s = stopped_coop_pause()
  light(red=True)
  s.step(1, brake=False)
  assert s.coop.red_hold and lat_only(s)
  s.step(300)
  assert s.coop.red_hold and lat_only(s)
  light(green=True)
  s.step(2)
  assert s.eng.enableLongControl


# --- 5. fast lead pull-away ---------------------------------------------------
def test_launch_settle_short_and_speed_target():
  assert 0.15 <= sg.LAUNCH_SETTLE_S <= 0.2
  assert sg.LAUNCH_GAP_OPEN_SPEED_FRAC == 1.0  # unified time-gap follow: no 0.875x launch handicap
  lg = sg.LaunchGap()
  started = None
  for k in range(40):
    vl = 0.0 if k < 5 else 1.0
    lg.update(dt=0.05, enabled=True, gap=6.0, v_ego=0.0, v_lead=vl, a_lead=0.5, stop_w=0.0,
              stop_distance_m=6.0, v_limit=15.0)
    if vl > 0 and started is None:
      started = k
    if lg.active:
      assert (k - started) * 0.05 <= 0.2 + 1e-6
      break
  assert lg.active
  # below the follow setpoint, from a stop: positive accel toward ~0.875x lead speed
  a = sg.launch_accel(6.0, 0.0, 4.0, 0.5, 6.5)
  assert a > 0.5


def test_brake_resume_skips_engage_ramp(monkeypatch):
  c, cc, cs, can = controller_env(monkeypatch)
  d = Driver(c, cc, cs, can)
  d.step(10)
  cs.engagement._nap_brake_resume = True
  d.step(1)
  assert c.gas_long_handoff_pending or c.preap_long_engage_frame <= d.frame - 50
