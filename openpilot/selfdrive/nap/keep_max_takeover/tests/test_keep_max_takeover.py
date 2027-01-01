"""Driver wheel takeover keeps MAX for the next stalk resume; faults clear it."""

import pytest

from opendbc.car import Bus
from opendbc.car.car_helpers import interfaces
from opendbc.car.tesla import carstate as tesla_carstate
from opendbc.car.tesla.preap import carstate as preap_carstate
from opendbc.car.tesla.preap.engagement import PreAPEngagement
from opendbc.car.tesla.preap.nap_conf import nap_conf
from opendbc.car.tesla.values import CruiseButtons
from openpilot.common.constants import CV
from openpilot.selfdrive.car.card import Car
from openpilot.selfdrive.car.tesla.preap_blinker_lat_pause import install_blinker_lat_pause
from openpilot.selfdrive.nap.coop_braking import coop_braking as cb
from openpilot.selfdrive.nap.keep_max_takeover import keep_max_takeover as km


@pytest.fixture
def sim(monkeypatch):
  install_blinker_lat_pause()
  cb.install_coop_braking()
  monkeypatch.setattr(cb, "coop_braking_enabled", lambda: True)
  monkeypatch.setattr(type(nap_conf), "use_pedal", property(lambda self: True))
  monkeypatch.setattr(type(nap_conf), "one_pedal_long", property(lambda self: True))
  monkeypatch.setattr(type(nap_conf), "pedal_factor", property(lambda self: 1.0))

  for obj, names in (
    (tesla_carstate, ("update_preap",)),
    (PreAPEngagement, ("handle_steering_disengage", "process_buttons")),
    (Car, ("_update_preap_map_cruise",)),
  ):
    for name in names:
      monkeypatch.setattr(obj, name, getattr(obj, name))
  monkeypatch.setattr(km, "_installed", False)
  km.install_keep_max_takeover()

  C = interfaces["TESLA_MODEL_S_PREAP"]
  CP = C.get_params("TESLA_MODEL_S_PREAP", {i: {} for i in range(8)}, [], alpha_long=False, is_release=False, docs=False)
  ci = C(CP)

  class Sim:
    def __init__(self):
      self.ci = ci
      self.cs = ci.CS
      self.e = ci.CS.engagement
      self.t = 100000
      self.mph = 55.0
      self.ch = ci.can_parsers[Bus.chassis]
      self.pt = ci.can_parsers[Bus.pt]
      for parser in ci.can_parsers.values():
        if parser is not None:
          parser.can_invalid_cnt = 0
      self.e.lat_yield.full_control = lambda: True
      self.ch.vl["DI_torque2"]["DI_gear"] = 4
      self.ret = None
      self.epas_stale = False

    def step(self, n=1, button=CruiseButtons.IDLE):
      for i in range(n):
        self.t += 10
        self.ch.vl["ESP_B"]["ESP_vehicleSpeed"] = self.mph * CV.MPH_TO_KPH
        self.ch.vl["DI_state"]["DI_digitalSpeed"] = round(self.mph)
        self.ch.vl["STW_ACTN_RQ"]["SpdCtrlLvr_Stat"] = button if i == 0 else CruiseButtons.IDLE
        self.ch._last_update_nanos = self.t * 1_000_000
        st = self.ch.message_states[880]
        st.timestamps.clear()
        st.timestamps.append((self.t - (60000 if self.epas_stale else 0)) * 1_000_000)
        for v in self.ch.vl_all["EPAS_sysStatus"].values():
          v.clear()
        self.ret = tesla_carstate.update_preap(self.cs, ci.can_parsers)
      return self.ret

    def pull(self):
      self.flags = None
      self.step(button=CruiseButtons.MAIN)
      self.flags = self.consume()
      first = self.ret
      self.step()
      return first

    def set_max(self, mph):
      self.e.pedal_speed_kph = mph * CV.MPH_TO_KPH
      self.e._nap_held_max_kph = mph * CV.MPH_TO_KPH

    def takeover(self):
      ep = self.ch.vl["EPAS_sysStatus"]
      ep["EPAS_handsOnLevel"] = 3
      ep["EPAS_torsionBarTorque"] = 3.5
      self.step()

    def release_wheel(self):
      ep = self.ch.vl["EPAS_sysStatus"]
      ep["EPAS_handsOnLevel"] = 0
      ep["EPAS_torsionBarTorque"] = 0.0
      self.step()

    def consume(self):
      flags = (bool(getattr(self.e, "_nap_set_resume_long", False)), bool(getattr(self.e, "_nap_set_take_speed_now", False)))
      m = getattr(self.e, "_ev_takeover_max", None)
      if m is not None:
        m.restore_pending = None
        m.restore_map = None
      self.e._nap_set_resume_long = False
      self.e._nap_set_take_speed_now = False
      return flags

    def mph_set(self):
      return self.e.pedal_speed_kph / CV.MPH_TO_KPH

  s = Sim()
  monkeypatch.setattr(preap_carstate, "_current_time_millis", lambda: s.t)
  s.step()
  s.pull()
  assert s.e.enableLongControl
  s.set_max(60.0)
  s.step(50)
  s.consume()
  yield s
  cb.uninstall_brake_resume_hook()


def test_hard_takeover_keeps_max_for_next_stalk_pull(sim):
  sim.takeover()
  assert not sim.e.cruiseEnabled and not sim.e.enableLongControl
  sim.release_wheel()
  sim.mph = 35.0
  sim.step(100)
  # Releasing the wheel never re-engages.
  assert not sim.e.cruiseEnabled and not sim.e.enableLongControl
  ret = sim.pull()
  assert sim.e.cruiseEnabled and sim.e.enableLongControl
  assert ret.cruiseState.speed / CV.MPH_TO_MS == pytest.approx(60.0, abs=0.01)
  assert sim.mph_set() == pytest.approx(60.0)
  assert sim.flags == (True, False)


def test_quick_second_pull_after_resume_still_sets_current_speed(sim):
  sim.takeover()
  sim.release_wheel()
  sim.mph = 35.0
  sim.step(50)
  sim.pull()
  sim.consume()
  sim.pull()
  assert sim.flags == (False, True)


def test_takeover_during_brake_pause_keeps_paused_max(sim):
  sim.ch.vl["DI_torque2"]["DI_brakePedal"] = 1
  sim.step(5)
  assert sim.e.cruiseEnabled and not sim.e.enableLongControl
  sim.takeover()
  sim.release_wheel()
  sim.ch.vl["DI_torque2"]["DI_brakePedal"] = 0
  sim.step(60)
  assert not sim.e.cruiseEnabled
  sim.pull()
  assert sim.e.enableLongControl
  assert sim.mph_set() == pytest.approx(60.0)


FAULTS = {
  "epas": ("EPAS_sysStatus", "EPAS_eacStatus", 3),
  "epas_reject": ("EPAS_sysStatus", "EPAS_eacErrorCode", 6),
  "torque": ("EPAS_sysStatus", "EPAS_torsionBarTorque", -20.5),
  "cruise": ("DI_state", "DI_cruiseState", 5),
  "door": ("GTW_carState", "DOOR_STATE_FL", 1),
  "reverse": ("DI_torque2", "DI_gear", 2),
  "can": None,
  "pedal": None,
}


def _apply_fault(sim, name, on):
  if name == "can":
    sim.epas_stale = on
  elif name == "pedal":
    if on:
      sim.e.pedal_unavailable = True
    else:
      sim.e.pedal_unavailable = False
  else:
    entry = FAULTS[name]
    assert entry is not None
    msg, sig, value = entry
    if on:
      sim.saved_value = sim.ch.vl[msg][sig]
      sim.ch.vl[msg][sig] = value
    else:
      sim.ch.vl[msg][sig] = sim.saved_value


@pytest.mark.parametrize("fault", list(FAULTS))
@pytest.mark.parametrize("when", ["during", "after"])
def test_fault_clears_saved_max(sim, fault, when):
  if when == "during":
    if fault == "torque":
      sim.ch.vl["EPAS_sysStatus"]["EPAS_handsOnLevel"] = 3
      _apply_fault(sim, fault, True)
      sim.step()
    else:
      _apply_fault(sim, fault, True)
      sim.takeover()
    # Undo a persistent pedal fault only after the takeover frame.
    _apply_fault(sim, fault, False)
  else:
    sim.takeover()
    sim.release_wheel()
    _apply_fault(sim, fault, True)
    sim.step()
    _apply_fault(sim, fault, False)
  sim.release_wheel()
  assert sim.e._ev_takeover_max.saved is None
  sim.mph = 35.0
  sim.step(60)
  sim.pull()
  assert sim.e.enableLongControl
  assert sim.mph_set() == pytest.approx(35.0, abs=1.0)
  assert sim.flags == (False, True)


def test_cancel_after_takeover_clears_saved_max(sim):
  sim.takeover()
  sim.release_wheel()
  sim.step(100)
  sim.step(button=CruiseButtons.CANCEL)
  assert sim.e._ev_takeover_max.saved is None
  sim.step(10)
  sim.mph = 40.0
  sim.step(10)
  sim.pull()
  assert sim.mph_set() == pytest.approx(40.0, abs=1.0)


def _set_interceptor_gas(sim, pressed: bool):
  from opendbc.car.tesla.preap.nap_conf import transform_di_to_pedal

  pedal = sim.ci.can_parsers[Bus.ap_party].vl["GAS_SENSOR"]
  sim.gas_idx = getattr(sim, "gas_idx", 0) + 1
  pedal["IDX"] = sim.gas_idx
  pedal["STATE"] = 0
  value = transform_di_to_pedal(15.0 if pressed else 0.0, nap_conf._calib_zero_raw(), 1.0)
  pedal["INTERCEPTOR_GAS"] = value
  pedal["INTERCEPTOR_GAS2"] = value
  sim.pt.vl["DI_torque1"]["DI_pedalPos"] = 15.0 if pressed else 0.0


def test_standstill_resume_waits_for_gas_and_restores_max(sim, monkeypatch):
  # Supply the DI pedal percentage; this checks the existing standstill
  # start path restores the saved MAX.

  sim.takeover()
  sim.release_wheel()
  sim.mph = 0.0
  sim.step(50)
  sim.pull()
  assert sim.e.cruiseEnabled and not sim.e.enableLongControl
  from openpilot.selfdrive.car.tesla import preap_blinker_lat_pause as overlay

  monkeypatch.setattr(overlay, "_peek_di_pedal_percent", lambda parsers: float(parsers[Bus.pt].vl["DI_torque1"]["DI_pedalPos"]))
  _set_interceptor_gas(sim, True)
  sim.step()
  assert sim.e.enableLongControl
  assert sim.mph_set() == pytest.approx(60.0)
  assert sim.consume() == (True, False)


def test_gas_pause_does_not_auto_resume_after_takeover_restore(sim):
  sim.takeover()
  sim.release_wheel()
  sim.step(50)
  sim.pull()
  for _ in range(20):
    _set_interceptor_gas(sim, True)
    sim.step()
  assert sim.e.cruiseEnabled and not sim.e.enableLongControl
  for _ in range(50):
    _set_interceptor_gas(sim, False)
    sim.step()
  assert not sim.e.enableLongControl
  sim.pull()
  assert sim.e.enableLongControl
  assert sim.mph_set() == pytest.approx(60.0)


def test_brake_auto_resume_unchanged(sim):
  import time

  sim.mph = 15.0
  cb._lead.update(seen=True, valid=True, present=True, vLead=15.0 * CV.MPH_TO_MS, vRel=0.0, dRel=12.0, radar=True, modelProb=0.95, t=time.monotonic())
  try:
    sim.ch.vl["DI_torque2"]["DI_brakePedal"] = 1
    sim.step(10)
    assert sim.e.cruiseEnabled and not sim.e.enableLongControl
    sim.ch.vl["DI_torque2"]["DI_brakePedal"] = 0
    sim.step(40)
    assert sim.e.cruiseEnabled and sim.e.enableLongControl
    assert sim.mph_set() == pytest.approx(60.0)
    assert sim.e._ev_takeover_max.saved is None
  finally:
    cb._lead.update(seen=False, valid=False, present=False)


@pytest.mark.parametrize("mode_name", ["MODE_OFF", "MODE_FOLLOW"])
def test_card_publishes_restored_max_and_clears_invalid_can(sim, mode_name):
  from openpilot.selfdrive.car.tests.test_preap_engage_max_after_pause import _harness
  from openpilot.selfdrive.mapd import constants

  h, _, _, _ = _harness(50.0)
  h.CI.CS = sim.cs
  h._map_speed_mode = getattr(constants, mode_name)
  if mode_name == "MODE_OFF":
    h.sm.valid["liveMapDataNAP"] = False

  def card_step(button=CruiseButtons.IDLE):
    sim.step(button=button)
    ret = sim.ret
    ret.canValid = True
    ret.pedalLongActive = bool(sim.e.enableLongControl)
    Car._update_preap_map_cruise(h, ret)
    h.CS_prev.pedalLongActive = ret.pedalLongActive
    h.CS_prev.cruiseState.speed = ret.cruiseState.speed
    return ret

  # Establish a manual MAX through the real card overlay.
  from openpilot.selfdrive.mapd.map_speed_policy import MapCruiseHold

  target = 60.0 * CV.MPH_TO_KPH
  h._map_hold = MapCruiseHold(
    last_posted_kph=50.0 * CV.MPH_TO_KPH if mode_name == "MODE_FOLLOW" else None,
    last_raw_kph=target,
    policy_kph=target,
    sticky_set_kph=target,
    held_max_kph=target,
  )
  card_step()
  assert h._map_hold.held_max_kph == pytest.approx(target)

  sim.ch.vl["EPAS_sysStatus"]["EPAS_handsOnLevel"] = 3
  sim.ch.vl["EPAS_sysStatus"]["EPAS_torsionBarTorque"] = 3.5
  card_step()
  sim.ch.vl["EPAS_sysStatus"]["EPAS_handsOnLevel"] = 0
  sim.ch.vl["EPAS_sysStatus"]["EPAS_torsionBarTorque"] = 0.0
  sim.mph = 35.0
  for _ in range(50):
    card_step()
  assert not sim.e.cruiseEnabled

  card_step(CruiseButtons.MAIN)
  assert sim.e.enableLongControl
  assert h.v_cruise_helper.v_cruise_kph / CV.MPH_TO_KPH == pytest.approx(60.0, abs=0.1)
  card_step()
  card_step()
  assert h.v_cruise_helper.v_cruise_kph / CV.MPH_TO_KPH == pytest.approx(60.0, abs=0.1)

  sim.ch.vl["EPAS_sysStatus"]["EPAS_handsOnLevel"] = 3
  sim.ch.vl["EPAS_sysStatus"]["EPAS_torsionBarTorque"] = 3.5
  card_step()
  assert sim.e._ev_takeover_max.saved is not None
  sim.ch.vl["EPAS_sysStatus"]["EPAS_handsOnLevel"] = 0
  sim.ch.vl["EPAS_sysStatus"]["EPAS_torsionBarTorque"] = 0.0
  sim.step()
  sim.ret.canValid = False
  Car._update_preap_map_cruise(h, sim.ret)
  assert sim.e._ev_takeover_max.saved is None
