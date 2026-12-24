"""Low-speed co-op braking + stopped / closing lead hold."""
import time

import pytest

from opendbc.car.tesla.values import CruiseButtons
from openpilot.selfdrive.nap.coop_braking import coop_braking as cb
from openpilot.selfdrive.nap.coop_braking.tests.test_coop_braking import MPH, Sim, _install  # noqa: F401  (autouse fixture)


class LeadSim(Sim):
  """Sim that keeps the lead snapshot fresh (as card does every step)."""

  def step(self, n=1, **kw):
    for _ in range(n):
      refresh_lead()
      super().step(1, **kw)


def set_lead(present=True, v_lead_mph=0.0, v_rel_mph=0.0, d=15.0, valid=True, age=0.0):
  cb._lead.update(seen=True, valid=valid, present=present, vLead=v_lead_mph * MPH,
                  vRel=v_rel_mph * MPH, dRel=d, t=time.monotonic() - age)
  cb._lead_test = True


def refresh_lead():
  if getattr(cb, "_lead_test", None) is not None:
    cb._lead["t"] = time.monotonic()


def clear_lead():
  cb._lead.update(seen=False, valid=False, present=False, vLead=0.0, vRel=0.0, dRel=0.0, t=0.0)
  cb._lead_test = None


@pytest.fixture(autouse=True)
def _reset_lead():
  clear_lead()
  cb._stoplight.update(seen=False, enabled=False, gated=False, red=False, green=False, t=0.0)
  yield
  clear_lead()
  cb._stoplight.update(seen=False, enabled=False, gated=False, red=False, green=False, t=0.0)


def lat_only(s):
  return s.eng.cruiseEnabled and not s.eng.enableLongControl and s.eng.enableJustCC


# --- 1. low-speed gentle brake enters co-op pause without prior decel ---------
def test_low_speed_gentle_brake_without_prior_decel_pauses():
  s = LeadSim(set_mph=40.0, v_mph=25.0)
  s.step(20, slowing=False)
  s.step(5, brake=True, a=-0.8)
  assert s.coop.paused
  assert lat_only(s)
  assert s.set_mph() == pytest.approx(40.0)


def test_low_speed_gentle_brake_behind_lead_pauses_and_holds_on_release():
  s = LeadSim(set_mph=40.0, v_mph=20.0)
  set_lead(v_lead_mph=0.0, v_rel_mph=-15.0)
  s.step(20, slowing=False)
  s.step(100, brake=True, a=-1.5, v_mph=8.0)
  assert s.coop.paused and lat_only(s)
  s.step(1, brake=False)
  assert s.coop.lead_hold and lat_only(s)


def test_low_speed_hard_brake_outside_window_is_normal_pause():
  s = LeadSim(set_mph=40.0, v_mph=25.0)
  s.step(20, slowing=False)
  s.step(5, brake=True, a=-5.0)
  assert not s.coop.paused
  s.step(1, brake=False)
  s.step(20, brake=False)
  assert lat_only(s)  # normal brake pause: one SET resumes


def test_highway_speed_brake_outside_window_unchanged():
  s = LeadSim(set_mph=65.0, v_mph=60.0)
  s.step(20, slowing=False)
  s.step(5, brake=True, a=-1.0)
  assert not s.coop.paused


def test_low_speed_pause_still_cancels_on_hard_brake_and_long_hold():
  s = LeadSim(set_mph=40.0, v_mph=25.0)
  s.step(20, slowing=False)
  s.step(5, brake=True, a=-0.8)
  assert s.coop.paused
  s.step(5, brake=True, a=-5.0)
  assert not s.coop.paused

  s = LeadSim(set_mph=40.0, v_mph=25.0)
  s.step(20, slowing=False)
  s.step(5, brake=True, a=-0.5)
  s.step(2100, brake=True, v_mph=10.0)
  assert not s.coop.paused


# --- 2. low-speed release never takes the turn/exit drop ------------------------
@pytest.mark.parametrize("kind", ["blinker", "wheel", "speed_drop"])
def test_low_speed_release_does_not_drop_pedal(kind):
  s = LeadSim(set_mph=40.0, v_mph=28.0)
  s.step(20, slowing=True)
  kw = {"blinker": {"right": True}, "wheel": {"angle": 60.0}, "speed_drop": {}}[kind]
  s.step(5, brake=True, **kw)
  s.step(200, brake=True, v_mph=15.5, a=-2.5)
  assert s.coop.paused
  s.step(1, brake=False)
  assert s.eng.enableLongControl and s.eng.cruiseEnabled
  assert s.set_mph() == pytest.approx(40.0)
  assert not cb.now_publish_ms(s.coop)


def test_above_low_speed_exit_drop_unchanged():
  s = LeadSim(set_mph=67.0, v_mph=60.0)
  s.step(20, slowing=True)
  s.step(5, brake=True, right=True)
  s.step(100, brake=True, right=False, v_mph=45.0)
  s.step(1, brake=False)
  assert lat_only(s) and s.set_mph() == pytest.approx(0.0)
  assert cb.now_publish_ms(s.coop)


# --- 3. stopped / closing lead: stay paused ------------------------------------
def _release_behind_lead(v_mph=8.0, right=False, **lead):
  s = LeadSim(set_mph=40.0, v_mph=25.0)
  set_lead(**lead)
  s.step(20, slowing=True)
  s.step(5, brake=True, right=right)
  s.step(150, brake=True, v_mph=v_mph)
  s.step(1, brake=False, right=False)
  return s


def test_release_rolling_toward_stopped_lead_stays_paused_despite_blinker():
  s = _release_behind_lead(v_mph=12.0, right=True, v_lead_mph=0.0, v_rel_mph=-12.0)
  assert s.coop.lead_hold and lat_only(s)
  assert s.set_mph() == pytest.approx(40.0)
  assert not cb.now_publish_ms(s.coop)
  s.step(500, v_mph=0.0)
  assert s.coop.lead_hold and lat_only(s)


def test_release_from_stop_behind_stopped_lead_stays_paused():
  s = _release_behind_lead(v_mph=0.0, v_lead_mph=0.0, v_rel_mph=0.0)
  assert s.coop.lead_hold and lat_only(s)
  s.step(1000)
  assert s.coop.lead_hold and lat_only(s)


def test_release_while_closing_on_slow_moving_lead_stays_paused():
  # Lead barely moving (under 0.5 m/s) and we are closing on it: stay held.
  s = _release_behind_lead(v_mph=18.0, v_lead_mph=0.8, v_rel_mph=-8.0)
  assert s.coop.lead_hold and lat_only(s)


def test_release_while_closing_on_lead_already_moving_off_resumes():
  # Lead above 0.5 m/s for 0.2 s counts as moved off, even if the gap is still closing.
  s = _release_behind_lead(v_mph=18.0, v_lead_mph=10.0, v_rel_mph=-8.0)
  assert not s.coop.lead_hold and s.eng.enableLongControl


def test_release_behind_lead_pulling_away_resumes():
  s = _release_behind_lead(v_mph=10.0, v_lead_mph=14.0, v_rel_mph=4.0)
  assert not s.coop.lead_hold
  assert s.eng.enableLongControl


def test_release_with_no_lead_resumes_as_before():
  s = _release_behind_lead(v_mph=10.0, present=False)
  assert not s.coop.lead_hold and s.eng.enableLongControl


def test_stale_radar_is_no_lead():
  s = LeadSim(set_mph=40.0, v_mph=25.0)
  set_lead(v_lead_mph=0.0, v_rel_mph=-10.0, age=5.0)
  cb._lead_test = None  # do not refresh
  s.step(20, slowing=True)
  s.step(100, brake=True, v_mph=10.0)
  s.step(1, brake=False)
  assert not s.coop.lead_hold and s.eng.enableLongControl


# --- 4. driver throttle while held: no disengage, openpilot stays paused --------
def test_driver_throttle_while_lead_hold_does_not_disengage_or_resume():
  s = _release_behind_lead(v_mph=6.0, v_lead_mph=0.0, v_rel_mph=-6.0)
  assert s.coop.lead_hold
  s.eng._nap_gas_pressed = True
  s.step(100, v_mph=4.0)
  assert s.coop.lead_hold and lat_only(s)
  s.eng._nap_gas_pressed = False
  s.step(100, v_mph=2.0)
  assert s.coop.lead_hold and lat_only(s)
  assert s.set_mph() == pytest.approx(40.0)


# --- 5. lead moves off: resume smoothly ---------------------------------------
def test_lead_hold_resumes_when_stopped_lead_pulls_away():
  s = _release_behind_lead(v_mph=0.0, v_lead_mph=0.0, v_rel_mph=0.0)
  assert s.coop.lead_hold
  set_lead(v_lead_mph=1.0, v_rel_mph=1.0)  # creeping: still inside hysteresis
  s.step(100)
  assert s.coop.lead_hold and lat_only(s)
  set_lead(v_lead_mph=4.0, v_rel_mph=4.0)
  s.step(2)
  assert not s.coop.lead_hold
  assert s.eng.enableLongControl and s.eng.cruiseEnabled
  assert s.set_mph() == pytest.approx(40.0)


def test_lead_hold_releases_when_lead_moves_off_for_0_2s():
  s = _release_behind_lead(v_mph=18.0, v_lead_mph=0.0, v_rel_mph=-8.0)
  assert s.coop.lead_hold
  set_lead(v_lead_mph=0.8, v_rel_mph=-8.0)  # under 0.5 m/s: still held
  s.step(50)
  assert s.coop.lead_hold
  set_lead(v_lead_mph=3.0, v_rel_mph=-5.0)  # over 0.5 m/s
  s.step(10)  # 0.1 s: not yet
  assert s.coop.lead_hold
  s.step(15)  # past 0.2 s
  assert not s.coop.lead_hold and s.eng.enableLongControl


def test_lead_hold_releases_when_gap_opens_by_half_meter():
  s = _release_behind_lead(v_mph=0.0, v_lead_mph=0.0, v_rel_mph=0.0, d=6.0)
  assert s.coop.lead_hold
  set_lead(v_lead_mph=0.0, v_rel_mph=0.0, d=6.3)
  s.step(20)
  assert s.coop.lead_hold
  set_lead(v_lead_mph=0.0, v_rel_mph=0.0, d=6.6)
  s.step(2)
  assert not s.coop.lead_hold and s.eng.enableLongControl


def test_lead_noise_does_not_chatter_hold():
  s = _release_behind_lead(v_mph=0.0, v_lead_mph=0.0, v_rel_mph=0.0)
  for _ in range(50):
    set_lead(v_lead_mph=0.8, v_rel_mph=0.1)
    s.step(3)
    set_lead(v_lead_mph=-0.3, v_rel_mph=-0.2)
    s.step(3)
    assert s.coop.lead_hold and lat_only(s)


def test_lead_hold_ends_when_moving_lead_disappears():
  s = _release_behind_lead(v_mph=12.0, v_lead_mph=0.0, v_rel_mph=-12.0)
  assert s.coop.lead_hold
  set_lead(present=False)
  s.step(150)
  assert not s.coop.lead_hold and s.eng.enableLongControl


def test_lead_hold_stalk_set_lets_driver_go():
  s = _release_behind_lead(v_mph=0.0, v_lead_mph=0.0, v_rel_mph=0.0)
  assert s.coop.lead_hold
  s.step(1, button=CruiseButtons.MAIN)
  s.step(3)
  assert not s.coop.lead_hold


def test_lead_hold_brake_again_returns_to_coop_pause():
  s = _release_behind_lead(v_mph=6.0, v_lead_mph=0.0, v_rel_mph=-6.0)
  s.step(20, brake=True, v_mph=2.0)
  assert s.coop.paused and not s.coop.lead_hold and lat_only(s)
  s.step(1, brake=False, v_mph=0.0)
  assert s.coop.lead_hold and lat_only(s)


def test_lead_hold_cleared_on_cancel():
  s = _release_behind_lead(v_mph=0.0, v_lead_mph=0.0, v_rel_mph=0.0)
  s.step(1, button=CruiseButtons.CANCEL)
  assert not s.eng.cruiseEnabled and not s.coop.lead_hold


# --- 6. existing safety holds still win ----------------------------------------
def test_red_light_hold_still_holds_and_green_with_stopped_lead_waits_for_lead():
  s = LeadSim(set_mph=35.0, v_mph=15.0)
  set_lead(v_lead_mph=0.0, v_rel_mph=0.0)
  s.step(20, slowing=True)
  s.step(200, brake=True, v_mph=0.0)
  cb._stoplight.update(seen=True, enabled=True, gated=True, red=True, green=False, t=time.monotonic())
  s.step(1, brake=False)
  assert s.coop.red_hold and lat_only(s)
  cb._stoplight.update(red=False, green=True, t=time.monotonic())
  s.step(1)
  assert not s.coop.red_hold
  assert s.coop.lead_hold and lat_only(s)  # green but lead still stopped
  set_lead(v_lead_mph=5.0, v_rel_mph=5.0)
  s.step(2)
  assert s.eng.enableLongControl


def test_red_light_hold_green_no_lead_still_goes():
  s = LeadSim(set_mph=35.0, v_mph=15.0)
  s.step(20, slowing=True)
  s.step(200, brake=True, v_mph=0.0)
  cb._stoplight.update(seen=True, enabled=True, gated=True, red=True, green=False, t=time.monotonic())
  s.step(1, brake=False)
  assert s.coop.red_hold
  cb._stoplight.update(red=False, green=True, t=time.monotonic())
  s.step(1)
  assert s.eng.enableLongControl


def test_stop_sign_hold_still_holds_with_stopped_lead():
  s = LeadSim(set_mph=35.0, v_mph=15.0)
  set_lead(v_lead_mph=0.0, v_rel_mph=0.0)
  s.step(20, slowing=True)
  s.step(200, brake=True, v_mph=0.0)
  cb._stopmap.update(seen=True, active=True, dist=10.0, t=time.monotonic())
  try:
    s.step(1, brake=False)
    assert s.coop.sign_hold and lat_only(s)
    set_lead(v_lead_mph=8.0, v_rel_mph=8.0)
    s.step(100)
    assert not lat_only(s) and s.eng.enableLongControl  # stop sign queue: go when the lead moves off
  finally:
    cb._stopmap.update(seen=False, active=False, dist=-1.0, t=0.0)


def test_note_lead_reads_card_submaster():
  from types import SimpleNamespace
  sm = SimpleNamespace(seen={"radarState": True}, valid={"radarState": True},
                       )
  data = {"radarState": SimpleNamespace(leadOne=SimpleNamespace(present=True, vLead=1.0, vRel=-2.0, dRel=12.0))}
  sm.__getitem__ = lambda self, k: data[k]
  # SimpleNamespace has no __getitem__, use a dict-like
  class SM(dict):
    seen = {"radarState": True}
    valid = {"radarState": True}
  cb.note_lead(SM(data))
  snap = cb.lead_snapshot()
  assert snap and snap["present"] and snap["vRel"] == pytest.approx(-2.0)
  from pathlib import Path
  root = Path(__file__).resolve().parents[5]
  assert "note_lead(self.sm)" in (root / "openpilot/selfdrive/car/card.py").read_text()
