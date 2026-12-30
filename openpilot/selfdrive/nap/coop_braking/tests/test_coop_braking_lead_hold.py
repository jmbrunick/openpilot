"""Consistent lead-only brake auto-resume and camera-confirmed lead hold tests."""
from types import SimpleNamespace

import pytest

from opendbc.car.tesla.values import CruiseButtons
from openpilot.selfdrive.nap.coop_braking import coop_braking as cb
from openpilot.selfdrive.nap.coop_braking.tests.test_coop_braking import MPH, Sim, _install, set_lead  # noqa: F401


def test_radar_only_clutter_never_arms_auto_resume():
  # Dec 27 3:49:37 PM: radar-only stationary return (modelProb=0.00 / 0.08) must NOT resume.
  for prob in (0.0, 0.08, 0.69):
    s = Sim(set_mph=40.0, v_mph=10.0)
    set_lead(v_lead=0.0, v_rel=0.0, d_rel=10.0, model_prob=prob, radar=True)
    s.step(30, brake=True, v_mph=0.0)
    s.step(1, brake=False)
    assert not s.coop.lead_hold and s.coop.resume_settle_ms is None
    assert not s.eng.enableLongControl
    set_lead(v_lead=2.0, v_rel=2.0, d_rel=12.0, model_prob=prob, radar=True)
    s.step(50, brake=False)
    assert not s.eng.enableLongControl


def test_confirmed_lead_at_0_70_arms_and_resumes_on_pullaway():
  s = Sim(set_mph=35.0, v_mph=15.0)
  set_lead(v_lead=0.0, v_rel=0.0, d_rel=4.0, model_prob=0.70)
  s.step(30, brake=True, v_mph=0.0)
  s.step(1, brake=False)
  assert s.coop.lead_hold and not s.eng.enableLongControl
  set_lead(v_lead=0.8, v_rel=0.8, d_rel=4.2, model_prob=0.70)
  s.step(22, brake=False)  # > 0.2 s at > 0.5 m/s
  assert s.eng.enableLongControl and not s.coop.lead_hold


def test_lead_hold_releases_on_gap_open_with_forward_motion():
  s = Sim(set_mph=35.0, v_mph=10.0)
  set_lead(v_lead=0.0, v_rel=0.0, d_rel=3.0, model_prob=0.95)
  s.step(20, brake=True, v_mph=0.0)
  s.step(1, brake=False)
  assert s.coop.lead_hold
  # Realistic stationary radar jitter must NOT release.
  for i in range(50):
    v = 0.084 if i % 2 == 0 else -0.08
    set_lead(v_lead=v, v_rel=v, d_rel=3.0 + (0.125 if i % 3 == 0 else 0.0), model_prob=0.95)
    s.step(1, brake=False)
    assert s.coop.lead_hold and not s.eng.enableLongControl
  # Shared departure tracker: confirmed slow creep with a growing gap releases in under 1 s.
  set_lead(v_lead=0.125, v_rel=0.125, d_rel=3.2, model_prob=0.95)
  s.step(5, brake=False)
  assert s.coop.lead_hold and not s.eng.enableLongControl
  s.step(45, brake=False)
  assert s.eng.enableLongControl and not s.coop.lead_hold


def test_lead_disappears_while_holding_cancels_auto_resume():
  s = Sim(set_mph=35.0, v_mph=10.0)
  set_lead(v_lead=0.0, v_rel=0.0, d_rel=4.0, model_prob=0.95)
  s.step(20, brake=True, v_mph=0.0)
  s.step(1, brake=False)
  assert s.coop.lead_hold
  # Lead disappears for > 1.0 s -> cancels auto-resume (stays paused until stalk).
  set_lead(present=False)
  s.step(115, brake=False)
  assert not s.coop.lead_hold
  assert not s.eng.enableLongControl and s.eng.cruiseEnabled


def test_target_jump_while_holding_cancels_auto_resume():
  # If car ahead leaves and radar locks onto a different car 15 m further ahead, cancel!
  s = Sim(set_mph=35.0, v_mph=10.0)
  set_lead(v_lead=0.0, v_rel=0.0, d_rel=4.0, model_prob=0.95)
  s.step(20, brake=True, v_mph=0.0)
  s.step(1, brake=False)
  assert s.coop.lead_hold
  set_lead(v_lead=5.0, v_rel=5.0, d_rel=18.0, model_prob=0.95)
  s.step(5, brake=False)
  assert not s.coop.lead_hold
  assert not s.eng.enableLongControl


def test_brake_feathering_does_not_bounce_back_onto_pedal():
  # Lifting brake for < 0.35 s while rolling <= 20 mph behind moving lead must NOT resume.
  s = Sim(set_mph=35.0, v_mph=15.0)
  set_lead(v_lead=18.0 * MPH, v_rel=1.3, d_rel=10.0, model_prob=0.96)
  s.step(10, brake=True, v_mph=15.0)
  for _ in range(4):
    s.step(20, brake=False, v_mph=14.0)  # 0.20 s lift < 0.35 s settle
    assert not s.eng.enableLongControl
    assert s.coop.resume_settle_ms is not None
    s.step(10, brake=True, v_mph=13.0)
    assert s.coop.paused and s.coop.resume_settle_ms is None
  # Clean sustained release (> 0.35 s) resumes smoothly.
  s.step(40, brake=False, v_mph=13.0)
  assert s.eng.enableLongControl


def test_gas_press_during_lead_hold_or_settle_cancels_auto_resume():
  # Lead hold case
  s = Sim(set_mph=35.0, v_mph=10.0)
  set_lead(v_lead=0.0, v_rel=0.0, d_rel=4.0, model_prob=0.95)
  s.step(20, brake=True, v_mph=0.0)
  s.step(1, brake=False)
  assert s.coop.lead_hold
  s.step(2, brake=False, gas=True)
  assert not s.coop.lead_hold
  set_lead(v_lead=2.0, v_rel=2.0, d_rel=6.0, model_prob=0.95)
  s.step(30, brake=False, gas=False)
  assert not s.eng.enableLongControl

  # Resume settle case
  s2 = Sim(set_mph=35.0, v_mph=15.0)
  set_lead(v_lead=18.0 * MPH, v_rel=1.0, d_rel=12.0, model_prob=0.95)
  s2.step(10, brake=True, v_mph=15.0)
  s2.step(10, brake=False, v_mph=15.0)
  assert s2.coop.resume_settle_ms is not None
  s2.step(2, brake=False, gas=True, v_mph=15.0)
  assert s2.coop.resume_settle_ms is None
  s2.step(50, brake=False, gas=False, v_mph=15.0)
  assert not s2.eng.enableLongControl


def test_lead_hold_standstill_stalk_set_keeps_hold_until_lead_pulls_away():
  # A standstill SET with the foot off is swallowed into wait-for-gas. It must
  # not disarm the lead hold: the car still follows when the lead pulls away.
  s = Sim(set_mph=35.0, v_mph=10.0)
  set_lead(v_lead=0.0, v_rel=0.0, d_rel=4.0, model_prob=0.95)
  s.step(20, brake=True, v_mph=0.0)
  s.step(1, brake=False)
  assert s.coop.lead_hold
  s.step(1, brake=False, button=CruiseButtons.MAIN)
  s.step(5, brake=False)
  assert s.coop.lead_hold and not s.eng.enableLongControl
  assert s.eng._nap_resume_wait_gas
  set_lead(v_lead=1.0, v_rel=1.0, d_rel=4.6, model_prob=0.95)
  s.step(25, brake=False)
  assert s.eng.enableLongControl and not s.coop.lead_hold
  assert s.set_mph() == pytest.approx(35.0)


def test_lead_hold_brake_again_returns_to_coop_pause():
  s = Sim(set_mph=35.0, v_mph=10.0)
  set_lead(v_lead=0.0, v_rel=0.0, d_rel=4.0, model_prob=0.95)
  s.step(20, brake=True, v_mph=0.0)
  s.step(1, brake=False)
  assert s.coop.lead_hold
  s.step(5, brake=True, v_mph=0.0)
  assert s.coop.paused and not s.coop.lead_hold


def test_stale_radar_never_resumes():
  s = Sim(set_mph=35.0, v_mph=12.0)
  set_lead(v_lead=15.0 * MPH, v_rel=1.0, d_rel=10.0, model_prob=0.95, age=5.0)
  s.step(20, brake=True, v_mph=12.0)
  s.step(50, brake=False, v_mph=12.0)
  assert not s.eng.enableLongControl


def test_note_lead_reads_card_submaster():
  lead_one = SimpleNamespace(present=True, vLead=2.5, vRel=0.4, dRel=9.0, radar=True, modelProb=0.91)
  sm = SimpleNamespace(
    seen={"radarState": True},
    valid={"radarState": True},
  )
  sm_dict = {"radarState": SimpleNamespace(leadOne=lead_one)}

  class _SM:
    seen = sm.seen
    valid = sm.valid
    def __getitem__(self, k):
      return sm_dict[k]

  cb.note_lead(_SM())
  snap = cb.lead_snapshot()
  assert snap is not None
  assert snap["present"] is True
  assert snap["modelProb"] == pytest.approx(0.91)
  assert snap["dRel"] == pytest.approx(9.0)
