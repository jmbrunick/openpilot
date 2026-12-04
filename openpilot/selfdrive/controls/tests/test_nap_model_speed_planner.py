"""Planner wiring of the NAP model-speed blend (Pre-AP, NAPModelSpeed).

- NAPModelSpeed off: the blend is never called and the published plan
  carries zeros (the byte-identical A/B against nap-alpha is
  tools/nap/model_speed_ab.py).
- NAPModelSpeed on (Pre-AP): no raw min(model, MPC); the model is a
  smoothed ceiling; a lead hands everything to lead follow unchanged.
- Other cars always take min(model, MPC), like comma 0.11.3 (no Experimental Mode).
"""
import numpy as np
import pytest

from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.controls.lib import longitudinal_planner as lp
from openpilot.selfdrive.controls.tests.test_unified_lead_planner import (
  _CapturingPubMaster, _ConstantAccelerationMpc, _make_preap_params, _own_lead, _planner,
)
from openpilot.selfdrive.modeld.constants import ModelConstants
import itertools


def _long_on(inputs):
  cs = inputs["carState"]
  cs.enableLongControl = True
  cs.cruiseState.enabled = True


def _exp(planner, inputs, on=True, a_model=0.0, v_plan=None):
  # NAPModelSpeed replaces comma's removed ExperimentalMode gate.
  planner._params.model_speed = on
  planner._model_speed_on = on
  inputs["modelV2"].action.desiredAcceleration = float(a_model)
  if v_plan is not None:
    inputs["modelV2"].velocity.x = [float(x) for x in v_plan]


def _steps(planner, inputs, n):
  out = []
  for _ in range(n):
    planner.update(inputs)
    out.append(float(planner.output_a_target))
  return out


def test_exp_off_never_calls_the_blend(monkeypatch):
  planner, inputs, _ = _planner(25.0, accel=0.0)
  _long_on(inputs)
  _exp(planner, inputs, on=False, a_model=-2.0)

  def _boom(*a, **k):
    raise AssertionError("blend called with NAPModelSpeed off")
  monkeypatch.setattr(planner, "_apply_model_blend", _boom)
  _steps(planner, inputs, 60)
  _own_lead(inputs, 40.0, 22.0)
  _steps(planner, inputs, 60)
  pub = _CapturingPubMaster()
  planner.publish(inputs, pub)
  p = pub.message.longitudinalPlan
  assert (p.napModelBlendState, p.napModelBlendWhy, p.napModelBlendStop, p.napModelBlendA) == (0, 0, 0, 0.0)
  assert (p.napStopVerifyReq, p.napStopVerifyState) == (0, 0)


def test_exp_on_preap_skips_the_raw_min_and_caps_the_pull():
  v = 25.0
  planner, inputs, _ = _planner(v, accel=0.0)
  _set_cruise(inputs, v)
  _long_on(inputs)
  _exp(planner, inputs, on=True, a_model=-2.0)
  out = _steps(planner, inputs, 10)
  # Stock would publish min(-2.0, mpc) on the first frame. The blend has not entered yet (1 s hysteresis).
  assert min(out) > -0.2
  out = _steps(planner, inputs, 100)
  assert min(out) >= -0.5 - 1e-6  # uncorroborated: no firmer than -0.5
  assert min(out) < -0.3
  assert max(abs(b - a) for a, b in itertools.pairwise(out)) <= 1.0 * planner.dt + 0.051  # jerk + clip slew
  pub = _CapturingPubMaster()
  planner.publish(inputs, pub)
  assert pub.message.longitudinalPlan.napModelBlendState == 2


def _set_cruise(inputs, v):
  inputs["carState"].vCruise = float(v) * 3.6


def test_exp_on_lead_follow_is_unchanged():
  v = 25.0
  runs = []
  for exp_on in (False, True):
    planner, inputs, _ = _planner(v, accel=-0.5)
    _long_on(inputs)
    _exp(planner, inputs, on=exp_on, a_model=-1.5)
    _own_lead(inputs, 35.0, v - 2.0, a_lead=-0.5)
    runs.append(_steps(planner, inputs, 80))
    if exp_on:
      assert planner.model_blend_state == 4  # blocked: lead
  assert runs[0] == runs[1]


def test_exp_on_gas_and_long_off_block():
  planner, inputs, _ = _planner(25.0, accel=0.0)
  _set_cruise(inputs, 25.0)
  _exp(planner, inputs, on=True, a_model=-1.5)
  inputs["carState"].enableLongControl = False
  _steps(planner, inputs, 40)
  assert planner.model_blend_state == 4
  _long_on(inputs)
  inputs["carState"].gasPressed = True
  _steps(planner, inputs, 40)
  assert planner.model_blend_state == 4


def test_exp_on_never_adds_positive_accel():
  v = 20.0
  planner, inputs, _ = _planner(v, accel=0.2)
  _set_cruise(inputs, v)
  _long_on(inputs)
  planner_off, inputs_off, _ = _planner(v, accel=0.2)
  _set_cruise(inputs_off, v)
  _long_on(inputs_off)
  _exp(planner, inputs, on=True, a_model=2.0)
  _exp(planner_off, inputs_off, on=False, a_model=2.0)
  on = _steps(planner, inputs, 60)
  off = _steps(planner_off, inputs_off, 60)
  assert all(a <= b + 1e-9 for a, b in zip(on, off, strict=True))
  assert on == off  # a positive model request is ignored entirely


def test_non_preap_always_takes_the_model_min():
  params = _make_preap_params()
  params.carFingerprint = "TESLA_MODEL_3"
  planner = lp.LongitudinalPlanner(params, init_v=20.0, params=_planner(20.0)[2])
  planner.mpc = _ConstantAccelerationMpc(20.0, acceleration_mps2=0.0)
  planner.prev_accel_clip = [-3.5, 2.0]
  _, inputs, _ = _planner(20.0)
  _exp(planner, inputs, on=True, a_model=-1.0)
  planner.update(inputs)
  # Stock: min(model, mpc) then the 0.05/frame clip slew from the previous clip.
  assert planner.output_a_target == pytest.approx(-1.0, abs=1e-6)
  assert planner.model_blend_state == 0


def test_blend_fault_latches_off_and_keeps_the_command(monkeypatch):
  v = 25.0
  planner, inputs, _ = _planner(v, accel=-0.2)
  _set_cruise(inputs, v)
  _long_on(inputs)
  _exp(planner, inputs, on=True, a_model=-1.5)
  calls = []
  monkeypatch.setattr(cloudlog, "exception", lambda *a, **k: calls.append(a))

  def _raise(x):
    raise RuntimeError("boom")
  monkeypatch.setattr(planner._model_blend, "step", _raise)
  planner_off, inputs_off, _ = _planner(v, accel=-0.2)
  _set_cruise(inputs_off, v)
  _long_on(inputs_off)
  _exp(planner_off, inputs_off, on=False)
  assert _steps(planner, inputs, 30) == _steps(planner_off, inputs_off, 30)
  assert planner._model_blend_faulted and len(calls) == 1


def test_turning_exp_off_clears_the_published_state():
  v = 25.0
  planner, inputs, _ = _planner(v, accel=0.0)
  _set_cruise(inputs, v)
  _long_on(inputs)
  _exp(planner, inputs, on=True, a_model=-1.5)
  _steps(planner, inputs, 60)
  assert planner.model_blend_state == 2
  _exp(planner, inputs, on=False, a_model=-1.5)
  _steps(planner, inputs, 1)
  assert (planner.model_blend_state, planner.model_blend_stop, planner.model_blend_a) == (0, 0, 0.0)
  assert planner._model_blend.ceiling is None


def test_log_line_goes_to_cloudlog_error(monkeypatch):
  v = 25.0
  planner, inputs, _ = _planner(v, accel=0.0)
  _set_cruise(inputs, v)
  _long_on(inputs)
  _exp(planner, inputs, on=True, a_model=-0.6, v_plan=np.full(len(ModelConstants.T_IDXS), v))
  lines = []
  monkeypatch.setattr(cloudlog, "error", lambda msg, *a: lines.append(msg))
  _steps(planner, inputs, 40)  # 2 s at 20 Hz -> ~4 lines at 2 Hz
  ours = [m for m in lines if isinstance(m, str) and m.startswith("napmodelspeed ")]
  assert 3 <= len(ours) <= 5


def test_selfdrived_events_exist():
  from openpilot.cereal import log
  from openpilot.selfdrive.selfdrived.events import EVENTS, ET
  for name, text in (("napStoppingRedLight", "Stopping for red light"), ("napStoppingStopSign", "Stopping for stop sign")):
    ev = getattr(log.OnroadEvent.EventName, name)
    assert EVENTS[ev][ET.WARNING].alert_text_1 == text


# ---- stop verification wiring (stopverifyd answer -> blend) ----

def _stop_plan(v, d_stop):
  a = v * v / (2.0 * d_stop)
  return [max(0.0, v - a * t) for t in ModelConstants.T_IDXS]


def _with_answer(inputs, req=0, light=0, dist=-1.0, active=True, age_ns=50_000_000):
  """Give the fake SubMaster a stopVerifyNAP answer (seen / logMonoTime like the real one)."""
  from openpilot.cereal import messaging
  msg = messaging.new_message("stopVerifyNAP")
  sv = msg.stopVerifyNAP
  sv.reqId, sv.active, sv.light, sv.lightDistM = int(req), bool(active), int(light), float(dist)
  inputs["stopVerifyNAP"] = sv
  inputs.seen = {"stopVerifyNAP": True}
  inputs.logMonoTime = {"modelV2": 10_000_000_000, "stopVerifyNAP": 10_000_000_000 - age_ns}


def _publish(planner, inputs):
  pub = _CapturingPubMaster()
  planner.publish(inputs, pub)
  return pub.message.longitudinalPlan


def test_stop_intent_raises_a_request_and_waits_with_the_allowance():
  v = 18.0
  planner, inputs, _ = _planner(v, accel=0.0)
  _set_cruise(inputs, v)
  _long_on(inputs)
  _exp(planner, inputs, on=True, a_model=-1.5, v_plan=_stop_plan(v, 70.0))
  out = _steps(planner, inputs, 1)
  p = _publish(planner, inputs)
  assert p.napStopVerifyReq != 0 and p.napStopVerifyState == 1  # the first frame the intent fires
  out = _steps(planner, inputs, 40)
  assert min(out) >= -0.5 - 1e-6  # unverified: only the uncorroborated allowance
  assert planner.model_blend_stop == 0


def test_camera_red_for_this_request_verifies_the_stop():
  v = 15.0
  planner, inputs, _ = _planner(v, accel=0.0)
  _set_cruise(inputs, v)
  _long_on(inputs)
  _exp(planner, inputs, on=True, a_model=-1.5, v_plan=_stop_plan(v, 70.0))
  _steps(planner, inputs, 2)
  req = _publish(planner, inputs).napStopVerifyReq
  _with_answer(inputs, req=req + 7, light=3, dist=85.0)  # another request's answer: ignored
  _steps(planner, inputs, 5)
  assert _publish(planner, inputs).napStopVerifyState == 1
  _with_answer(inputs, req=req, light=3, dist=85.0)
  out = _steps(planner, inputs, 40)
  p = _publish(planner, inputs)
  assert p.napStopVerifyState == 2
  assert p.napModelBlendStop == 1  # "Stopping for red light"
  assert p.napModelBlendWhy == lp.WHY_CODE["cam_stop"]
  assert min(out) < -0.8


def test_camera_green_rejects_and_the_command_is_nap_s():
  v = 15.0
  planner, inputs, _ = _planner(v, accel=0.0)
  _set_cruise(inputs, v)
  _long_on(inputs)
  _exp(planner, inputs, on=True, a_model=-1.5, v_plan=_stop_plan(v, 70.0))
  _steps(planner, inputs, 2)
  req = _publish(planner, inputs).napStopVerifyReq
  _with_answer(inputs, req=req, light=1, dist=60.0)
  _steps(planner, inputs, 60)
  p = _publish(planner, inputs)
  assert p.napStopVerifyState == 5 and p.napModelBlendStop == 0
  assert planner.model_blend_a == 0.0 or p.napModelBlendWhy in (lp.WHY_CODE["rejected"], lp.WHY_CODE["release"])


def test_stale_answer_is_not_a_verdict():
  v = 15.0
  planner, inputs, _ = _planner(v, accel=0.0)
  _set_cruise(inputs, v)
  _long_on(inputs)
  _exp(planner, inputs, on=True, a_model=-1.5, v_plan=_stop_plan(v, 70.0))
  _steps(planner, inputs, 2)
  req = _publish(planner, inputs).napStopVerifyReq
  _with_answer(inputs, req=req, light=3, dist=60.0, age_ns=2_000_000_000)
  _steps(planner, inputs, 20)
  assert _publish(planner, inputs).napStopVerifyState == 1
