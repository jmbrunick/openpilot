"""NAP model-speed blend (nap_model_speed.py): Experimental Mode's model as one smoothed, gated input.

Closed-loop checks use NAP's real map-limit tracking (Accel 1 climb / map brake)
as the lead-free command, the same as tools/nap/model_speed_replay.py.
"""
import json
import math
import random

import pytest

from openpilot.selfdrive.controls.lib import nap_model_speed as nms
from openpilot.selfdrive.controls.lib.nap_model_speed import (
  IND_NONE, IND_RED_LIGHT, IND_STOP_SIGN, MPH, NODE_SIGNAL, NODE_STOP, STATE_BLOCKED, STATE_IDLE, STATE_ON,
  BlendInputs, ModelSpeedBlend, format_log_line, plan_stop_distance, plan_stop_intent, stop_point_matches,
)
from openpilot.selfdrive.mapd.constants import LOOKAHEAD_NORMAL, map_accel_a_ms2, map_brake_a_ms2
from openpilot.selfdrive.mapd.map_speed_policy import map_track_accel_ms2, map_track_decel_ms2
from openpilot.selfdrive.modeld.constants import ModelConstants

DT = 0.05
T_PLAN = tuple(ModelConstants.T_IDXS)
LIM = 65 * MPH


def nap_cmd(v, lim):
  a = map_track_decel_ms2(v, lim, map_brake_a_ms2(LOOKAHEAD_NORMAL))
  if a is not None:
    return float(a)
  a = map_track_accel_ms2(v, lim, map_accel_a_ms2(LOOKAHEAD_NORMAL, 1), accel_level=1)
  return 0.0 if a is None else float(a)


def cruise_plan(v):
  return tuple(v for _ in T_PLAN)


def stop_plan(v, d_stop):
  """Planned speed of a constant-decel stop over d_stop metres."""
  a = v * v / (2.0 * d_stop)
  return tuple(max(0.0, v - a * t) for t in T_PLAN)


def inp(v, a_model, a_cmd=0.0, lim=LIM, v_plan=None, **kw):
  return BlendInputs(dt=DT, v_ego=v, v_limit=lim, a_cmd=a_cmd, a_model=a_model,
                     t_plan=T_PLAN, v_plan=cruise_plan(v) if v_plan is None else v_plan, **kw)


def closed_loop(b, model_fn, seconds, v0=LIM, lim=LIM, **kw):
  v = v0
  vmin = v
  ceilings = []
  outs = []
  for k in range(int(seconds / DT)):
    a_cmd = nap_cmd(v, lim)
    out = b.step(inp(v, model_fn(k * DT), a_cmd=a_cmd, lim=lim, **kw))
    a = a_cmd if out.a_ceiling is None else min(a_cmd, out.a_ceiling)
    assert a <= a_cmd + 1e-9, "the blend may only lower NAP's command"
    v = max(0.0, v + a * DT)
    vmin = min(vmin, v)
    ceilings.append(out.a_ceiling)
    outs.append(out)
  return v, vmin, ceilings, outs


def test_noise_ratchet_is_gone():
  """Model noise around zero (his logged distribution) never walks speed down past 5 mph."""
  rng = random.Random(7)
  noise, x, tau = [], 0.0, 4.0  # time-correlated, like his logged desiredAcceleration
  for _ in range(int(900 / DT)):
    x += (0.02 - x) * DT / tau + 0.2 * math.sqrt(2 * DT / tau) * rng.gauss(0.0, 1.0)
    noise.append(max(-0.9, min(0.8, x)))
  b = ModelSpeedBlend()
  v, vmin, _, _ = closed_loop(b, lambda t: noise[int(t / DT)], 900)
  assert (LIM - vmin) / MPH <= 5.5
  # Shipped Experimental Mode (raw min with the same command) ratchets far below.
  v_s = LIM
  for a_m in noise:
    v_s = max(0.0, v_s + min(nap_cmd(v_s, LIM), a_m) * DT)
  assert (LIM - v_s) / MPH > 10.0


def test_model_never_adds_positive_accel():
  b = ModelSpeedBlend()
  _, _, ceilings, outs = closed_loop(b, lambda t: 1.5 if t < 5 else (-0.8 if t < 12 else 1.5), 40, v0=LIM - 4)
  for out in outs:
    if out.state == STATE_ON:
      assert out.extra["tgt"] <= 0.0
  assert all(c is None for c in ceilings[:int(5 / DT)])


def test_hysteresis_enter_and_release():
  b = ModelSpeedBlend()
  # A 0.6 s kick does not enter (filtered accel must stay under -0.3 for 1 s).
  _, _, ceil, _ = closed_loop(b, lambda t: -0.8 if 1.0 < t < 1.6 else 0.0, 6)
  assert all(c is None for c in ceil)
  b = ModelSpeedBlend()
  _, _, _, outs = closed_loop(b, lambda t: -0.6 if t < 4.0 else 0.0, 12)
  states = [o.state for o in outs]
  first_on = states.index(STATE_ON) * DT
  assert 0.9 <= first_on <= 2.0
  assert outs[-1].a_ceiling is None and outs[-1].state == STATE_IDLE


def test_uncorroborated_pull_is_capped_at_5_mph_and_minus_half():
  b = ModelSpeedBlend()
  v, vmin, ceil, outs = closed_loop(b, lambda t: -1.5, 120)
  assert (LIM - vmin) / MPH <= 5.1
  assert min(c for c in ceil if c is not None) >= nms.A_UNCORR - 1e-6
  assert outs[-1].why == "uncorr_hold"


def test_ceiling_is_jerk_limited_both_ways():
  b = ModelSpeedBlend()
  _, _, ceil, _ = closed_loop(b, lambda t: -1.5 if t < 8 else 0.5, 30)
  prev = None
  for c in ceil:
    if c is not None and prev is not None:
      assert abs(c - prev) <= nms.JERK * DT + 1e-6
    prev = c


@pytest.mark.parametrize("blocked", ["lead", "gas", "roundabout", "long_off", "gap_lock"])
def test_blocked_resets_and_outputs_nothing(blocked):
  b = ModelSpeedBlend()
  closed_loop(b, lambda t: -1.0, 5)
  assert b.last.a_ceiling is not None
  out = b.step(inp(LIM - 2, -1.0, blocked=blocked))
  assert out.a_ceiling is None and out.state == STATE_BLOCKED and not out.should_stop
  assert not b.on and b.ceiling is None


def test_curve_or_limit_drop_allows_firmer_but_floors_10_mph():
  for kw in ({"curve": True}, {"limit_drop": True}):
    b = ModelSpeedBlend()
    _, vmin, ceil, _ = closed_loop(b, lambda t: -2.0, 60, **kw)
    assert min(c for c in ceil if c is not None) >= nms.A_CORR - 1e-6
    assert min(c for c in ceil if c is not None) < nms.A_UNCORR - 0.2
    assert (LIM - vmin) / MPH <= 10.1


def test_stop_intent_without_a_mapped_node_never_stops():
  """nap-alpha today: no signal layer, so a planned stop is only an uncorroborated pull."""
  b = ModelSpeedBlend()
  v = 45 * MPH
  lim = v
  for _ in range(int(20 / DT)):
    a_cmd = nap_cmd(v, lim)
    out = b.step(inp(v, -1.2, a_cmd=a_cmd, lim=lim, v_plan=stop_plan(v, 60.0)))
    a = a_cmd if out.a_ceiling is None else min(a_cmd, out.a_ceiling)
    v += a * DT
    assert out.indication == IND_NONE and not out.should_stop
  assert (lim - v) / MPH <= 5.1


def _approach(kind, d0=150.0, v0=40 * MPH, plan_d=None, red_cam=False, seconds=30.0, a_model=-1.0):
  """Drive toward a mapped node; the plan's stop point is plan_d metres ahead of the line (or the line)."""
  b = ModelSpeedBlend()
  v, x = v0, 0.0
  lim = v0
  outs = []
  for _ in range(int(seconds / DT)):
    nd = d0 - x
    a_cmd = nap_cmd(v, lim)
    target = max(nd - nms.STOPLINE_M + (plan_d or 0.0), 2.0)
    vp = stop_plan(v, target) if v > 0.5 else tuple(0.0 for _ in T_PLAN)
    out = b.step(inp(v, a_model, a_cmd=a_cmd, lim=lim, v_plan=vp, node_kind=kind, node_dist=max(nd, 0.0),
                     red_light_cam=red_cam))
    a = a_cmd if out.a_ceiling is None else min(a_cmd, out.a_ceiling)
    v = max(0.0, v + a * DT)
    x += v * DT
    outs.append(out)
  return b, v, x, outs


def test_mapped_signal_confirmed_stop_to_the_line_with_indication():
  b, v, x, outs = _approach(NODE_SIGNAL)
  whys = [o.why for o in outs]
  assert "map_prepare" in whys or "map_stop" in whys
  assert "map_stop" in whys
  assert v < 0.3
  assert x <= 150.0 - nms.STOPLINE_M + 6.0  # stopped at (or just short of / at) the stop line
  assert outs[-1].should_stop and outs[-1].indication == IND_RED_LIGHT
  assert min(o.a_ceiling for o in outs if o.a_ceiling is not None) >= nms.A_STOP - 1e-6
  # Holds at standstill even when the plan clears; only the driver (gas / long off) releases it.
  out = b.step(inp(0.0, 0.5, v_plan=cruise_plan(0.0), node_kind=NODE_SIGNAL, node_dist=5.0))
  assert out.should_stop
  assert b.step(inp(0.0, 0.5, blocked="gas")).should_stop is False


def test_mapped_stop_sign_indication():
  _, _, _, outs = _approach(NODE_STOP)
  assert any(o.indication == IND_STOP_SIGN for o in outs)
  assert all(o.indication in (IND_NONE, IND_STOP_SIGN) for o in outs)


def test_prepare_without_confirmation_is_capped_10_mph_and_minus_0_8():
  """Stop point far past the line (a green the model is unsure of): prepare only."""
  b, v, x, outs = _approach(NODE_SIGNAL, d0=150.0, plan_d=120.0, seconds=6.0, a_model=-2.0)
  assert all(o.why not in ("map_stop", "stopped") for o in outs)
  assert any(o.why.startswith("map_prepare") for o in outs)
  assert min(o.a_ceiling for o in outs if o.a_ceiling is not None) >= nms.A_PREPARE - 1e-6
  assert (40 * MPH - v) / MPH <= 10.1
  assert all(o.indication == IND_NONE for o in outs)


def test_red_light_camera_confirms():
  _, _, _, outs = _approach(NODE_SIGNAL, plan_d=120.0, red_cam=True, seconds=4.0)
  assert any(o.why == "map_stop" for o in outs)


def test_persisted_stop_intent_confirms_only_with_its_stop_point_at_the_line():
  # Plan stop 25 m past the line: consistency fails (|err| > 20 m near the line) but persistence may not
  # confirm either (> PERSIST_PAST_LINE_M past the node).
  _, _, _, outs = _approach(NODE_SIGNAL, d0=300.0, plan_d=45.0, seconds=4.0)
  assert all(o.why != "map_stop" for o in outs)
  b = ModelSpeedBlend()
  b.on = True
  b.stop_t = nms.PERSIST_STOP_S
  out = b.step(inp(15.0, -1.0, v_plan=stop_plan(15.0, 60.0), node_kind=NODE_SIGNAL, node_dist=140.0))
  assert out.why == "map_stop"


def test_node_out_of_range_is_uncorroborated():
  b = ModelSpeedBlend()
  _, vmin, _, outs = closed_loop(b, lambda t: -1.5, 40, node_kind=NODE_SIGNAL, node_dist=900.0)
  assert all(o.why in ("", "uncorr", "uncorr_hold") for o in outs)
  assert (LIM - vmin) / MPH <= 5.1


def test_plan_helpers():
  assert plan_stop_intent(20.0, cruise_plan(20.0)) == (False, 20.0)
  assert plan_stop_intent(20.0, stop_plan(20.0, 60.0))[0]
  assert not plan_stop_intent(1.5, stop_plan(1.5, 2.0))[0]  # below 2 m/s: not a fresh intent
  d = plan_stop_distance(20.0, T_PLAN, stop_plan(20.0, 60.0))
  assert 50.0 < d < 65.0
  assert plan_stop_distance(20.0, T_PLAN, cruise_plan(20.0)) == math.inf
  assert math.isnan(plan_stop_distance(20.0, (), ()))
  assert stop_point_matches(48.0, 60.0)
  assert not stop_point_matches(140.0, 60.0)
  assert not stop_point_matches(48.0, None)


def test_log_line_is_one_json_record():
  b = ModelSpeedBlend()
  x = inp(25.0, -0.6, v_plan=stop_plan(25.0, 80.0), node_kind=NODE_SIGNAL, node_dist=float("inf"))
  out = b.step(x)
  line = format_log_line(123.4, x, out, -0.1, -0.6)
  assert line.startswith("napmodelspeed ")
  rec = json.loads(line.split(" ", 1)[1])
  for k in ("st", "why", "am", "af", "ceil", "cmd", "out", "stock", "int", "sd", "nk", "nd", "vp"):
    assert k in rec
  assert rec["nd"] == 1e9


def test_step_handles_garbage_model_values():
  b = ModelSpeedBlend()
  out = b.step(BlendInputs(dt=DT, v_ego=25.0, v_limit=25.0, a_cmd=0.0, a_model=float("nan")))
  assert out.state in (STATE_IDLE, STATE_ON)
  out = b.step(BlendInputs(dt=DT, v_ego=25.0, v_limit=25.0, a_cmd=0.0, a_model=-1.0,
                           t_plan=T_PLAN, v_plan=(1.0, 2.0)))
  assert out.a_ceiling is None or out.a_ceiling <= 0.0


def test_limit_raise_during_a_hold_lets_nap_climb():
  """Held at 5 under a 45; the limit goes to 65: the model may not keep the car at 40."""
  b = ModelSpeedBlend()
  lim = 45 * MPH
  v, _, _, outs = closed_loop(b, lambda t: -1.0, 40, v0=lim, lim=lim)
  assert outs[-1].why == "uncorr_hold"
  v2, _, _, _ = closed_loop(b, lambda t: -1.0, 90, v0=v, lim=65 * MPH)
  assert (65 * MPH - v2) / MPH <= 5.0 + nms.FLOOR_BAND_MS / MPH + 0.05
