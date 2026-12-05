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
  _v, vmin, _, _ = closed_loop(b, lambda t: noise[int(t / DT)], 900)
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
  _v, vmin, ceil, outs = closed_loop(b, lambda t: -1.5, 120)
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


class FakeVerifier:
  """stopverifyd stand-in: answers the current request once the head is in camera range for 0.4 s (2 frames)."""

  def __init__(self, color_fn=None, rng_m=80.0, head_past_line_m=20.0, sign=False, delay_s=0.4):
    self.color_fn = color_fn
    self.rng_m = rng_m
    self.head_past_line_m = head_past_line_m
    self.sign = sign
    self.delay_s = delay_s
    self.req = 0
    self.seen_t = 0.0
    self.green_seen = False

  def answer(self, req, t, d_line):
    if req != self.req:
      self.req, self.seen_t, self.green_seen = req, 0.0, False
    if not req:
      return {}
    d_head = d_line + self.head_past_line_m
    color = self.color_fn(t) if self.color_fn else nms.LIGHT_NONE
    in_view = 12.0 <= d_head <= self.rng_m
    self.seen_t = self.seen_t + DT if (in_view and (color or self.sign)) else 0.0
    light = color if (in_view and self.seen_t >= self.delay_s) else nms.LIGHT_NONE
    self.green_seen |= light == nms.LIGHT_GREEN
    return {"ans_req": req, "ans_age": 0.05, "ans_light": light, "ans_light_dist": d_head if light else -1.0,
            "ans_green_seen": self.green_seen, "ans_stop_sign": bool(self.sign and self.seen_t >= self.delay_s)}


def _approach(kind=None, d0=150.0, v0=40 * MPH, plan_d=None, verifier=None, seconds=30.0, a_model=-1.0,
              node=True):
  """Drive toward a stop line d0 - 10 m ahead (a mapped node at d0 when node and kind are set).

  The plan's stop point is plan_d metres past the line (or at the line). verifier answers the requests.
  """
  b = ModelSpeedBlend()
  v, x = v0, 0.0
  lim = v0
  outs = []
  req = 0
  for k in range(int(seconds / DT)):
    nd = d0 - x
    d_line = nd - nms.STOPLINE_M
    a_cmd = nap_cmd(v, lim)
    target = max(d_line + (plan_d or 0.0), 2.0)
    vp = stop_plan(v, target) if v > 0.5 else tuple(0.0 for _ in T_PLAN)
    reply = verifier.answer(req, k * DT, d_line) if verifier else {}
    kw = {"node_kind": kind, "node_dist": max(nd, 0.0)} if (node and kind) else {}
    out = b.step(inp(v, a_model, a_cmd=a_cmd, lim=lim, v_plan=vp, **kw, **reply))
    req = out.verify_req
    a = a_cmd if out.a_ceiling is None else min(a_cmd, out.a_ceiling)
    assert a <= a_cmd + 1e-9
    v = max(0.0, v + a * DT)
    x += v * DT
    outs.append(out)
  return b, v, x, outs


def _red(t):
  return nms.LIGHT_RED


def test_map_stop_line_match_still_verifies_a_mapped_signal():
  b, v, x, outs = _approach(NODE_SIGNAL)
  whys = [o.why for o in outs]
  assert "map_stop" in whys
  assert any(o.verify_state == nms.VERIFY_MAP for o in outs)
  assert v < 0.3
  assert x <= 150.0 - nms.STOPLINE_M + 6.0  # stopped at (or just short of) the stop line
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


def test_mapped_node_alone_no_longer_prepares():
  """A mapped signal whose line the plan does not match, and no camera verdict: only the 5 mph allowance."""
  _, v, _, outs = _approach(NODE_SIGNAL, d0=150.0, plan_d=120.0, seconds=6.0, a_model=-2.0)
  assert all(o.why in ("", "uncorr", "uncorr_hold", "rejected", "release") for o in outs)
  assert min(o.a_ceiling for o in outs if o.a_ceiling is not None) >= nms.A_UNCORR - 1e-6
  assert (40 * MPH - v) / MPH <= 5.1
  assert all(o.indication == IND_NONE for o in outs)


def test_stop_request_is_raised_at_once_and_pending_holds_the_5_mph_allowance():
  b = ModelSpeedBlend()
  v = 40 * MPH
  out = b.step(inp(v, -1.0, v_plan=stop_plan(v, 120.0)))
  assert out.verify_req != 0 and out.verify_state == nms.VERIFY_PENDING  # the same frame the intent fires
  _, v_end, _, outs = _approach(d0=400.0, verifier=FakeVerifier(), seconds=8.0, node=False)
  assert all(o.verify_state in (nms.VERIFY_PENDING, nms.VERIFY_REJECTED) for o in outs if o.verify_req)
  assert (40 * MPH - v_end) / MPH <= 5.1


def test_camera_red_verifies_and_stops_at_the_line_without_a_map():
  _b, v, x, outs = _approach(d0=200.0, verifier=FakeVerifier(_red, rng_m=110.0), node=False)
  assert any(o.verify_state == nms.VERIFY_LIGHT and o.verify_why == "red" for o in outs)
  assert any(o.why == "cam_stop" for o in outs)
  assert v < 0.3 and outs[-1].should_stop and outs[-1].indication == IND_RED_LIGHT
  assert x <= 200.0 - nms.STOPLINE_M + 6.0
  assert min(o.a_ceiling for o in outs if o.a_ceiling is not None) >= nms.A_STOP - 1e-6


def test_no_verdict_rejects_and_holds_speed():
  """Phantom stop intent with nothing on camera: never more than the allowance, then ignored."""
  _, v, _x, outs = _approach(d0=170.0, verifier=FakeVerifier(), seconds=12.0, node=False)
  assert any(o.verify_state == nms.VERIFY_REJECTED for o in outs)
  assert {o.verify_why for o in outs if o.verify_state == nms.VERIFY_REJECTED} <= {"timeout", "too_close"}
  assert all(not o.should_stop and o.indication == IND_NONE for o in outs)
  assert any(o.why == "rejected" for o in outs)
  assert (40 * MPH - min(40 * MPH, v)) / MPH <= 5.1


def test_green_rejects_at_once():
  _, _v, _, outs = _approach(d0=100.0, verifier=FakeVerifier(lambda t: nms.LIGHT_GREEN), seconds=6.0, node=False)
  rej = [o for o in outs if o.verify_state == nms.VERIFY_REJECTED]
  assert rej and rej[0].verify_why == "green"
  assert all(not o.should_stop for o in outs)


def test_late_yellow_is_driven_through_and_early_yellow_stops():
  # Yellow first seen 2.5 s from the line at 40 mph (about 45 m): drive through.
  late = FakeVerifier(lambda t: nms.LIGHT_YELLOW, rng_m=45.0 + 20.0)
  _, _, _, outs = _approach(d0=200.0, verifier=late, seconds=14.0, node=False)
  assert any(o.verify_why == "late_yellow" for o in outs)
  assert all(not o.should_stop for o in outs)
  # Yellow seen ~4.5 s out (80 m): stop.
  early = FakeVerifier(lambda t: nms.LIGHT_YELLOW, rng_m=100.0)
  _, v, _, outs = _approach(d0=200.0, verifier=early, node=False)
  assert any(o.verify_why == "yellow" for o in outs)
  assert v < 0.3 and outs[-1].should_stop


def test_red_the_profile_cannot_make_is_rejected():
  late = FakeVerifier(_red, rng_m=20.0 + 20.0)  # 20 m from the line at 40 mph needs ~8 m/s^2
  _, _, _, outs = _approach(d0=200.0, verifier=late, seconds=14.0, node=False)
  assert any(o.verify_why in ("late_red", "too_close") for o in outs)
  assert all(not o.should_stop for o in outs)


def test_verified_red_that_turns_green_releases():
  turn = FakeVerifier(lambda t: nms.LIGHT_RED if t < 8.0 else nms.LIGHT_GREEN, rng_m=200.0)
  _, v, _, outs = _approach(d0=230.0, verifier=turn, seconds=14.0, node=False)
  assert any(o.verify_why == "red" for o in outs)
  assert any(o.verify_why == "turned_green" for o in outs)
  assert outs[-1].why not in ("cam_stop", "stopped") and not outs[-1].should_stop
  assert v > 5.0


def test_green_then_early_yellow_reopens():
  fv = FakeVerifier(lambda t: nms.LIGHT_GREEN if t < 8.5 else nms.LIGHT_YELLOW, rng_m=250.0, delay_s=0.2)
  _, _, _, outs = _approach(d0=250.0, verifier=fv, seconds=12.0, node=False)
  whys = [o.verify_why for o in outs]
  assert "green" in whys and "yellow" in whys


def test_stop_sign_reader_verifies_with_stop_sign_indication():
  _, v, _, outs = _approach(d0=150.0, verifier=FakeVerifier(sign=True, rng_m=200.0), node=False)
  assert any(o.verify_state == nms.VERIFY_SIGN for o in outs)
  assert v < 0.3 and outs[-1].indication == IND_STOP_SIGN


def test_answers_for_another_request_or_stale_are_ignored():
  b = ModelSpeedBlend()
  v = 40 * MPH
  out = b.step(inp(v, -1.0, v_plan=stop_plan(v, 100.0)))
  req = out.verify_req
  for _ in range(20):
    out = b.step(inp(v, -1.0, v_plan=stop_plan(v, 100.0), ans_req=req + 1, ans_age=0.05, ans_light=nms.LIGHT_RED,
                     ans_light_dist=110.0))
  assert out.verify_state == nms.VERIFY_PENDING
  for _ in range(5):
    out = b.step(inp(v, -1.0, v_plan=stop_plan(v, 100.0), ans_req=req, ans_age=2.0, ans_light=nms.LIGHT_RED,
                     ans_light_dist=110.0))
  assert out.verify_state == nms.VERIFY_PENDING
  out = b.step(inp(v, -1.0, v_plan=stop_plan(v, 100.0), ans_req=req, ans_age=0.1, ans_light=nms.LIGHT_RED,
                   ans_light_dist=110.0))
  assert out.verify_state == nms.VERIFY_LIGHT


def test_each_stop_episode_gets_a_new_request_id():
  b = ModelSpeedBlend()
  v = 40 * MPH
  r1 = b.step(inp(v, -1.0, v_plan=stop_plan(v, 100.0))).verify_req
  for _ in range(int(1.5 / DT)):
    out = b.step(inp(v, 0.0))
  assert out.verify_req == 0 and out.verify_state == nms.VERIFY_NONE
  r2 = b.step(inp(v, -1.0, v_plan=stop_plan(v, 100.0))).verify_req
  assert r1 and r2 and r2 != r1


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
