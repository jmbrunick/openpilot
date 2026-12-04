"""Stop-sign approach on this car's regen-only longitudinal (tools/nap/stop_sign_regen_sim.py).

The pedal car has no friction brake path: the ceiling never asks past A_REGEN_LIMIT (inside
nap_conf REGEN_MAX), the approach is jerk-limited, reaches HANDOFF_V about HANDOFF_M before
the line, and past it the regen shortfall raises the existing max-regen prompt.
"""
import pytest

from openpilot.selfdrive.controls.lib import nap_model_speed as nms
from openpilot.selfdrive.controls.lib.nap_model_speed import MPH, NODE_STOP, regen_stop_target
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.tools.nap.stop_sign_regen_sim import approach


def test_regen_stop_target_is_regen_only_and_ends_at_the_handoff():
  for v in (3.0, 5.0, 10.0, 20.0, 30.0):
    for d in (0.0, 5.0, 20.0, 60.0, 200.0, 600.0):
      a = regen_stop_target(v, d)
      assert -nms.A_REGEN_LIMIT - 1e-9 <= a <= 0.0
  assert regen_stop_target(nms.HANDOFF_V - 0.1, 100.0) == nms.A_HANDOFF
  assert regen_stop_target(10.0, nms.HANDOFF_M) == nms.A_HANDOFF
  # constant decel that lands on HANDOFF_V at HANDOFF_M
  v, d = 15.0, 200.0
  a = regen_stop_target(v, d)
  assert v * v + 2 * a * (d - nms.HANDOFF_M) == pytest.approx(nms.HANDOFF_V ** 2)


@pytest.mark.parametrize("mph", [25, 35, 45, 55])
def test_map_led_approach_is_gentle_and_hands_off(mph):
  r = approach(mph)
  assert r["peak_ask"] >= -nms.A_REGEN_LIMIT - 1e-6            # never past the regen limit
  assert r["peak_decel"] >= -1.0                               # started in time: gentle
  assert r["peak_jerk"] <= nms.JERK_REGEN + 0.05
  assert r["v_handoff_mph"] == pytest.approx(nms.HANDOFF_V / MPH, abs=0.6)
  d_p, v_p = r["prompt"]                                       # the existing max-regen prompt shows ...
  assert 5.0 <= d_p <= nms.HANDOFF_M and v_p >= 4.4            # ... before the line, while above its 2 m/s gate
  assert r["v_line_mph"] < 2.0


def test_untrusted_match_without_map_lead_still_never_asks_past_regen():
  r = approach(45, map_lead=False)
  assert r["peak_ask"] >= -nms.A_REGEN_LIMIT - 1e-6


def test_map_lead_alone_floors_and_releases_without_model_intent():
  r = approach(45, model_intent=False)
  vs = [v for _, d, v, *_ in r["trace"]]
  assert min(vs) >= nms.MAP_LEAD_FLOOR_MPH * MPH - 0.3        # never below the floor without the model
  whys = [w for *_, w in r["trace"]]
  assert "map_approach" in whys and "handoff" not in whys and "map_stop" not in whys
  # once inside MAP_LEAD_GIVEUP_S with no intent it lets go (and never asks to stop)
  last = r["trace"][-1]
  assert last[5] != "map_approach"


def test_map_lead_is_off_without_the_trust_bit_and_resets_on_a_block():
  b = nms.ModelSpeedBlend()
  t = tuple(ModelConstants.T_IDXS)
  v = 20.0

  def step(**kw):
    return b.step(nms.BlendInputs(dt=0.05, v_ego=v, v_limit=v, a_cmd=0.0, a_model=0.0, t_plan=t,
                                  v_plan=tuple(v for _ in t), node_kind=NODE_STOP, node_dist=300.0, **kw))
  outs = [step(map_lead=False) for _ in range(40)]
  assert all(o.why != "map_approach" for o in outs)
  outs = [step(map_lead=True) for _ in range(40)]
  assert outs[-1].why == "map_approach" and outs[-1].a_ceiling < 0.0
  out = step(map_lead=True, blocked="lead")                    # lead follow (or gas, long off) wins
  assert out.a_ceiling is None and not b.ml_on
