"""NAPTurnModelEarlySlow (nap/turn_model/early_slow.py): the model's filtered braking may start the slowdown
for a sharp, low-speed turn; our curve ceiling stays the backstop (planner tests: controls/tests)."""
import itertools
import json
import math

import numpy as np
import pytest

from openpilot.selfdrive.controls.lib.curve_max_hold import curve_speed_for_curvature
from openpilot.selfdrive.nap.turn_model import early_slow as es
from openpilot.selfdrive.nap.turn_model.early_slow import (
  TurnEarlySlow, TurnInputs, plan_agrees, path_gate, turn_param_enabled,
)

DT = 0.05
TS = tuple(float(t) for t in np.arange(0.5, 9.5, 0.5))
T_PLAN = (0.0, 0.156, 0.625, 1.41, 2.5, 3.9, 5.6, 7.66, 10.0)


def _ks(radius):
  return tuple([1.0 / radius] * len(TS))


def _plan(v, drop=3.0):
  return tuple(max(0.0, v - drop * min(t, 4.0) / 4.0) for t in T_PLAN)


def _flat(v):
  return tuple([v] * len(T_PLAN))


def _inp(v=12.0, a_model=-1.2, radius=30.0, a_cmd=0.0, blocked="", plan=None, ks=None, ts=TS):
  return TurnInputs(dt=DT, v_ego=v, a_cmd=a_cmd, a_model=a_model, blocked=blocked, ts=ts,
                    ks=_ks(radius) if ks is None else ks, t_plan=T_PLAN, v_plan=_plan(v) if plan is None else plan)


def _run(mod, make, seconds):
  outs = []
  for i in range(int(seconds / DT)):
    outs.append(mod.step(make(i)))
  return outs


def _ceilings(outs):
  return [o.a_ceiling for o in outs]


class _P:
  def __init__(self, value=None, raises=False):
    self.value, self.raises = value, raises

  def get_bool(self, key):
    assert key == "NAPTurnModelEarlySlow"
    if self.raises:
      raise RuntimeError("no such key")
    return self.value


def test_param_is_on_by_default_and_only_an_explicit_zero_turns_it_off():
  assert es.PARAM_KEY == "NAPTurnModelEarlySlow"
  assert turn_param_enabled(_P(True)) is True
  assert turn_param_enabled(_P(False)) is False
  assert turn_param_enabled(_P(raises=True)) is True
  assert turn_param_enabled(_P(None)) is True


def test_param_key_is_declared_on_by_default():
  import pathlib
  hdr = (pathlib.Path(__file__).resolve().parents[4] / "common/nap_params_keys.h").read_text()
  assert '{"NAPTurnModelEarlySlow", {PERSISTENT, BOOL, "1"}}' in hdr


def test_straight_road_is_a_no_op_whatever_the_model_asks():
  mod = TurnEarlySlow()
  outs = _run(mod, lambda i: _inp(v=12.0, a_model=-2.0, ks=tuple([0.0] * len(TS))), 10.0)
  assert all(c is None for c in _ceilings(outs))
  assert all(o.state == es.STATE_IDLE for o in outs)


@pytest.mark.parametrize("radius", [150.0, 227.0, 400.0, 1000.0])
def test_a_gentle_or_highway_bend_is_not_a_tight_turn(radius):
  mod = TurnEarlySlow()
  outs = _run(mod, lambda i: _inp(v=14.0, a_model=-2.0, radius=radius), 10.0)
  assert all(c is None for c in _ceilings(outs))


def test_tight_threshold_is_100_m():
  assert path_gate(12.0, TS, _ks(100.0))[0]
  assert not path_gate(12.0, TS, _ks(101.0))[0]


def test_a_fast_car_is_not_gated():
  assert path_gate(es.V_MAX_MS, TS, _ks(30.0))[0]
  assert not path_gate(es.V_MAX_MS + 0.1, TS, _ks(30.0))[0]
  mod = TurnEarlySlow()
  outs = _run(mod, lambda i: _inp(v=25.0, a_model=-2.0, radius=30.0), 6.0)
  assert all(c is None for c in _ceilings(outs))


def test_a_crawl_that_asks_little_lateral_accel_is_not_gated():
  # 3 m/s on a 30 m radius is 0.3 m/s^2: nothing to slow for.
  assert not path_gate(3.0, TS, _ks(30.0))[0]
  assert path_gate(6.0, TS, _ks(30.0))[0]


def test_the_turn_beyond_the_horizon_does_not_gate():
  ts = tuple(float(t) for t in np.arange(0.5, 12.0, 0.5))
  ks = tuple(0.0 if t <= es.HORIZON_S else 1.0 / 30.0 for t in ts)
  assert not path_gate(12.0, ts, ks)[0]


def test_persist_gate_needs_the_braking_to_last_one_second():
  mod = TurnEarlySlow()
  n_steps = int(0.8 / DT)
  # af starts at the model value (primed), so the braking is "there" from the first frame.
  outs = [mod.step(_inp(a_model=-1.2)) for _ in range(n_steps)]
  assert all(o.a_ceiling is None for o in outs)
  outs = [mod.step(_inp(a_model=-1.2)) for _ in range(int(0.6 / DT))]
  assert any(o.a_ceiling is not None for o in outs)


def test_a_short_blip_of_braking_never_activates():
  def make(i):
    return _inp(a_model=-1.5 if (i % 60) in range(20, 30) else 0.2)  # 0.5 s on, 2.5 s off
  outs = _run(TurnEarlySlow(), make, 12.0)
  assert all(c is None for c in _ceilings(outs))


def test_a_mild_request_never_activates():
  mod = TurnEarlySlow()
  outs = _run(mod, lambda i: _inp(a_model=-0.45), 8.0)
  assert all(c is None for c in _ceilings(outs))


def test_braking_before_the_turn_is_seen_does_not_count_toward_the_persist_time():
  mod = TurnEarlySlow()
  flat = tuple([0.0] * len(TS))
  for _ in range(int(3.0 / DT)):  # 3 s of braking on a straight (a light, traffic)
    assert mod.step(_inp(a_model=-1.2, ks=flat)).a_ceiling is None
  first = None
  for i in range(int(2.0 / DT)):  # the turn appears: the 1 s clock starts now
    if mod.step(_inp(a_model=-1.2)).a_ceiling is not None:
      first = i * DT
      break
  assert first is not None and first >= es.ENTER_S - DT


def test_the_far_horizon_plan_alone_is_never_enough():
  mod = TurnEarlySlow()
  # The model's accel is flat but its 10 s plan dips: never an activation.
  far = (12.0, 12.0, 12.0, 12.0, 12.0, 12.0, 12.0, 12.0, 4.0)
  outs = _run(mod, lambda i: _inp(a_model=0.0, plan=far), 8.0)
  assert all(c is None for c in _ceilings(outs))
  # Braking accel with a plan that does not slow within 5.6 s (accel blip on its own): no activation either.
  outs = _run(TurnEarlySlow(), lambda i: _inp(a_model=-1.2, plan=far), 8.0)
  assert all(c is None for c in _ceilings(outs))
  assert not plan_agrees(12.0, T_PLAN, far)
  assert plan_agrees(12.0, T_PLAN, _plan(12.0))
  assert not plan_agrees(12.0, (), ())


@pytest.mark.parametrize("reason", ["lead", "gap_lock", "roundabout", "gas", "long_off"])
def test_lead_gap_lock_roundabout_gas_and_long_off_are_a_no_op(reason):
  mod = TurnEarlySlow()
  outs = _run(mod, lambda i: _inp(a_model=-1.5, blocked=reason), 8.0)
  assert all(c is None for c in _ceilings(outs))
  # Starts clean after the block: the persist clock restarts.
  mod = TurnEarlySlow()
  _run(mod, lambda i: _inp(a_model=-1.5), 3.0)
  assert mod.on
  mod.step(_inp(a_model=-1.5, blocked=reason))
  assert not mod.on and mod.ceiling is None and mod.t_on == 0.0


def test_no_limit_does_not_block_it():
  mod = TurnEarlySlow()
  outs = _run(mod, lambda i: _inp(a_model=-1.5, blocked="no_limit"), 4.0)
  assert any(c is not None for c in _ceilings(outs))


def test_a_lead_appearing_mid_turn_drops_the_ceiling_at_once():
  mod = TurnEarlySlow()
  _run(mod, lambda i: _inp(a_model=-1.5), 3.0)
  assert mod.ceiling is not None
  assert mod.step(_inp(a_model=-1.5, blocked="lead")).a_ceiling is None


def test_ceiling_is_bounded_in_decel_and_jerk_and_never_positive():
  mod = TurnEarlySlow()
  outs = _run(mod, lambda i: _inp(v=14.0, a_model=-3.0, a_cmd=0.3), 6.0)
  cs = [c for c in _ceilings(outs) if c is not None]
  assert cs
  assert min(cs) >= -es.A_MAX - 1e-9 and max(cs) <= 0.3 + 1e-9
  seq = [0.3 if c is None else c for c in _ceilings(outs)]
  assert max(a - b for a, b in itertools.pairwise(seq)) <= es.JERK_IN * DT + 1e-6  # falling
  # Command already below it: the ceiling does not come up above the command at entry.
  mod = TurnEarlySlow()
  for _ in range(int(3.0 / DT)):
    o = mod.step(_inp(a_model=-1.5, a_cmd=-0.2))
    if o.a_ceiling is not None:
      assert o.a_ceiling <= -0.2 + es.JERK_OUT * DT


def test_ceiling_never_takes_the_car_below_our_corner_speed():
  radius = 20.0
  v_corner = curve_speed_for_curvature(1.0 / radius)
  v = 14.0
  mod = TurnEarlySlow()
  lowest = v
  for _ in range(int(25.0 / DT)):
    o = mod.step(TurnInputs(dt=DT, v_ego=v, a_cmd=0.0, a_model=-1.5, ts=TS, ks=_ks(radius),
                            t_plan=T_PLAN, v_plan=_plan(v)))
    a = 0.0 if o.a_ceiling is None else o.a_ceiling
    v = max(0.0, v + a * DT)
    lowest = min(lowest, v)
  assert lowest < 14.0 - 2.0  # it did slow the car
  assert lowest >= v_corner - es.FLOOR_BAND_MS - 0.3
  assert o.v_floor == pytest.approx(v_corner)


def test_it_releases_when_the_path_straightens_ramping_up_at_the_jerk_limit():
  mod = TurnEarlySlow()
  _run(mod, lambda i: _inp(a_model=-1.5, v=13.0), 4.0)
  assert mod.ceiling is not None and mod.ceiling < -0.3
  flat = tuple([0.0] * len(TS))
  prev = mod.ceiling
  states = []
  for _ in range(int(3.0 / DT)):
    o = mod.step(_inp(a_model=-1.5, v=13.0, ks=flat))
    states.append(o.state)
    if o.a_ceiling is not None:
      assert o.a_ceiling - prev <= es.JERK_OUT * DT + 1e-9
      prev = o.a_ceiling
  assert es.STATE_RELEASE in states and states[-1] == es.STATE_IDLE and mod.ceiling is None


def test_a_second_turn_waits_for_its_own_persist_time():
  mod = TurnEarlySlow()
  _run(mod, lambda i: _inp(a_model=-1.5, v=13.0), 4.0)
  assert mod.on
  flat = tuple([0.0] * len(TS))
  _run(mod, lambda i: _inp(a_model=-1.5, v=13.0, ks=flat), 0.5)  # path straight for half a second
  assert not mod.on
  states = [mod.step(_inp(a_model=-1.5, v=13.0)).state for _ in range(int(0.9 / DT))]  # the next turn
  assert es.STATE_ON not in states  # the model is still braking, but the 1 s clock starts again
  states = [mod.step(_inp(a_model=-1.5, v=13.0)).state for _ in range(int(0.5 / DT))]
  assert es.STATE_ON in states


def test_it_releases_when_the_model_stops_braking():
  mod = TurnEarlySlow()
  _run(mod, lambda i: _inp(a_model=-1.5, v=13.0), 4.0)
  assert mod.on
  _run(mod, lambda i: _inp(a_model=0.2, v=13.0), 4.0)
  assert not mod.on and mod.ceiling is None


def test_garbage_inputs_never_raise():
  mod = TurnEarlySlow()
  for v, am, ks in ((math.nan, math.nan, (math.nan,) * len(TS)), (-5.0, math.inf, ()), (12.0, -1.0, (1.0,))):
    mod.step(TurnInputs(dt=DT, v_ego=v, a_cmd=0.0, a_model=am, ts=TS, ks=ks, t_plan=T_PLAN, v_plan=_flat(12.0)))
  mod.step(None)  # type: ignore[arg-type]
  assert mod.last.a_ceiling is None


def test_log_line_is_json_with_the_prefix():
  x = _inp()
  out = TurnEarlySlow().step(x)
  line = es.format_log_line(12.3, x, out, -0.5)
  assert line.startswith("napturnslow ")
  rec = json.loads(line[len("napturnslow "):])
  for key in ("t", "st", "v", "am", "af", "ceil", "cmd", "out", "kmax", "vf", "gate"):
    assert key in rec
