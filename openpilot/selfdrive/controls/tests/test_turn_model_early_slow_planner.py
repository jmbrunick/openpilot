"""Planner wiring of NAPTurnModelEarlySlow (Pre-AP, with the NAPModelSpeed blend path).

On a sharp low-speed turn the model's filtered braking may start the slowdown (nap/turn_model/early_slow.py).
min() only; our curve ceiling stays the backstop; a lead, a gap lock, a roundabout, gas and long-off keep it off.
"""
import math

import numpy as np

from openpilot.selfdrive.controls.lib import longitudinal_planner as lp
from openpilot.selfdrive.controls.tests.test_curve_follow_planner import _arm_gap_lock
from openpilot.selfdrive.controls.tests.test_curve_preview import _bend_kappa
from openpilot.selfdrive.controls.tests.test_unified_lead_planner import _own_lead, _planner
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.nap.turn_model import early_slow as es

DT = 0.05
T = np.array(ModelConstants.T_IDXS)
TURN = (100.0, 25.0, 1.0 / 30.0)      # a 30 m radius turn 100 m (about 8 s) ahead
STRAIGHT = (1e6, 1.0, 0.0)


def _set_path(model, v, s0, bend, plan_drop=4.0):
  xs = (v * T).tolist()
  ks = [float(_bend_kappa(s0 + x, *bend)) for x in xs]
  vp = [float(max(0.5, v - plan_drop * min(float(t), 4.0) / 4.0)) for t in T]
  model.position.x = xs
  model.position.t = [float(t) for t in T]
  model.velocity.x = vp
  model.orientationRate.z = [k * p for k, p in zip(ks, vp, strict=True)]


def _drive(v, bend, n, *, on=True, a_model=-1.2, lead=None, gap=None, mpc_accel=0.0, plan_drop=4.0, setup=None):
  planner, inputs, params = _planner(v, accel=mpc_accel)
  params.model_speed = True
  planner._model_speed_on = True
  params.turn_slow = on
  planner._turn_slow_on = on
  cs = inputs["carState"]
  cs.enableLongControl = True
  cs.cruiseState.enabled = True
  cs.vCruise = (v + 8.0) * 3.6
  inputs["modelV2"].action.desiredAcceleration = float(a_model)
  if lead is not None:
    _own_lead(inputs, *lead)
  if gap is not None:
    _arm_gap_lock(planner, inputs, gap)
  if setup is not None:
    setup(planner, inputs)
  s = 0.0
  rows = []
  for _ in range(n):
    _set_path(inputs["modelV2"], v, s, bend, plan_drop)
    planner.update(inputs)
    t = planner._turn_slow
    rows.append((float(planner.output_a_target), float(planner.curve_preview_a),
                 math.nan if t.ceiling is None else float(t.ceiling), planner._gap_lock.gap_m is not None))
    s += v * DT
  return planner, rows



def test_straight_road_is_bit_identical_to_off():
  _, off = _drive(12.0, STRAIGHT, 200, on=False, a_model=-1.5)
  _, on = _drive(12.0, STRAIGHT, 200, on=True, a_model=-1.5)
  assert [r[0] for r in off] == [r[0] for r in on]
  assert all(math.isnan(r[2]) for r in on)


def test_a_highway_bend_is_bit_identical_to_off():
  highway = (60.0, 150.0, 1.0 / 250.0)
  _, off = _drive(14.0, highway, 200, on=False, a_model=-1.5)
  _, on = _drive(14.0, highway, 200, on=True, a_model=-1.5)
  assert [r[0] for r in off] == [r[0] for r in on]


def test_a_sharp_turn_slows_earlier_and_only_lowers_the_command():
  _, off = _drive(12.0, TURN, 160, on=False, a_model=-0.8)
  _, on = _drive(12.0, TURN, 160, on=True, a_model=-0.8)
  assert all(a[0] <= b[0] + 1e-9 for a, b in zip(on, off, strict=True))
  assert any(a[0] < b[0] - 0.05 for a, b in zip(on, off, strict=True))
  assert any(not math.isnan(r[2]) for r in on)


def test_bounded_decel_and_jerk():
  _, on = _drive(14.0, TURN, 240, on=True, a_model=-3.0)
  ceils = [r[2] for r in on if not math.isnan(r[2])]
  assert ceils and min(ceils) >= -es.A_MAX - 1e-9
  _, off = _drive(14.0, TURN, 240, on=False, a_model=-3.0)
  extra = [a[0] - b[0] for a, b in zip(on, off, strict=True)]
  assert min(extra) >= -es.A_MAX - 1e-9  # the turn module never adds more than its own ceiling


def test_the_curve_ceiling_is_still_the_backstop():
  # A gentle model request (-0.6) under a curve ceiling that asks more: wherever the curve term is the deeper
  # one, the command is the off command to the last bit, so the turn module adds nothing there.
  fast = (15.0, 25.0, 1.0 / 20.0)
  _, off = _drive(14.5, fast, 140, on=False, a_model=-0.6)
  _, on = _drive(14.5, fast, 140, on=True, a_model=-0.6)
  assert all(a[0] <= b[0] + 1e-9 for a, b in zip(on, off, strict=True))
  active = [(a, b) for a, b in zip(on, off, strict=True) if not math.isnan(a[2])]
  assert active
  deeper = [(a[0], b[0]) for a, b in active if b[0] < a[2] - 1e-6]
  assert deeper and all(x == y for x, y in deeper)


def test_a_live_lead_is_bit_identical_to_off():
  _, off = _drive(12.0, TURN, 200, on=False, lead=(45.0, 11.0))
  planner, on = _drive(12.0, TURN, 200, on=True, lead=(45.0, 11.0))
  assert [r[0] for r in off] == [r[0] for r in on]
  assert all(math.isnan(r[2]) for r in on)
  assert planner.model_blend_state == 4  # the blend itself is blocked too


def test_a_live_gap_lock_is_bit_identical_to_off():
  _, off = _drive(12.0, TURN, 200, on=False, gap=20.0)
  _, on = _drive(12.0, TURN, 200, on=True, gap=20.0)
  held = [i for i, r in enumerate(on) if r[3]]  # frames where the gap lock latch was still held
  assert len(held) >= 40
  assert all(off[i][0] == on[i][0] for i in held)
  assert all(math.isnan(on[i][2]) for i in held)


def test_gas_and_long_off_are_bit_identical_to_off():
  def gas(planner, inputs):
    inputs["carState"].gasPressed = True

  def long_off(planner, inputs):
    inputs["carState"].enableLongControl = False
  for setup in (gas, long_off):
    _, off = _drive(12.0, TURN, 160, on=False, setup=setup)
    _, on = _drive(12.0, TURN, 160, on=True, setup=setup)
    assert [r[0] for r in off] == [r[0] for r in on]
    assert all(math.isnan(r[2]) for r in on)


def test_off_switch_never_calls_the_module(monkeypatch):
  calls = []
  real = es.TurnEarlySlow.step

  def spy(self, x):
    calls.append(x)
    return real(self, x)
  monkeypatch.setattr(es.TurnEarlySlow, "step", spy)
  planner, _ = _drive(12.0, TURN, 120, on=False)
  assert not calls and not planner._model_blend_faulted
  _drive(12.0, TURN, 20, on=True)
  assert calls  # the spy sees the module when it is on


def test_turning_the_switch_off_mid_turn_clears_the_ceiling():
  planner, _ = _drive(12.0, TURN, 120, on=True)
  assert planner._turn_slow.ceiling is not None
  params_off = planner._params
  params_off.turn_slow = False
  planner._turn_slow_on = False
  out = planner._turn_early_slow(_Model(-1.0), 12.0, 0.0, 0.0, "", None, (), ())
  assert out == 0.0 and planner._turn_slow.ceiling is None and not planner._turn_slow.on


class _Action:
  def __init__(self, a):
    self.desiredAcceleration = a


class _Model:
  def __init__(self, a):
    self.action = _Action(a)


def test_log_line_goes_to_cloudlog_error(monkeypatch):
  lines = []
  monkeypatch.setattr(lp.cloudlog, "error", lambda msg, *a, **k: lines.append(msg))
  _drive(12.0, TURN, 160, on=True)
  ours = [m for m in lines if isinstance(m, str) and m.startswith("napturnslow ")]
  assert 12 <= len(ours) <= 18  # 8 s of frames at 2 Hz


def test_a_logging_exception_cannot_touch_the_command(monkeypatch):
  _, ok = _drive(12.0, TURN, 160, on=True)

  def boom(*a, **k):
    raise RuntimeError("log sink down")
  monkeypatch.setattr(lp, "turn_slow_log_line", boom)
  _, bad = _drive(12.0, TURN, 160, on=True)
  assert [r[0] for r in ok] == [r[0] for r in bad]


def test_the_param_is_read_every_cycle_without_touching_the_planner_flag():
  planner, inputs, params = _planner(12.0, accel=0.0)
  params.model_speed = True
  planner._model_speed_on = True
  cs = inputs["carState"]
  cs.enableLongControl = True
  cs.cruiseState.enabled = True
  cs.vCruise = 20.0 * 3.6
  inputs["modelV2"].action.desiredAcceleration = -1.2
  s = 0.0
  seen_on = False
  for k in range(240):
    if k == 100:
      assert planner._turn_slow.ceiling is not None
      seen_on = True
      params.turn_slow = False  # only the param changes, as when the off command is run on the comma
    _set_path(inputs["modelV2"], 12.0, s, TURN)
    planner.update(inputs)
    s += 12.0 * DT
    if k >= 100:
      assert planner._turn_slow.ceiling is None and not planner._turn_slow_on
  assert seen_on
