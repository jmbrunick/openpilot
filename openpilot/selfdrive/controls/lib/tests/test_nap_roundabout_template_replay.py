"""NAP roundabout template replayed closed-loop on Justin's own passes (Dec 2 routes 34/35 + held-out passes).

Fixture: selfdrive/controls/lib/tests/data/rb_template_passes.json.gz (tools/nap/rb_template_fixtures.py).
Runner:  tools/nap/rb_template_replay.py (prints the full table; --offset N misplaces the mapped ring).
"""
import importlib.util
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[4]
_spec = importlib.util.spec_from_file_location("rb_template_replay", REPO / "tools/nap/rb_template_replay.py")
RP = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(RP)

PASSES = {p["idx"]: p for p in RP.load_passes()}
DEC2 = [117, 99, 75, 76, 100, 118]
REFUSE = {55: "multi_lane", 56: "multi_lane", 57: "multi_lane", 81: "gps"}
# path error RMS vs his line (m) at the template's speed gate; measured 0.8-2.6 on the Dec 2 passes
DEC2_RMS_MAX = 3.0
ALL_RMS_MAX = 5.5


@pytest.fixture(scope="module")
def results():
  return {i: RP.replay_pass(p) for i, p in PASSES.items()}


def test_fixture_has_the_dec2_and_held_out_passes():
  assert set(DEC2) <= set(PASSES)
  assert {p["set"] for p in PASSES.values()} >= {"dec2", "held_out"}


@pytest.mark.parametrize("idx", sorted(PASSES))
def test_limits_hold_on_every_pass(results, idx):
  m = results[idx]
  assert m["panda_violations"] == 0
  assert m["max_accel"] <= 3.0 + 1e-3
  assert m["max_jerk"] <= 3.4 + 1e-3


@pytest.mark.parametrize("idx", sorted(REFUSE))
def test_refuses_multi_lane_and_bad_gps_rings(results, idx):
  m = results[idx]
  assert "refused" in m["states"] and "active" not in m["states"]
  assert REFUSE[idx] in m["reasons"]


@pytest.mark.parametrize("idx", DEC2)
def test_dec2_passes_follow_his_line(results, idx):
  m = results[idx]
  assert "active" in m["states"] and "exited" in m["reasons"]
  assert m["err_rms"] is not None and m["err_rms"] <= DEC2_RMS_MAX


def test_active_passes_stay_near_his_line_and_mostly_take_his_exit(results):
  act = [m for i, m in results.items() if i not in REFUSE]
  assert all(m["err_rms"] is not None and m["err_rms"] <= ALL_RMS_MAX for m in act)
  ok = [m for m in act if m["exit_ok"]]
  assert len(ok) >= len(act) - 2


def test_as_driven_speeds_refuse_for_speed():
  # he commits at 17-28 mph; every gate is 14-18 mph, so as driven the template refuses instead of over-speeding
  for i in DEC2:
    m = RP.replay_pass(PASSES[i], cap_speed=False)
    assert "active" not in m["states"] and "speed" in m["reasons"]
