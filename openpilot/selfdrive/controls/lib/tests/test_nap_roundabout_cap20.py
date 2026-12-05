"""NAP roundabout 20 mph cap (NAPRoundaboutCap20): 4.0 m/s^2 only while the template steers a ring at <= 21 mph."""
import importlib.util
from pathlib import Path

import pytest

from openpilot.selfdrive.controls.lib import nap_roundabout_template as rbt
from openpilot.selfdrive.controls.lib.drive_helpers import MAX_LATERAL_ACCEL_NO_ROLL, clip_curvature
from openpilot.selfdrive.controls.lib.tests import rb_template_sim as S

REPO = Path(__file__).resolve().parents[4]
MPH = 0.44704


def _run(radius, v, cap=True, duration=45.0):
  ring = S.synthetic_ring(radius)
  core = rbt.RoundaboutTemplate(cap=cap)
  x, y, psi = S.approach_start(ring)
  res = S.run(core, ring, x, y, psi, duration, lambda t, x, y: v, S.ring_follower_model(ring))
  return core, res


def test_cap_is_the_minimum_for_20_mph_on_a_20_m_centerline():
  assert rbt.A_CAP == 4.0
  assert (20.0 * MPH) ** 2 / 20.0 == pytest.approx(4.0, abs=0.01)
  assert rbt.CAP_MAX_SPEED_MS == pytest.approx(21.0 * MPH)
  assert rbt.v_gate_cap(20.0) / MPH == pytest.approx(20.5, abs=0.01)       # capped at 20.5 mph
  assert rbt.v_gate_cap(17.4) / MPH == pytest.approx(19.66, abs=0.1)
  assert rbt.v_gate_cap(13.9) / MPH == pytest.approx(17.7, abs=0.1)
  assert rbt.v_gate(20.0) / MPH == pytest.approx(17.2, abs=0.2)             # stock gate unchanged


@pytest.mark.parametrize("radius", [14.0, 17.4, 20.0, 22.0, 30.0])
def test_20_mph_class_circulation_within_limits(radius):
  v = rbt.v_gate_cap(radius) - 0.2
  _core, res = _run(radius, v)
  assert any(res.active) and res.cap_frames > 0
  assert res.max_out_accel <= rbt.A_CAP + 1e-6
  assert res.max_out_jerk <= rbt.J_LIM + 1e-3
  assert res.max_rate_dps <= S.OPENDBC_RATE_DEG / 0.02 + 1e-6
  assert res.panda_violations == 0


def test_20_mph_on_a_20_m_ring_refuses_without_the_cap():
  _core, res = _run(20.0, 20.0 * MPH, cap=False, duration=20.0)
  assert "refused" in res.states() and "speed" in res.reasons and res.cap_frames == 0


def test_cap_off_is_identical_to_stock():
  _core, res = _run(20.0, rbt.v_gate(20.0) - 0.2, cap=False)
  assert any(res.active) and res.cap_frames == 0
  assert res.max_out_accel <= rbt.A_LIM + 1e-6


def test_cap_only_while_steering_and_at_or_under_21_mph():
  core = rbt.RoundaboutTemplate(cap=True)
  assert not core.cap_active                      # idle
  core.state, core.w, core.v = rbt.ACTIVE, 0.5, 9.0
  assert core.cap_active
  core.v = rbt.CAP_MAX_SPEED_MS + 0.01
  assert not core.cap_active
  core.v, core.state = 9.0, rbt.TAKEN
  assert not core.cap_active
  core.cap, core.state = False, rbt.ACTIVE
  assert not core.cap_active


def test_cap_aborts_above_21_mph():
  ring = S.synthetic_ring(20.0)
  core = rbt.RoundaboutTemplate(cap=True)
  x, y, psi = S.approach_start(ring)
  # speeding up mid-ring at 1.5 m/s^2 through 21 mph: the cap ends, opendbc brings the wheel back under the stock
  # limit at the jerk rate, and panda (stock again, v - 1 m/s margin) never sees a violation
  res = S.run(core, ring, x, y, psi, 40.0, lambda t, x, y: min(9.0 + 1.5 * max(t - 16.0, 0.0), 10.5),
              S.ring_follower_model(ring))
  assert any(res.active) and res.cap_frames > 0 and "speed" in res.reasons
  assert res.panda_violations == 0


def test_clip_curvature_raise_is_opt_in():
  v = 8.94
  k, lim = clip_curvature(v, 0.05, 0.05, 0.0)
  assert lim and k == pytest.approx(MAX_LATERAL_ACCEL_NO_ROLL / v ** 2)
  k, lim = clip_curvature(v, 0.05, 0.05, 0.0, rbt.A_CAP)
  assert not lim and k == pytest.approx(0.05)


class _Params:
  def __init__(self, tmpl, cap):
    self.tmpl, self.cap = tmpl, cap

  def get_bool(self, k):
    return {rbt.PARAM_ROUNDABOUT_TEMPLATE: self.tmpl, rbt.PARAM_ROUNDABOUT_CAP20: self.cap}.get(k, False)

  def get(self, k):
    return None


def test_hook_reads_the_toggle_and_reports_the_limit():
  for tmpl, cap, exp in ((True, True, True), (True, False, False), (False, True, False)):
    h = rbt.RoundaboutTemplateHook(True, _Params(tmpl, cap))
    h._read_toggle()
    assert h.core.cap is exp
    h.core.state, h.core.w, h.core.v = rbt.ACTIVE, 0.5, 8.0
    assert h.cap_active is (exp and tmpl)
    assert h.max_lat_accel_no_roll(3.0) == (4.0 if (exp and tmpl) else 3.0)
  assert not rbt.RoundaboutTemplateHook(False, _Params(True, True)).cap_active


def test_wiring():
  cd = (REPO / "selfdrive/controls/controlsd.py").read_text()
  assert "self.rb_template.max_lat_accel_no_roll(MAX_LATERAL_ACCEL_NO_ROLL)" in cd
  assert "CC.ringCapNAP = bool(CC.latActive and self.rb_template.cap_active)" in cd
  card = (REPO / "selfdrive/car/card.py").read_text()
  assert "can_sends.insert(0, self._preap_lat_yield_flag(CC))" in card
  assert "encode_yield_flag(on_rb, under, ring_cap=ring_cap)" in card
  assert "ringCapNAP @19 :Bool" in (REPO.parent / "opendbc_repo/opendbc/car/car.capnp").read_text()  # @18 taken upstream
  assert "ringTemplateCap @84 :Bool" in (REPO / "cereal/log.capnp").read_text()
  assert '{"NAPRoundaboutCap20", {PERSISTENT, BOOL, "1"}}' in (REPO / "common/nap_params_keys.h").read_text()
  cc = (REPO.parent / "opendbc_repo/opendbc/car/tesla/carcontroller.py").read_text()
  assert "self.ring_cap.apply(" in cc
  h = (REPO.parent / "opendbc_repo/opendbc/safety/modes/tesla_preap_tx.h").read_text()
  assert "preap_steer_angle_cmd_checks(desired_angle" in h


def test_replay_with_the_cap_has_no_violations():
  spec = importlib.util.spec_from_file_location("rb_template_replay", REPO / "tools/nap/rb_template_replay.py")
  RP = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(RP)
  for p in RP.load_passes():
    m = RP.replay_pass(p, ring_cap=True)
    assert m["panda_violations"] == 0, p["idx"]
    assert m["max_accel"] <= rbt.A_CAP + 1e-3 and m["max_jerk"] <= rbt.J_LIM + 1e-3, p["idx"]
    if p["idx"] in (117, 99, 75, 76, 100):
      assert "exited" in m["reasons"] and m["err_rms"] <= 3.0 and m["cap_frames"] > 0, p["idx"]
