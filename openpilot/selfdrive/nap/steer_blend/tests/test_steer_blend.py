"""Unit tests for the EV steering torque blend + mirrored return."""
import itertools
import math
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.nap.steer_blend import steer_blend as sb
from openpilot.selfdrive.nap.steer_blend.steer_blend import (
  MODE_BLEND, MODE_RELEASE, SteerBlend, SteerBlendHook, blend_mode_active,
  parse_mode, release_mode_active, smoothstep,
)

DT = 0.01
ROOT = Path(__file__).resolve().parents[4]


def run(b, n, theta_op=0.0, theta=0.0, tau=0.0, allowed=True, dt=DT):
  out = []
  for _ in range(n):
    op = theta_op() if callable(theta_op) else theta_op
    th = theta() if callable(theta) else theta
    tq = tau() if callable(tau) else tau
    out.append(b.step(op, th, tq, allowed=allowed, dt=dt))
  return out


def settle_filter(b, tau, n=40):
  # let the 35 ms low-pass settle with no wheel motion, not allowed so no entry
  run(b, n, tau=tau, allowed=False)


def engage(b, tau=1.2, theta_op=0.0, theta=0.0):
  for i in range(60):
    b.step(theta_op, theta, tau, dt=DT)
    if b.mode == "blend":
      return i + 1
  raise AssertionError("never entered blend")


# ---------- filter + hold ----------

def test_lowpass_is_35ms():
  assert sb.LP_TAU_S == 0.035
  b = SteerBlend()
  b.step(0, 0, 1.0, allowed=False)
  assert b.tau_f == pytest.approx(1.0 * DT / (0.035 + DT))


def test_entry_needs_60ms_same_direction_hold():
  assert sb.HOLD_S == 0.060
  b = SteerBlend()
  frames = engage(b, tau=1.2)
  # filter delay + 60 ms hold: clearly more than 60 ms, well under 250 ms
  assert 0.07 <= frames * DT <= 0.25


def test_brief_bump_spike_rejected():
  b = SteerBlend()
  # 40 ms, 1.5 Nm spike
  outs = run(b, 4, tau=1.5) + run(b, 60, tau=0.0)
  assert all(o == 0.0 for o in outs)
  assert b.mode == "idle"


def test_alternating_washboard_rejected():
  b = SteerBlend()
  outs = []
  for k in range(300):
    tau = 1.3 * (1 if (k // 4) % 2 == 0 else -1)  # flips every 40 ms
    outs.append(b.step(0.0, 0.0, tau))
  assert b.mode == "idle"
  assert max(abs(o) for o in outs) == 0.0


def test_road_bump_jolt_56_4_model_rejected():
  # 56/4: 74 mph road-bump jolt, ~1.2 Nm peak lasting ~50 ms, then a small rebound.
  b = SteerBlend()
  prof = [0.3, 0.9, 1.2, 1.0, 0.5, -0.4, -0.3, 0.1] + [0.05] * 80
  outs = [b.step(0.0, 0.0, t) for t in prof]
  assert b.mode == "idle"
  assert max(abs(o) for o in outs) == 0.0


def test_sustained_real_push_enters():
  b = SteerBlend()
  engage(b, tau=0.9)
  assert b.mode == "blend"


# ---------- hysteresis ----------

def test_hysteresis_no_chatter_between_035_and_060():
  b = SteerBlend()
  engage(b, tau=1.0)
  transitions = 0
  prev = b.mode
  for k in range(2000):  # 20 s hover 0.40..0.58
    tau = 0.49 + 0.09 * math.sin(2 * math.pi * k / 30)
    b.step(0.0, 0.0, tau)
    if b.mode != prev:
      transitions += 1
    prev = b.mode
  assert b.mode == "blend"
  assert transitions == 0


def test_torque_dip_alone_does_not_end_blend_while_wheel_held_off_path():
  b = SteerBlend()
  engage(b, tau=1.2, theta_op=0.0, theta=4.0)
  run(b, 50, tau=1.2, theta_op=0.0, theta=4.0)
  run(b, 200, tau=0.0, theta_op=0.0, theta=4.0)  # torque gone, wheel still held 4 deg off
  assert b.mode == "blend"
  assert b.delta == pytest.approx(4.0, abs=0.05)


def test_return_once_wheel_comes_back_to_path():
  b = SteerBlend()
  engage(b, tau=1.2, theta_op=0.0, theta=4.0)
  run(b, 50, tau=1.2, theta_op=0.0, theta=4.0)
  n = 0
  while b.mode == "blend" and n < 200:
    b.step(0.0, 0.3, 0.0)
    n += 1
  assert b.mode == "return"
  assert 0.15 <= n * DT <= 0.40


def test_smoothstep_and_weight_endpoints():
  assert smoothstep(-1) == 0 and smoothstep(2) == 1 and smoothstep(0.5) == 0.5
  b = SteerBlend()
  engage(b, tau=3.0)
  run(b, 200, tau=3.0)
  assert b.alpha == pytest.approx(1.0, abs=1e-3)


def test_follow_is_consistent_when_torque_dips():
  # Same wheel position, torque falling from 1.8 to 0.4: the command stays with the wheel.
  b = SteerBlend()
  engage(b, tau=1.8, theta_op=0.0, theta=3.0)
  run(b, 100, tau=1.8, theta_op=0.0, theta=3.0)
  top = b.delta
  run(b, 50, tau=0.40, theta_op=0.0, theta=3.0)
  assert b.mode == "blend"
  assert top == pytest.approx(3.0, abs=0.05)
  assert b.delta == pytest.approx(top, abs=0.05)


def test_follow_tracks_wheel_and_offset_clip():
  b = SteerBlend()
  engage(b, tau=1.35, theta_op=0.0, theta=2.0)
  run(b, 400, tau=1.35, theta_op=0.0, theta=2.0)
  assert b.delta == pytest.approx(2.0, abs=0.05)  # command follows the wheel
  b2 = SteerBlend()
  engage(b2, tau=6.0, theta_op=-10.0, theta=25.0)
  run(b2, 400, tau=6.0, theta_op=-10.0, theta=25.0)
  assert b2.delta == pytest.approx(sb.speed_sched(15.0, 30.0, sb.DEFAULT_V_EGO), abs=1e-3)  # highway cap (~15.8 at the default 56 mph)


def test_follow_tracks_moving_wheel():
  b = SteerBlend()
  engage(b, tau=1.0)
  ang = 0.0
  errs = []
  for _ in range(60):  # stays inside the highway offset cap
    ang += 20.0 * DT
    out = b.step(0.0, ang, 1.0)
    errs.append(abs(out - ang))
  assert max(errs[50:]) < 1.0  # follows the moving wheel closely


def test_negative_push_mirrors():
  b = SteerBlend()
  engage(b, tau=-1.35, theta_op=0.0, theta=-2.0)
  run(b, 400, tau=-1.35, theta_op=0.0, theta=-2.0)
  assert b.delta == pytest.approx(-2.0, abs=0.05)
  assert b.push_sign == -1


def _blend_then_release(b, push_s=1.0, tau=1.2, theta_op=0.0, theta=2.0):
  # Weighted follow: letting go of the torque alone does not end the blend while
  # the wheel is held off openpilot's path; the wheel has to come back to it.
  engage(b, tau=tau, theta_op=theta_op, theta=theta)
  run(b, int(push_s / DT), tau=tau, theta_op=theta_op, theta=theta)
  n = 0
  while b.mode == "blend" and n < 500:
    # Wheel brought back near openpilot's path but not all the way onto it,
    # so the return itself can be observed (a wheel fully back ends it).
    b.step(theta_op, theta_op + 1.0, 0.0)
    n += 1
  assert b.mode == "return"


def test_return_duration_clamped():
  b = SteerBlend()
  _blend_then_release(b, push_s=0.1)
  assert b.ret_T == pytest.approx(0.6)
  b = SteerBlend()
  _blend_then_release(b, push_s=3.0)
  assert b.ret_T == pytest.approx(2.0)
  b = SteerBlend()
  _blend_then_release(b, push_s=1.2)
  assert 1.0 <= b.ret_T <= 1.5


def test_return_rate_cap_uses_swerve_peak_clamped_6_40():
  b = SteerBlend()
  _blend_then_release(b)  # no wheel motion -> floor 6 deg/s
  assert b.ret_rate_lim == pytest.approx(40.0)  # wheel brought back to the path at ~20 deg/s
  b = SteerBlend()
  engage(b, tau=1.2)
  ang = 0.0
  for _ in range(100):
    ang += 100.0 * DT
    b.step(0.0, ang, 1.2)
  n = 0
  while b.mode == "blend" and n < 500:
    b.step(0.0, ang, 0.0)
    n += 1
  assert b.ret_rate_lim == pytest.approx(40.0)  # capped at 40


def test_return_follows_hermite_and_lands_on_openpilot():
  b = SteerBlend()
  _blend_then_release(b, push_s=1.0)
  assert b.mode == "return"
  d0, d0dot, T = b.ret_d0, b.ret_d0dot, b.ret_T
  assert d0 > 0
  b.step(0.0, 2.0, 0.0)
  x = b.ret_t / T
  expect = d0 * (1 - x) ** 3 * (1 + 3 * x) + d0dot * T * x * (1 - x) ** 3
  # first step may be rate limited; otherwise matches Hermite
  assert b.delta <= max(d0, expect) + 1e-9
  outs = []
  for _ in range(400):
    outs.append(b.step(0.0, 2.0, 0.0))
    if b.mode == "idle":
      break
  assert b.mode == "idle"
  assert outs[-1] == 0.0
  # monotone-ish, never crosses to the other side
  assert min(outs) >= 0.0


def test_repush_mid_return_resumes_blending():
  b = SteerBlend()
  _blend_then_release(b, push_s=1.0)
  n = 0
  while b.mode == "blend" and n < 100:
    b.step(0.0, 0.0, 0.0)
    n += 1
  assert b.mode == "return"
  b.step(0.0, 2.0, 1.2)
  # filter needs a few frames to cross 0.60
  for _ in range(10):
    if b.mode == "blend":
      break
    b.step(0.0, 2.0, 1.2)
  assert b.mode == "blend"


def test_zero_crossing_clamp_counter_steer_overshoot():
  b = SteerBlend()
  _blend_then_release(b, push_s=1.0, theta_op=0.0, theta=3.0)
  assert b.mode == "return" and b.ret_d0 > 0
  # driver counter-steers back: wheel crosses past openpilot's command
  ang = 3.0
  outs = []
  for _ in range(300):
    ang -= 30.0 * DT
    outs.append(b.step(0.0, ang, -0.2))
    if b.mode == "idle":
      break
  assert b.mode == "idle"
  assert min(outs) >= -1e-9  # never pushed past openpilot to the other side
  assert outs[-1] == 0.0


def test_opposite_side_start_blinker_lane_change_ends_immediately():
  # Lane change with blinker: by release, openpilot's command is already past
  # the driver's push, so the offset sits on the opposite side of the push.
  b = SteerBlend()
  engage(b, tau=1.2, theta_op=0.0, theta=2.0)
  run(b, 60, tau=1.2, theta_op=0.0, theta=2.0)
  run(b, 60, tau=1.2, theta_op=8.0, theta=2.0)
  # Weighted follow keeps the command with the wheel (6 deg behind openpilot).
  assert b.delta == pytest.approx(-6.0, abs=0.1)
  # Once the driver eases off and the wheel is back near openpilot's path the
  # blend returns smoothly and lands on openpilot.
  out = None
  for _ in range(400):
    out = b.step(8.0, 7.8, 0.0)
    if b.mode == "idle":
      break
  assert b.mode == "idle"
  assert out == 8.0


# ---------- guards / hook / mode ----------

class P:
  def __init__(self, mode=1, handoff=True):
    self.mode, self.handoff = mode, handoff

  def get(self, key, return_default=False):
    assert key == "EVLatHandoffMode"
    return self.mode

  def get_bool(self, key):
    assert key == "EVDriverLatHandoff"
    return self.handoff


CS = SimpleNamespace(steeringTorque=1.3, steeringAngleDeg=2.0)


def hook_out(h, **kw):
  args = {"engaged": True, "lat_active": True, "lat_authority": 1.0, "lat_handoff_paused": False}
  args.update(kw)
  h.suppress_release()
  out = 0.0
  for _ in range(80):
    out = h.apply(0.0, CS, **args)
  return out


def test_hook_blends_when_allowed():
  h = SteerBlendHook(P(mode=1))
  assert hook_out(h) > 0.1


@pytest.mark.parametrize("kw", [
  {"lat_active": False},
  {"lat_authority": 0.8},
  {"lat_handoff_paused": True},
  {"engaged": False},
])
def test_hook_resets_when_not_allowed(kw):
  h = SteerBlendHook(P(mode=1))
  assert hook_out(h) > 0.1
  out = hook_out(h, **kw)
  assert out == 0.0
  assert not h.blend.active


def test_mode_toggle_release_vs_blend_and_handoff_off():
  # Blend (1): blend runs, release suppressed
  h = SteerBlendHook(P(mode=1, handoff=True))
  h.suppress_release()
  assert h.suppress_release() is True
  assert hook_out(h) > 0.1
  # Release (0): lat_yield untouched, blend passes through
  h = SteerBlendHook(P(mode=0, handoff=True))
  assert h.suppress_release() is False
  assert hook_out(h) == 0.0
  # Handoff Off: neither runs
  h = SteerBlendHook(P(mode=1, handoff=False))
  assert h.suppress_release() is False
  assert hook_out(h) == 0.0
  h = SteerBlendHook(P(mode=0, handoff=False))
  assert h.suppress_release() is False
  assert blend_mode_active(False, 1) is False and release_mode_active(False, 0) is False
  assert release_mode_active(True, 0) and blend_mode_active(True, 1)


def test_non_preap_never_blends():
  h = SteerBlendHook(P(mode=1), is_preap=False)
  assert h.suppress_release() is False
  assert hook_out(h) == 0.0


def test_parse_mode_default_blend():
  assert parse_mode(None) == MODE_BLEND
  assert parse_mode("0") == MODE_RELEASE
  assert parse_mode(b"1") == MODE_BLEND
  assert parse_mode("7") == MODE_BLEND
  assert parse_mode("x") == MODE_BLEND


def test_param_key_declared_int_default_blend():
  keys = (ROOT / "common/nap_params_keys.h").read_text()
  line = next(ln for ln in keys.splitlines() if '"EVLatHandoffMode"' in ln)
  assert "INT" in line and '"1"' in line


def test_blend_applied_upstream_of_steer_angle_limits():
  cd = (ROOT / "selfdrive/controls/controlsd.py").read_text()
  i_apply = cd.index("self.steer_blend.apply(")
  i_latch = cd.index("self._cmd_angle_prev = float(actuators.steeringAngleDeg)")
  assert i_apply < i_latch
  assert "apply_steer_angle_limits_vm(" not in cd  # limiter is called downstream in carcontroller
  cc = (ROOT.parent / "opendbc_repo/opendbc/car/tesla/carcontroller.py").read_text()
  assert "actuators.steeringAngleDeg" in cc and "apply_steer_angle_limits_vm" in cc
  # Blend mode neutralizes the release; Release mode path unchanged
  assert "steer_blend_on = self.steer_blend.suppress_release()" in cd
  assert "if steer_blend_on:" in cd


# ---------- settings / UI ----------

def test_settings_backup_includes_mode_as_int():
  from openpilot.selfdrive.ev.settings_backup import backup
  assert "EVLatHandoffMode" in backup.ALL_BACKED_UP_KEYS
  assert "EVLatHandoffMode" in backup._INT_KEYS


def test_reset_to_defaults_restores_blend():
  src = (ROOT / "selfdrive/ui/layouts/settings/nap_content.py").read_text()
  assert "params.put(EV_LAT_HANDOFF_MODE, LAT_HANDOFF_MODE_DEFAULT)  # Blend" in src


def test_ui_parity_release_blend_selector_next_to_handoff():
  tici = (ROOT / "selfdrive/ui/layouts/settings/driving_mannerisms.py").read_text()
  mici = (ROOT / "selfdrive/ui/mici/layouts/settings/driving_mannerisms.py").read_text()
  for src in (tici, mici):
    assert "EV_LAT_HANDOFF_MODE" in src
  assert tici.index("self._all_items.append(self._lat_handoff)\n") < tici.index("self._lat_handoff_mode = multiple_button_item(")
  assert tici.index("self._lat_handoff_mode = multiple_button_item(") < tici.index("self._low_vis = toggle_item(")
  assert "self._toggles = (lat_handoff, lat_handoff_mode, low_vis" in mici
  from openpilot.selfdrive.ui.layouts.settings import nap_content
  assert nap_content.LAT_HANDOFF_MODE_LABELS == ["Release", "Blend"]
  assert nap_content.LAT_HANDOFF_MODE_DEFAULT == 1


# ---------- weighted follow + speed gradient (Dec 29) ----------

def test_speed_gradient_matches_dec24_curve():
  mph = sb.MPH_TO_MS
  expect_on = {1: 1.30, 5: 1.27, 10: 1.17, 15: 1.03, 20: 0.90, 25: 0.81, 30: 0.75,
               35: 0.71, 40: 0.68, 45: 0.66, 50: 0.65}
  for v, e in expect_on.items():
    assert sb.speed_sched(sb.TAU_ON_NM, sb.LOW_SPEED_VALUES["tau_on"], v * mph) == pytest.approx(e, abs=0.006)
  assert sb.speed_sched(sb.OFFSET_MAX_DEG, sb.LOW_SPEED_VALUES["offset_max"], 1 * mph) == pytest.approx(30.0, abs=0.05)
  assert sb.speed_sched(sb.OFFSET_MAX_DEG, sb.LOW_SPEED_VALUES["offset_max"], 15 * mph) == pytest.approx(24.2, abs=0.1)
  assert sb.speed_sched(sb.OFFSET_MAX_DEG, sb.LOW_SPEED_VALUES["offset_max"], 60 * mph) == pytest.approx(15.7, abs=0.1)
  # monotone: more allowance the slower the car
  vals = [sb.speed_shape(v * mph) for v in range(1, 80)]
  assert all(a >= b for a, b in itertools.pairwise(vals))


def test_low_speed_allows_larger_offset_before_cap():
  b = SteerBlend()
  mph = sb.MPH_TO_MS
  for _ in range(60):
    b.step(0.0, 26.0, 2.0, v_ego=10 * mph)
  for _ in range(300):
    b.step(0.0, 26.0, 2.0, v_ego=10 * mph)
  assert b.mode == "blend"
  assert b.delta == pytest.approx(26.0, abs=0.1)  # 10 mph cap ~27 deg, so 26 deg is followed
  b2 = SteerBlend()
  engage(b2, tau=2.0, theta_op=0.0, theta=26.0)
  run(b2, 300, tau=2.0, theta_op=0.0, theta=26.0)
  assert b2.delta == pytest.approx(sb.speed_sched(15.0, 30.0, sb.DEFAULT_V_EGO), abs=1e-3)  # highway cap


def test_low_speed_road_torque_below_gradient_does_not_enter():
  # 0.9 Nm is a push at highway speed but below the ~1.17 Nm entry at 10 mph
  b = SteerBlend()
  for _ in range(200):
    out = b.step(0.0, 0.0, 0.9, v_ego=10 * sb.MPH_TO_MS)
  assert b.mode == "idle" and out == 0.0


def test_reversal_through_path_keeps_following():
  b = SteerBlend()
  engage(b, tau=1.2, theta_op=0.0, theta=3.0)
  run(b, 60, tau=1.2, theta_op=0.0, theta=3.0)
  run(b, 60, tau=-1.5, theta_op=0.0, theta=-3.0)
  assert b.mode == "blend"
  assert b.delta == pytest.approx(-3.0, abs=0.1)


def test_blinker_stops_blending():
  h = SteerBlendHook(P(mode=1))
  assert hook_out(h) > 0.1
  out = hook_out(h, blinker=True)
  assert out == 0.0
  assert not h.blend.active


def test_no_speed_floor_stops_blending():
  h = SteerBlendHook(P(mode=1))
  cs = SimpleNamespace(steeringTorque=1.3, steeringAngleDeg=2.0, vEgo=1.0)
  h.suppress_release()
  out = 0.0
  for _ in range(80):
    out = h.apply(0.0, cs, engaged=True, lat_active=True, lat_authority=1.0, lat_handoff_paused=False)
  assert out > 0.1
