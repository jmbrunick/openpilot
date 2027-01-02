"""Unit tests for the EV steering torque blend + gentle return."""
import itertools
import math
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.nap.steer_blend import steer_blend as sb
from openpilot.selfdrive.nap.steer_blend.steer_blend import (
  MODE_BLEND, MODE_RELEASE, SteerBlend, SteerBlendHook, parse_mode,
)

DT = 0.01
ROOT = Path(__file__).resolve().parents[4]


def run(b, n, theta_op=0.0, theta=0.0, tau=0.0, allowed=True, dt=DT, v_ego=None):
  out = []
  for _ in range(n):
    op = theta_op() if callable(theta_op) else theta_op
    th = theta() if callable(theta) else theta
    tq = tau() if callable(tau) else tau
    out.append(b.step(op, th, tq, allowed=allowed, dt=dt, v_ego=v_ego))
  return out


def engage(b, tau=1.2, theta_op=0.0, theta=0.0, v_ego=None):
  for i in range(60):
    b.step(theta_op, theta, tau, dt=DT, v_ego=v_ego)
    if b.mode == "blend":
      return i + 1
  raise AssertionError("never entered blend")


# ---------- filter + hold ----------

def test_lowpass_is_18ms():
  assert sb.LP_TAU_S == 0.018
  b = SteerBlend()
  b.step(0, 0, 1.0, allowed=False)
  assert b.tau_f == pytest.approx(1.0 * DT / (0.018 + DT))


def test_entry_needs_40ms_same_direction_hold():
  assert sb.HOLD_S == 0.040
  b = SteerBlend()
  frames = engage(b, tau=1.2)
  assert 0.04 <= frames * DT <= 0.20


def test_brief_bump_spike_rejected():
  b = SteerBlend()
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


def test_sustained_real_push_enters_lightly_at_all_speeds():
  for mph in (8, 20, 60):
    b = SteerBlend()
    engage(b, tau=0.85, v_ego=mph * sb.MPH_TO_MS)
    assert b.mode == "blend"


# ---------- hysteresis + hands-off return from ANY offset ----------

def test_hysteresis_no_chatter_between_hold_and_on():
  b = SteerBlend()
  engage(b, tau=1.0)
  transitions = 0
  prev = b.mode
  for k in range(200):  # 2.0 s hover between tau_hold and tau_on (inside 2.5 s backstop)
    tau = 0.435 + 0.085 * math.sin(2 * math.pi * k / 30)
    b.step(0.0, 0.0, tau)
    if b.mode != prev:
      transitions += 1
    prev = b.mode
  assert b.mode == "blend"
  assert transitions == 0


def test_brief_torque_dip_does_not_fade_while_holding_off_path():
  b = SteerBlend()
  v = 60 * sb.MPH_TO_MS
  engage(b, tau=1.4, theta_op=0.0, theta=6.0, v_ego=v)
  run(b, 60, tau=1.4, theta_op=0.0, theta=6.0, v_ego=v)
  # 0.25 s dip (< quiet_hold ~0.36 s) stays blended with wheel angle, no fade
  run(b, 25, tau=0.1, theta_op=0.0, theta=6.0, v_ego=v)
  assert b.mode == "blend"
  assert b.delta == pytest.approx(6.0, abs=0.15)


def test_hands_off_far_off_path_returns_gently_at_low_and_highway_speed():
  # Closed-loop: wheel tracks command with 50 ms lag when hands are off.
  for mph, start_deg in ((10, 35.0), (60, 8.0)):
    b = SteerBlend()
    v = mph * sb.MPH_TO_MS
    th = 0.0
    for i in range(80):
      th = start_deg * (i + 1) / 80
      cmd = b.step(0.0, th, 1.5, v_ego=v)
    for _ in range(30):
      cmd = b.step(0.0, th, 1.0, v_ego=v)
    assert b.mode == "blend"
    assert abs(cmd - start_deg) < 2.0
    # Hands off (tau = 0): must enter return and bring wheel smoothly back to 0.
    saw_return = False
    for _ in range(600):
      cmd = b.step(0.0, th, 0.0, v_ego=v)
      th += (cmd - th) * (DT / 0.05)
      if b.mode == "return":
        saw_return = True
    assert saw_return
    assert b.mode == "idle"
    assert abs(th) < 0.5


def test_return_starts_sooner_once_wheel_comes_back_near_path():
  b = SteerBlend()
  engage(b, tau=1.2, theta_op=0.0, theta=4.0)
  run(b, 50, tau=1.2, theta_op=0.0, theta=4.0)
  n = 0
  while b.mode == "blend" and n < 200:
    b.step(0.0, 0.3, 0.0)
    n += 1
  assert b.mode == "return"
  assert 0.15 <= n * DT <= 0.35


# ---------- follow + modest lead + speed-scheduled cap ----------

def test_follow_tracks_wheel_with_modest_lead_and_highway_cap():
  b = SteerBlend()
  engage(b, tau=1.35, theta_op=0.0, theta=2.0)
  run(b, 200, tau=1.35, theta_op=0.0, theta=2.0)
  # Command tracks wheel + modest torque lead (0.6 * (1.35 - 0.30) = +0.63 deg)
  assert 2.3 <= b.delta <= 2.7
  # Highway cap stays bounded near 15-17 deg (DEFAULT_V_EGO = 25 m/s ~ 56 mph)
  b2 = SteerBlend()
  engage(b2, tau=4.0, theta_op=-10.0, theta=25.0)
  run(b2, 300, tau=4.0, theta_op=-10.0, theta=25.0)
  cap = sb.offset_cap_deg(sb.DEFAULT_V_EGO)
  assert b2.delta == pytest.approx(cap, abs=0.05)


def test_modest_lead_reduces_drag_on_fast_turn():
  b = SteerBlend()
  v = 15 * sb.MPH_TO_MS
  th = 0.0
  drags = []
  for _ in range(16):  # stays inside 15 mph cap (36.4 deg)
    th += 200.0 * DT
    out = b.step(0.0, th, 2.0, v_ego=v)
    if b.mode == "blend":
      drags.append(th - out)
  # Pure 40 ms lag at 200 deg/s would drag ~8-10 deg; lead keeps steady drag small.
  assert len(drags) >= 6
  assert sum(drags[-6:]) / 6 < 2.0


def test_negative_push_mirrors():
  b = SteerBlend()
  engage(b, tau=-1.35, theta_op=0.0, theta=-2.0)
  run(b, 200, tau=-1.35, theta_op=0.0, theta=-2.0)
  assert -2.7 <= b.delta <= -2.3
  assert b.push_sign == -1


def test_accelerating_out_of_turn_shrinks_cap_gently():
  b = SteerBlend()
  mph = sb.MPH_TO_MS
  engage(b, tau=1.5, theta_op=0.0, theta=0.0, v_ego=10 * mph)
  run(b, 80, tau=1.0, theta_op=0.0, theta=38.0, v_ego=10 * mph)
  assert b.delta > 35.0
  prev = b.delta
  max_rate = 0.0
  for i in range(400):
    v = (10.0 + 35.0 * i / 400) * mph
    b.step(0.0, 38.0, 1.0, v_ego=v)
    max_rate = max(max_rate, abs(b.delta - prev) / DT)
    prev = b.delta
  for _ in range(300):
    b.step(0.0, 38.0, 1.0, v_ego=45 * mph)
    max_rate = max(max_rate, abs(b.delta - prev) / DT)
    prev = b.delta
  assert max_rate <= sb.return_rate_deg_s(10 * mph) + 1.0
  assert b.delta == pytest.approx(sb.offset_cap_deg(45 * mph), abs=0.2)


# ---------- gentle return ----------

def _blend_then_release(b, push_s=1.0, tau=1.2, theta_op=0.0, theta=4.0, v_ego=None):
  engage(b, tau=tau, theta_op=theta_op, theta=theta, v_ego=v_ego)
  run(b, int(push_s / DT), tau=tau, theta_op=theta_op, theta=theta, v_ego=v_ego)
  n = 0
  while b.mode == "blend" and n < 200:
    b.step(theta_op, theta, 0.0, v_ego=v_ego)
    n += 1
  assert b.mode == "return"


def test_return_duration_and_rate_scale_with_speed_and_offset():
  b_small = SteerBlend()
  _blend_then_release(b_small, theta=2.0, v_ego=60 * sb.MPH_TO_MS)
  assert b_small.ret_T == pytest.approx(sb.RETURN_T_MIN_S)
  assert b_small.ret_rate_lim == pytest.approx(
    sb.return_rate_deg_s(60 * sb.MPH_TO_MS), abs=0.1)

  b_big = SteerBlend()
  engage(b_big, tau=1.2, theta_op=0.0, theta=0.0, v_ego=10 * sb.MPH_TO_MS)
  run(b_big, 100, tau=1.2, theta_op=0.0, theta=35.0, v_ego=10 * sb.MPH_TO_MS)
  n = 0
  while b_big.mode == "blend" and n < 200:
    b_big.step(0.0, 35.0, 0.0, v_ego=10 * sb.MPH_TO_MS)
    n += 1
  assert b_big.mode == "return"
  assert b_big.ret_T > b_small.ret_T
  assert b_big.ret_rate_lim > b_small.ret_rate_lim


def test_return_follows_hermite_and_lands_on_openpilot():
  b = SteerBlend()
  _blend_then_release(b, push_s=1.0, theta=6.0, v_ego=60 * sb.MPH_TO_MS)
  assert b.mode == "return" and b.ret_d0 > 0
  outs = []
  th = 6.0
  for _ in range(400):
    out = b.step(0.0, th, 0.0, v_ego=60 * sb.MPH_TO_MS)
    th += (out - th) * (DT / 0.05)
    outs.append(out)
    if b.mode == "idle":
      break
  assert b.mode == "idle"
  assert outs[-1] == 0.0
  assert min(outs) >= 0.0


def test_repush_mid_return_resumes_blending_without_jump():
  b = SteerBlend()
  _blend_then_release(b, push_s=1.0, theta=6.0)
  for _ in range(15):
    b.step(0.0, 6.0, 0.0)
  assert b.mode == "return"
  before = b.delta
  for _ in range(10):
    if b.mode == "blend":
      break
    b.step(0.0, 6.0, 1.2)
  assert b.mode == "blend"
  assert abs(b.delta - before) < 1.5


def test_zero_crossing_clamp_counter_steer_overshoot():
  b = SteerBlend()
  _blend_then_release(b, push_s=1.0, theta_op=0.0, theta=4.0)
  assert b.mode == "return" and b.ret_d0 > 0
  ang = 4.0
  outs = []
  for _ in range(300):
    ang -= 30.0 * DT
    outs.append(b.step(0.0, ang, -0.2))
    if b.mode == "idle":
      break
  assert b.mode == "idle"
  assert min(outs) >= -1e-9
  assert outs[-1] == 0.0


def test_opposite_side_return_lands_on_openpilot():
  b = SteerBlend()
  engage(b, tau=1.2, theta_op=0.0, theta=2.0)
  run(b, 60, tau=1.2, theta_op=0.0, theta=2.0)
  run(b, 60, tau=1.2, theta_op=8.0, theta=2.0)
  assert b.delta < 0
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
  h = SteerBlendHook(P(mode=1, handoff=True))
  assert h.suppress_release() is True
  assert hook_out(h) > 0.1
  h = SteerBlendHook(P(mode=0, handoff=True))
  assert h.suppress_release() is False
  assert hook_out(h) == 0.0
  h = SteerBlendHook(P(mode=1, handoff=False))
  assert h.suppress_release() is False
  assert hook_out(h) == 0.0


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
  assert "apply_steer_angle_limits_vm(" not in cd
  cc = (ROOT.parent / "opendbc_repo/opendbc/car/tesla/carcontroller.py").read_text()
  assert "actuators.steeringAngleDeg" in cc and "apply_steer_angle_limits_vm" in cc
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


# ---------- speed gradient + reversal ----------

def test_speed_gradient_monotone_and_bounds():
  mph = sb.MPH_TO_MS
  sens = [sb.road_sensitivity(v * mph)[0] for v in range(1, 80)]
  weights = [sb.speed_weight(v * mph) for v in range(1, 80)]
  assert all(a >= b for a, b in itertools.pairwise(sens))
  assert all(a >= b for a, b in itertools.pairwise(weights))
  assert sb.offset_cap_deg(1 * mph) == pytest.approx(55.0, abs=0.5)
  assert sb.offset_cap_deg(15 * mph) > sb.offset_cap_deg(60 * mph)
  assert 13.0 <= sb.offset_cap_deg(60 * mph) <= 18.0


def test_low_speed_allows_larger_offset_than_highway():
  mph = sb.MPH_TO_MS
  b_low = SteerBlend()
  engage(b_low, tau=1.5, theta_op=0.0, theta=0.0, v_ego=10 * mph)
  run(b_low, 200, tau=1.5, theta_op=0.0, theta=35.0, v_ego=10 * mph)
  assert b_low.delta == pytest.approx(35.6, abs=0.5)
  b_hi = SteerBlend()
  engage(b_hi, tau=1.5, theta_op=0.0, theta=35.0, v_ego=60 * mph)
  run(b_hi, 200, tau=1.5, theta_op=0.0, theta=35.0, v_ego=60 * mph)
  assert b_hi.delta == pytest.approx(sb.offset_cap_deg(60 * mph), abs=0.1)


def test_reversal_through_path_keeps_following():
  b = SteerBlend()
  engage(b, tau=1.2, theta_op=0.0, theta=3.0)
  run(b, 60, tau=1.2, theta_op=0.0, theta=3.0)
  run(b, 60, tau=-1.5, theta_op=0.0, theta=-3.0)
  assert b.mode == "blend"
  assert b.delta < -3.0


def test_no_speed_floor_stops_blending():
  h = SteerBlendHook(P(mode=1))
  cs = SimpleNamespace(steeringTorque=1.0, steeringAngleDeg=2.0, vEgo=1.0)
  h.suppress_release()
  out = 0.0
  for _ in range(80):
    out = h.apply(0.0, cs, engaged=True, lat_active=True, lat_authority=1.0, lat_handoff_paused=False)
  assert out > 0.1


def test_near_zero_resistance_active_turn_does_not_prematurely_return():
  b = SteerBlend()
  v = 15 * sb.MPH_TO_MS
  engage(b, tau=0.8, theta_op=0.0, theta=2.0, v_ego=v)
  th = 2.0
  for _ in range(100):  # 1.0 s of smooth low-torque turning (> quiet_hold)
    th += 15.0 * DT
    b.step(0.0, th, 0.15, v_ego=v)
  assert b.mode == "blend"
  for _ in range(80):
    b.step(0.0, th, 0.0, v_ego=v)
    if b.mode == "return":
      break
  assert b.mode == "return"


def test_gravel_chatter_filtered_without_raising_threshold():
  # Rapid alternating / impulsive gravel chatter up to 1.4 Nm stays idle.
  b = SteerBlend()
  pattern = [1.2, 1.4, -0.9, -1.1, 0.8, -0.6, 1.3, 1.1, -1.2, 0.2] * 30
  outs = [b.step(0.0, 0.0, t) for t in pattern]
  assert b.mode == "idle"
  assert max(abs(o) for o in outs) == 0.0


def test_zero_torque_hold_does_not_drift_or_wind_up_from_sensor_bias():
  # Residual +0.06 Nm sensor bias inside the 0.10 Nm presence deadband must neither
  # drift the held offset nor prevent hands-off gentle return.
  b = SteerBlend()
  v = 60 * sb.MPH_TO_MS
  th = 0.0
  for i in range(60):
    th = 6.0 * (i + 1) / 60
    cmd = b.step(0.0, th, 1.4, v_ego=v)
  # Stop pushing: residual +0.06 Nm sensor bias remains.
  # Let the filter settle into the deadband, then verify zero drift.
  for _ in range(10):
    cmd = b.step(0.0, th, 0.06, v_ego=v)
    th += (cmd - th) * (DT / 0.05)
  hold_start = cmd
  for _ in range(20):
    cmd = b.step(0.0, th, 0.06, v_ego=v)
    th += (cmd - th) * (DT / 0.05)
    assert abs(cmd - hold_start) < 0.3
  # Continuing hands-off with +0.06 Nm bias must still enter return and center cleanly.
  for _ in range(550):
    cmd = b.step(0.0, th, 0.06, v_ego=v)
    th += (cmd - th) * (DT / 0.05)
  assert b.mode == "idle"
  assert abs(th) < 0.5


def test_dynamic_entry_rises_during_fast_op_turn_in_and_stays_light_on_straight():
  v = 10 * sb.MPH_TO_MS
  # Straight/steady at 10 mph: 0.85 Nm enters lightly.
  b_str = SteerBlend()
  engage(b_str, tau=0.85, theta_op=0.0, theta=0.0, v_ego=v)
  assert b_str.mode == "blend"

  # Fast OP turn-in at 10 mph (des_rate = -60 deg/s, wheel lags by +12 deg):
  # 1.25 Nm hands-off torsion-bar ringing must NOT falsely enter blend.
  b_turn = SteerBlend()
  op = 0.0
  for _ in range(30):
    op -= 60.0 * DT
    b_turn.step(op, op + 12.0, 1.25, v_ego=v)
  assert b_turn.mode == "idle"


def test_quantized_wheel_angle_does_not_block_hands_off_exit():
  b = SteerBlend()
  v = 12 * sb.MPH_TO_MS
  engage(b, tau=1.2, theta_op=0.0, theta=0.0, v_ego=v)
  run(b, 40, tau=1.2, theta_op=0.0, theta=15.0, v_ego=v)
  # Hands off with 0.1 deg quantized jitter every frame (10 deg/s raw, <2 deg/s filtered)
  # and 0.06 Nm residual sensor noise (< TAU_PRESENCE_NM = 0.10 Nm).
  for i in range(120):
    th = 15.0 + (0.1 if i % 2 else 0.0)
    b.step(0.0, th, 0.06, v_ego=v)
    if b.mode == "return":
      break
  assert b.mode == "return"


def test_backstop_returns_even_under_persistent_low_speed_residual_torque():
  b = SteerBlend()
  v = 10 * sb.MPH_TO_MS
  engage(b, tau=1.2, theta_op=0.0, theta=0.0, v_ego=v)
  run(b, 40, tau=1.2, theta_op=0.0, theta=20.0, v_ego=v)
  # Residual 0.65 Nm (above tau_hold ~0.50, below dynamic tau_on ~0.80): must hit 2.5 s backstop.
  for _ in range(300):
    b.step(0.0, 20.0, 0.65, v_ego=v)
    if b.mode == "return":
      break
  assert b.mode == "return"


def test_return_reentry_requires_persistence_buffer():
  b = SteerBlend()
  v = 60 * sb.MPH_TO_MS
  _blend_then_release(b, theta=6.0, v_ego=v)
  assert b.mode == "return"
  # Brief 40 ms torque spike during return (< 70 ms HOLD_S) must NOT restart blend.
  for _ in range(4):
    b.step(0.0, 6.0, 1.0, v_ego=v)
  assert b.mode == "return"
  # Sustained >= 70 ms driver push DOES resume blend.
  for _ in range(15):
    b.step(0.0, 6.0, 1.2, v_ego=v)
  assert b.mode == "blend"


def test_return_does_not_snap_to_rack_lag():
  b = SteerBlend()
  v = 60 * sb.MPH_TO_MS
  _blend_then_release(b, theta=10.0, v_ego=v)
  assert b.mode == "return"
  # Even if measured wheel suddenly reads 0.0 deg, return must stay rate-limited (no snap).
  prev = b.delta
  out = b.step(0.0, 0.0, 0.0, v_ego=v)
  assert abs(out - prev) <= b.ret_rate_lim * DT + 1e-6
  assert b.mode == "return"


def test_driver_push_does_not_raise_dynamic_threshold():
  v = 10 * sb.MPH_TO_MS
  # Straight OP command: even if wheel is 15 deg off path, lag_behind is 0 so tau_on stays at base.
  t0 = sb.dynamic_tau_on(0.0, 0.0, v)
  t_push = sb.dynamic_tau_on(15.0, 0.0, v)
  assert t_push == pytest.approx(t0)
  # OP turning left (+40 deg/s): pushing further left (+15 deg) does not add lag_behind,
  # while wheel trailing behind (-15 deg) DOES raise the dynamic floor.
  t_same = sb.dynamic_tau_on(15.0, 40.0, v)
  t_lag = sb.dynamic_tau_on(-15.0, 40.0, v)
  assert t_lag > t_same


def test_marginal_100ms_highway_bump_rejected_by_impulse():
  b = SteerBlend()
  v = 60 * sb.MPH_TO_MS
  # 100 ms bump hovering at 0.64 Nm (~0.08 Nm above highway tau_on -> ~0.006 Nm*s < 0.015).
  for _ in range(10):
    b.step(0.0, 0.0, 0.64, v_ego=v)
  assert b.mode == "idle"


# ---------- admittance follow & zero overshoot ----------

def test_admittance_scales_with_driver_torque():
  mph = sb.MPH_TO_MS
  b_light = SteerBlend()
  b_firm = SteerBlend()
  engage(b_light, tau=0.8, theta_op=0.0, theta=0.0, v_ego=35 * mph)
  engage(b_firm, tau=1.6, theta_op=0.0, theta=0.0, v_ego=35 * mph)
  for _ in range(5):
    o_light = b_light.step(0.0, 0.0, 0.8, v_ego=35 * mph)
    o_firm = b_firm.step(0.0, 0.0, 1.6, v_ego=35 * mph)
  assert o_firm > o_light > 0.0
  margin_max = sb.lead_margin_max_deg(35 * mph)
  assert o_light <= margin_max + 1e-6
  assert o_firm <= margin_max + 1e-6


def test_admittance_zero_overshoot_when_driver_eases():
  mph = sb.MPH_TO_MS
  b = SteerBlend()
  engage(b, tau=1.5, theta_op=0.0, theta=0.0, v_ego=55 * mph)
  for k in range(1, 21):
    b.step(0.0, 5.0 * k / 20.0, 1.5, v_ego=55 * mph)
  max_cmd_after_ease = -1e9
  for _ in range(30):
    c = b.step(0.0, 5.0, 0.0, v_ego=55 * mph)
    max_cmd_after_ease = max(max_cmd_after_ease, c)
  assert max_cmd_after_ease <= 5.0 + sb.lead_margin_max_deg(55 * mph) + 1e-6
  assert abs(b.delta - 5.0) <= 0.15


def test_admittance_never_leads_past_margin_cap_even_during_fast_turn():
  mph = sb.MPH_TO_MS
  for speed_mph in (10.0, 30.0, 65.0):
    b = SteerBlend()
    v = speed_mph * mph
    margin_max = sb.lead_margin_max_deg(v)
    engage(b, tau=2.2, theta_op=0.0, theta=0.0, v_ego=v)
    theta = 0.0
    for _ in range(50):
      theta += 0.6  # 60 deg/s fast turn
      cmd = b.step(0.0, theta, 2.2, v_ego=v)
      assert cmd - theta <= margin_max + 1e-6


# ---------- unified road-physics & VehicleModel scaling ----------

def test_unified_vehicle_model_scales_all_motion_quantities():
  v = 35 * sb.MPH_TO_MS
  vm_stock = SimpleNamespace(sR=15.0, curvature_factor=lambda u: 1.0 / ((1.0 + 0.000567 * u * u) * 2.96))
  vm_quick = SimpleNamespace(sR=12.0, curvature_factor=lambda u: 1.0 / ((1.0 + 0.000567 * u * u) * 2.96))
  ratio = 12.0 / 15.0
  assert sb.admittance_gain_deg_s_nm(v, vm_quick) == pytest.approx(
    sb.admittance_gain_deg_s_nm(v, vm_stock) * ratio, rel=1e-6)
  assert sb.return_rate_deg_s(v, vm_quick) == pytest.approx(
    sb.return_rate_deg_s(v, vm_stock) * ratio, rel=1e-6)
  assert sb.offset_cap_deg(v, vm_quick) == pytest.approx(
    sb.offset_cap_deg(v, vm_stock) * ratio, rel=1e-6)
  v_hwy = 55 * sb.MPH_TO_MS
  assert sb.lead_margin_max_deg(v_hwy, vm_quick) == pytest.approx(
    sb.lead_margin_max_deg(v_hwy, vm_stock) * ratio, rel=1e-6)


def test_hook_passes_vm_and_keeps_lead_under_one_degree():
  vm = SimpleNamespace(sR=15.0, curvature_factor=lambda u: 1.0 / ((1.0 + 0.000567 * u * u) * 2.96))
  h = SteerBlendHook(P(mode=1), vm=vm)
  assert h.suppress_release() is True
  for mph in (10.0, 30.0, 60.0):
    assert sb.lead_margin_max_deg(mph * sb.MPH_TO_MS, vm) < 1.0
  cs = SimpleNamespace(steeringTorque=1.4, steeringAngleDeg=2.0, vEgo=55 * sb.MPH_TO_MS)
  out = 0.0
  for _ in range(30):
    out = h.apply(0.0, cs, engaged=True, lat_active=True, lat_authority=1.0,
                  lat_handoff_paused=False, vm=vm)
  assert 2.0 <= out <= 2.0 + sb.lead_margin_max_deg(55 * sb.MPH_TO_MS, vm) + 1e-6

# ---------- round 3: torque-rate phase lead, hand presence, cooperative-steering guards ----------

def test_torque_rate_eases_immediately_and_reverses_without_notch():
  b = SteerBlend()
  v = 55 * sb.MPH_TO_MS
  engage(b, tau=1.4, theta_op=0.0, theta=0.0, v_ego=v)
  th = 0.0
  for i in range(25):
    th = 3.0 * (i + 1) / 25
    cmd_push = b.step(0.0, th, 1.4, v_ego=v)
  lead_push = cmd_push - th
  assert 0.0 < lead_push <= sb.lead_margin_max_deg(v) + 1e-6
  # Rapidly ease off: lead shrinks immediately before torque hits zero.
  cmd_ease = b.step(0.0, th, 0.5, v_ego=v)
  assert cmd_ease - th <= lead_push
  # Reverse torque across zero: stale positive adm_rate cancels immediately, zero notch.
  for _ in range(5):
    cmd_rev = b.step(0.0, th, -1.2, v_ego=v)
  assert b.adm_rate <= 0.0
  assert cmd_rev <= th + 1e-6


def test_hand_presence_hold_and_half_second_release():
  b = SteerBlend()
  v = 55 * sb.MPH_TO_MS
  engage(b, tau=1.3, theta_op=0.0, theta=3.0, v_ego=v)
  run(b, 20, tau=1.3, theta_op=0.0, theta=3.0, v_ego=v)
  # Light ~0.12 Nm finger presence (> TAU_PRESENCE_NM) stays in blend past 0.5 s.
  for _ in range(120):
    b.step(0.0, 3.0, 0.12, v_ego=v)
  assert b.mode == "blend"
  # Settling with no active push applies light restoring bias (~0.10 Nm equivalent) toward op.
  for _ in range(20):
    cmd_hold = b.step(0.0, 3.0, 0.05, v_ego=v)
  assert 3.0 - sb.presence_bias_deg(v) - 0.05 <= cmd_hold <= 3.0
  # Dropping push to 0.0 Nm triggers gentle return after ~0.5 s.
  frames = 0
  for i in range(100):
    b.step(0.0, 3.0, 0.0, v_ego=v)
    if b.mode == "return":
      frames = i + 1
      break
  assert b.mode == "return"
  assert 0.30 <= frames * DT <= 0.65


def test_no_double_assist_when_openpilot_already_turning():
  # When openpilot itself is already turning in the driver's push direction,
  # blend does not double-stack admittance rate on top of openpilot's step.
  b_still = SteerBlend()
  b_moving = SteerBlend()
  v = 40 * sb.MPH_TO_MS
  engage(b_still, tau=1.2, theta_op=0.0, theta=0.0, v_ego=v)
  engage(b_moving, tau=1.2, theta_op=0.0, theta=0.0, v_ego=v)
  cmd_still = b_still.step(0.0, 0.0, 1.2, v_ego=v)
  cmd_moving = b_moving.step(0.4, 0.0, 1.2, v_ego=v)
  # Both stay bounded within lead_margin_max_deg of measured wheel (zero overshoot).
  assert cmd_still <= sb.lead_margin_max_deg(v) + 1e-6
  assert cmd_moving <= sb.lead_margin_max_deg(v) + 1e-6
  assert b_moving.delta <= b_still.delta


def test_held_lane_change_nudge_suppressed_while_opposite_push_works():
  b = SteerBlend()
  v = 60 * sb.MPH_TO_MS
  # Left lane-change blinker active (+1) with sustained left nudge (+1.2 Nm): suppressed.
  for _ in range(30):
    out = b.step(0.0, 0.0, 1.2, v_ego=v, lane_nudge=1)
  assert b.mode == "idle"
  assert out == 0.0
  # Blinker turns off while driver still holds +1.0 Nm nudge: remains suppressed until < NUDGE_RELEASE_NM.
  for _ in range(20):
    out = b.step(0.0, 0.0, 1.0, v_ego=v, lane_nudge=0)
  assert b.mode == "idle"
  # Opposing push (-1.2 Nm) breaks through immediately without waiting.
  for _ in range(20):
    b.step(0.0, 0.0, -1.2, v_ego=v, lane_nudge=0)
  assert b.mode == "blend"
