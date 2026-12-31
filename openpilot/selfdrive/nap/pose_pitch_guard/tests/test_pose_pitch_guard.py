"""Unit and closed-loop tests for PosePitchGuard (6:10 PM Dec 30 hard-accel fix)."""

from __future__ import annotations

import math

from openpilot.selfdrive.nap.pose_pitch_guard import PosePitchGuard


def test_normal_driving_is_bit_identical_passthrough():
  """Healthy hills and normal driving pass through unmodified."""
  guard = PosePitchGuard()
  dt = 0.01
  for k in range(500):
    t = k * dt
    # Smooth 4 deg uphill and back down (rate ~0.04 rad/s, well under 0.20 rad/s)
    pitch = math.radians(4.0) * math.sin(0.6 * t)
    v_ego = 20.0
    v_pose = 19.6 + 0.3 * math.cos(t)
    out = guard.update(pitch, v_ego, v_pose, dt)
    assert out == pitch
    assert not guard.faulted


def test_dec30_610pm_pose_collapse_and_pitch_teleport_is_blocked():
  """Reproduces the Dec 30 6:10 PM CT locationd glitch: vx 16.8->4.9 m/s, pitch +1.6->+9.3 deg."""
  guard = PosePitchGuard()
  dt = 0.01

  # 1 s of normal cruising at 17.3 m/s on +1.6 deg grade
  p_normal = math.radians(1.6)
  for _ in range(100):
    assert guard.update(p_normal, 17.3, 17.0, dt) == p_normal

  # 9 s of locationd glitch: vx drops to 4.9 m/s and recovers slowly; pitch spikes to +9.3 deg
  max_out_deg = 0.0
  for k in range(900):
    t = k * dt
    v_pose = 4.9 + (11.0 * t / 9.0)
    raw_pitch = math.radians(9.3 - 7.5 * (t / 9.0))
    out = guard.update(raw_pitch, 17.3, v_pose, dt)
    max_out_deg = max(max_out_deg, math.degrees(out))

  # Guard must hold +1.6 deg then decay toward 0, never letting the +9.3 deg spike through.
  assert max_out_deg <= 1.65, f"Phantom pitch leaked through: max={max_out_deg:.2f} deg"

  # After speed agrees again (|v_pose - v_ego| <= 1.5 m/s), pitch slews back smoothly to live pitch
  p_live = math.radians(-2.0)
  prev = guard.update(p_live, 15.0, 14.5, dt)
  max_step = 0.0
  for _ in range(100):
    cur = guard.update(p_live, 15.0, 14.5, dt)
    max_step = max(max_step, abs(cur - prev) / dt)
    prev = cur
  assert max_step <= 0.085, f"Recovery slew too fast: {max_step:.3f} rad/s"
  assert abs(prev - p_live) < 1e-4
  assert not guard.faulted


def test_pure_pitch_teleport_without_speed_error_is_rate_guarded():
  """Even if v_pose stays accurate, an impossible single-frame pitch jump is blocked."""
  guard = PosePitchGuard()
  dt = 0.01
  p0 = math.radians(1.0)
  for _ in range(20):
    assert guard.update(p0, 20.0, 20.0, dt) == p0

  # Single-step teleport to +9 deg (+0.14 rad in 0.01 s = 14 rad/s)
  out = guard.update(math.radians(9.0), 20.0, 20.0, dt)
  assert abs(out - p0) < 1e-6
  assert guard.faulted


def test_closed_loop_vdas_does_not_surge_on_pose_glitch():
  """Closed-loop VirtualDAS + 0.5 s plant lag: guard eliminates the +2.97 m/s^2 throttle slam."""
  from opendbc.car.tesla.preap.virtual_das import VirtualDAS

  dt = 0.02

  def sim(use_guard: bool) -> tuple[float, float, float]:
    vdas = VirtualDAS(dt=dt)
    guard = PosePitchGuard()
    v_ego = 17.3
    a_ego = 0.0
    ped_di = 13.5
    max_a = 0.0
    max_v = v_ego
    max_ped = ped_di

    for k in range(350):  # 7 s
      t = k * dt
      if t < 1.5:
        raw_p = math.radians(1.6)
        v_pose = v_ego - 0.3
      else:
        raw_p = math.radians(9.2 - 0.7 * (t - 1.5))
        v_pose = 4.9 + 1.0 * (t - 1.5)
      p = guard.update(raw_p, v_ego, v_pose, dt) if use_guard else raw_p
      # Planner holds 40 mph (17.88 m/s): mild decel if over speed, ~0.03 at 17.3 m/s
      a_cmd = max(-0.55, min(0.05, 0.3 * (17.88 - v_ego) - 0.15))
      ped_di = vdas.update(a_cmd, v_ego=v_ego, prev_pedal_di=ped_di, a_ego=a_ego, orientation_ned=[0.0, p, 0.0])
      # Simple Pre-AP plant model: ~13.5% DI is flat-road cruise at 17.3 m/s, ~0.16 m/s^2 per % DI
      a_target_phys = 0.16 * (ped_di - 13.5)
      a_ego += (dt / (0.25 + dt)) * (a_target_phys - a_ego)
      v_ego = max(0.0, v_ego + a_ego * dt)
      if t >= 1.5:
        max_a = max(max_a, a_ego)
        max_v = max(max_v, v_ego)
        max_ped = max(max_ped, ped_di)
    return max_ped, max_a, max_v

  ped_before, a_before, v_before = sim(use_guard=False)
  ped_after, a_after, v_after = sim(use_guard=True)

  assert ped_before > 25.0 and a_before > 1.5 and v_before > 18.4, f"Baseline should reproduce surge: {ped_before}, {a_before}, {v_before}"
  assert ped_after < 16.0, f"Guarded pedal still surged: {ped_after:.1f}%"
  assert a_after < 0.35, f"Guarded accel still surged: {a_after:.2f} m/s^2"
  assert v_after < 18.2, f"Guarded speed overshot 40 mph: {v_after:.2f} m/s"
