"""Regression tests for steady-speed radar ripple smoothing in unified_lead.

Covers the Dec 30 2026 truck-follow surging issue where normal radar aLeadK
oscillation (+0.30 to -0.45 m/s^2) on a steady-speed lead repeatedly fired
lead_decel_anticipation and transmitted raw radar ripple through k_a * a_lead.
"""

from __future__ import annotations

import math

from openpilot.selfdrive.controls.lib.unified_lead import (
  UnifiedLeadController,
  gap_set_m,
)


def _run_closed_loop_steady(
  *,
  v_truck: float = 22.8,
  t_follow: float = 0.90,
  a_amp: float = 0.35,
  v_amp: float = 0.22,
  period_s: float = 4.0,
  duration_s: float = 60.0,
  dt: float = 0.05,
  lag_delay_s: float = 0.25,
  lag_tau_s: float = 0.25,
) -> tuple[list[float], list[float], list[float]]:
  """Closed-loop steady-follow sim with measured 0.5 s plant lag."""
  ctrl = UnifiedLeadController()
  v_ego = v_truck
  a_ego = 0.0
  gap = gap_set_m(v_truck, t_follow)
  delay_steps = max(1, round(lag_delay_s / dt))
  buf = [0.0] * delay_steps

  cmds: list[float] = []
  a_egos: list[float] = []
  gaps: list[float] = []

  steps = int(duration_s / dt)
  warmup = int(10.0 / dt)
  for k in range(steps):
    t = k * dt
    phase = 2.0 * math.pi * t / period_s
    a_rip = a_amp * math.sin(phase)
    v_rip = -v_amp * math.cos(phase)
    cmd = ctrl.step(
      dt=dt,
      present=True,
      gap=gap,
      v_ego=v_ego,
      v_lead=v_truck + v_rip,
      a_lead=a_rip,
      t_follow=t_follow,
      lead_id=1192,
      seed_a=a_ego,
      v_ceiling=35.0,
      y_rel=0.0,
      model_prob=1.0,
      radar=True,
    )
    buf.append(cmd)
    c_del = buf.pop(0)
    a_ego += (dt / (lag_tau_s + dt)) * (c_del - a_ego)
    v_ego = max(0.0, v_ego + a_ego * dt)
    gap += (v_truck - v_ego) * dt
    if k >= warmup:
      cmds.append(cmd)
      a_egos.append(a_ego)
      gaps.append(gap)
  return cmds, a_egos, gaps


def test_positive_to_zero_drop_does_not_fire_brake_anticipation():
  """Dropping from positive a_lead (+0.35 -> -0.30) must not create fake brake-onset jerk."""
  ctrl = UnifiedLeadController()
  dt = 0.05
  v = 22.8
  gap = gap_set_m(v, 0.90)

  # Prime with a positive radar ripple crest (+0.35 m/s^2 for 1 s)
  for _ in range(20):
    ctrl.step(
      dt=dt, present=True, gap=gap, v_ego=v, v_lead=v, a_lead=0.35,
      t_follow=0.90, lead_id=1192, seed_a=0.0, v_ceiling=35.0, radar=True, model_prob=1.0,
    )

  # Drop linearly from +0.35 to -0.35 over 0.7 s (a typical steady-truck radar ripple)
  cmds = []
  for k in range(14):
    a_l = 0.35 - 0.70 * ((k + 1) / 14.0)
    c = ctrl.step(
      dt=dt, present=True, gap=gap, v_ego=v, v_lead=v, a_lead=a_l,
      t_follow=0.90, lead_id=1192, seed_a=0.0, v_ceiling=35.0, radar=True, model_prob=1.0,
    )
    cmds.append(c)

  # Before the fix, anticipation slammed this to ~ -0.9..-1.2 m/s^2.
  assert min(cmds) > -0.45, f"False anticipation slam on radar ripple: min(cmd)={min(cmds):.3f}"


def test_closed_loop_steady_truck_ripple_stays_calm_with_actuator_lag():
  """Closed-loop with 0.5 s actuator lag must not surge on steady-speed radar ripple."""
  cmds, a_egos, gaps = _run_closed_loop_steady(v_truck=22.8, t_follow=0.90, a_amp=0.38, v_amp=0.22)
  assert min(cmds) > -0.45, f"Steady follow brake spike too deep: {min(cmds):.3f}"
  assert max(cmds) < 0.35, f"Steady follow accel spike too high: {max(cmds):.3f}"
  assert min(a_egos) > -0.35, f"Closed-loop aEgo brake too deep: {min(a_egos):.3f}"
  assert max(a_egos) < 0.30, f"Closed-loop aEgo accel too high: {max(a_egos):.3f}"
  assert max(gaps) - min(gaps) < 3.0, f"Closed-loop gap drift too wide: {max(gaps) - min(gaps):.2f} m"


def test_hard_brake_immediately_after_positive_ripple_still_brakes_promptly():
  """Real hard braking (-3.0 m/s^2) right after positive radar ripple must bypass ripple damping."""
  ctrl = UnifiedLeadController()
  dt = 0.05
  v_ego = 25.0
  v_lead = 25.0
  gap = gap_set_m(v_ego, 0.90)

  # Prime with oscillatory radar ripple so _pos_a is active
  for k in range(40):
    a_rip = 0.30 * math.sin(2.0 * math.pi * k * dt / 2.0)
    ctrl.step(
      dt=dt, present=True, gap=gap, v_ego=v_ego, v_lead=v_lead, a_lead=a_rip,
      t_follow=0.90, lead_id=1, seed_a=0.0, v_ceiling=40.0, radar=True, model_prob=0.9,
    )

  # Lead suddenly brakes hard (-3.0 m/s^3 ramp to -3.0 m/s^2)
  al = 0.0
  cmds = []
  for _ in range(60):
    al = max(-3.0, al - 3.0 * dt)
    c = ctrl.step(
      dt=dt, present=True, gap=gap, v_ego=v_ego, v_lead=v_lead, a_lead=al,
      t_follow=0.90, lead_id=1, seed_a=0.0, v_ceiling=40.0, radar=True, model_prob=0.9,
    )
    cmds.append(c)
    v_lead = max(0.0, v_lead + al * dt)
    gap += (v_lead - v_ego) * dt

  t_05 = next((i * dt for i, c in enumerate(cmds) if c <= -0.5), 9.9)
  t_10 = next((i * dt for i, c in enumerate(cmds) if c <= -1.0), 9.9)
  assert t_05 <= 0.45, f"Hard brake response to -0.5 too slow: {t_05:.2f} s"
  assert t_10 <= 0.65, f"Hard brake response to -1.0 too slow: {t_10:.2f} s"
  assert min(cmds) <= -2.5, f"Hard brake peak too weak: {min(cmds):.2f}"


def test_cutin_and_standstill_launch_unaffected():
  """Cut-ins brake immediately and standstill launch stays under 1.0 s."""
  dt = 0.05

  # Cut-in: slower braking vehicle appears at 18 m
  ctrl = UnifiedLeadController()
  for _ in range(20):
    ctrl.step(
      dt=dt, present=True, gap=60.0, v_ego=25.0, v_lead=25.0, a_lead=0.0,
      t_follow=0.90, lead_id=1, seed_a=0.0, v_ceiling=35.0, radar=True, model_prob=0.9,
    )
  d = 18.0
  vl = 18.0
  ci_cmds = []
  for _ in range(40):
    c = ctrl.step(
      dt=dt, present=True, gap=d, v_ego=25.0, v_lead=vl, a_lead=-1.5,
      t_follow=0.90, lead_id=2, seed_a=0.0, v_ceiling=35.0, radar=True, model_prob=0.9,
    )
    ci_cmds.append(c)
    vl = max(0.0, vl - 1.5 * dt)
    d += (vl - 25.0) * dt
  t_ci = next((i * dt for i, c in enumerate(ci_cmds) if c <= -1.5), 9.9)
  assert t_ci <= 0.80, f"Cut-in braking too slow: {t_ci:.2f} s"

  # Standstill launch
  ctrl = UnifiedLeadController()
  v_e = 0.0
  v_l = 0.0
  d = 3.2
  for _ in range(30):
    ctrl.step(
      dt=dt, present=True, gap=d, v_ego=0.0, v_lead=0.0, a_lead=0.0,
      t_follow=1.9, lead_id=1, seed_a=0.0, v_ceiling=20.0, radar=True, model_prob=0.9,
    )
  launch_cmds = []
  for _ in range(40):
    v_l += 1.2 * dt
    c = ctrl.step(
      dt=dt, present=True, gap=d, v_ego=v_e, v_lead=v_l, a_lead=1.2,
      t_follow=1.9, lead_id=1, seed_a=0.0, v_ceiling=20.0, radar=True, model_prob=0.9,
    )
    launch_cmds.append(c)
    v_e = max(0.0, v_e + c * dt)
    d += (v_l - v_e) * dt
  t_launch = next((i * dt for i, c in enumerate(launch_cmds) if c >= 0.3), 9.9)
  assert t_launch < 1.0, f"Launch took too long: {t_launch:.2f} s"
