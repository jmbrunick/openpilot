"""Tests for full-range fast-closing / stationary early radar lead and
unified path-confidence + vision-corroboration weighting."""
import itertools

import pytest

from openpilot.selfdrive.controls.lib.early_radar_lead import (
  EARLY_PERSIST_S,
)
from openpilot.selfdrive.controls.lib.lead_approach import (
  lead_close_should_cap,
  resolve_lead_close_hold,
)
from openpilot.selfdrive.controls.lib.unified_lead import (
  UNCORR_RADAR_MAX_DECEL_MS2,
  UnifiedLeadController,
  unified_follow_desired,
)
from openpilot.selfdrive.controls.tests.test_radard import RadarScenario

MPH = 0.44704
STRAIGHT_X = [float(x) for x in range(0, 260, 10)]
STRAIGHT_Y = [0.0] * len(STRAIGHT_X)


def _run_early(seconds, *, v_ego=26.8, d0=240.0, y=0.0, v_rel=-26.8,
               vision_prob=0.05, path_x=STRAIGHT_X, path_y=STRAIGHT_Y,
               drop_at_d=None, frozen=False):
  scenario = RadarScenario(v_ego=v_ego)
  scenario.set_radar_enabled(False)
  leads = []
  d = d0
  dt = 0.05
  for k in range(int(seconds / dt)):
    t = 1.0 + k * dt
    pts = [] if (drop_at_d is not None and d <= drop_at_d) else [(5, d, y, v_rel)]
    lead = scenario.step(
      t, vision_d_rel=d, radar_points=pts, vision_prob=vision_prob,
      path_x=path_x, path_y=path_y,
    )
    leads.append((k * dt, bool(lead.present), bool(lead.radar), int(lead.radarTrackId), float(lead.dRel)))
    if not frozen:
      d += v_rel * dt
  return leads


def test_full_range_stationary_track_acquired_beyond_200m():
  """Stopped vehicle at 245 m is acquired after persistence with no artificial range cap."""
  leads = _run_early(4.0, v_ego=26.8, d0=245.0, y=0.0, v_rel=-26.8)
  taken = [x for x in leads if x[1] and x[2] and x[3] == 5]
  assert taken, "stationary in-path track at 245 m was never acquired"
  assert taken[0][0] >= EARLY_PERSIST_S - 0.1
  assert taken[0][4] > 200.0, f"expected acquisition past 200 m, got {taken[0][4]:.1f} m"
  # Planner lead_close_should_cap also accepts radar leads past 200 m.
  assert lead_close_should_cap(245.0, model_prob=0.05, radar=True)
  d_use, _, _, _, _ = resolve_lead_close_hold(
    True, 245.0, 0.0, None, None, 0.0, 0.05, model_prob=0.05, radar=True,
  )
  assert d_use == pytest.approx(245.0)


@pytest.mark.parametrize("close_mph", [15, 20, 30, 60])
def test_fast_closing_targets_acquired_at_far_range(close_mph):
  """Any non-oncoming target closing at >= 15 mph is acquired at far range."""
  v_ego = 60.0 * MPH
  v_rel = -close_mph * MPH
  leads = _run_early(4.0, v_ego=v_ego, d0=230.0, y=0.0, v_rel=v_rel)
  taken = [x for x in leads if x[1] and x[2] and x[3] == 5]
  assert taken, f"closing -{close_mph} mph at 230 m not acquired"
  assert taken[0][4] > 180.0


def test_unified_response_monotonic_in_closing_speed_and_range():
  """One unified equation: smooth and strictly monotonic across closing speeds and ranges."""
  v_ego = 60.0 * MPH
  ranges = [240.0, 200.0, 160.0, 120.0, 80.0]
  close_speeds_mph = [10.0, 15.0, 20.0, 30.0, 60.0]

  for mp in (0.05, 0.90):
    # Monotonic in closing speed at each range
    for d in ranges:
      cmds = [
        unified_follow_desired(
          d, v_ego, max(0.0, v_ego - c * MPH), 0.0, 1.4,
          v_ceiling=v_ego, y_rel=0.0, path_lat=0.0, model_prob=mp, radar=True,
        )
        for c in close_speeds_mph
      ]
      for a_slower, a_faster in itertools.pairwise(cmds):
        assert a_faster < a_slower or (a_slower <= -3.49 and a_faster <= -3.49), (
          f"non-monotonic in closing speed at d={d}, mp={mp}: {cmds}"
        )

    # Monotonic in distance at each closing speed
    for c in close_speeds_mph:
      v_lead = max(0.0, v_ego - c * MPH)
      cmds = [
        unified_follow_desired(
          d, v_ego, v_lead, 0.0, 1.4,
          v_ceiling=v_ego, y_rel=0.0, path_lat=0.0, model_prob=mp, radar=True,
        )
        for d in ranges
      ]
      for a_far, a_near in itertools.pairwise(cmds):
        assert a_near <= a_far + 1e-9, f"non-monotonic in range at -{c}mph, mp={mp}: {cmds}"


def test_path_confidence_and_vision_corroboration_weighting():
  """Near-path counts gently; in-path + vision corroboration counts fully."""
  v_ego = 60.0 * MPH
  d = 160.0
  a_roadside = unified_follow_desired(d, v_ego, 0.0, 0.0, 1.4, v_ceiling=v_ego, y_rel=2.0, path_lat=2.0, model_prob=0.05, radar=True)
  a_near = unified_follow_desired(d, v_ego, 0.0, 0.0, 1.4, v_ceiling=v_ego, y_rel=1.5, path_lat=1.5, model_prob=0.05, radar=True)
  a_center_uncorr = unified_follow_desired(d, v_ego, 0.0, 0.0, 1.4, v_ceiling=v_ego, y_rel=0.0, path_lat=0.0, model_prob=0.05, radar=True)
  a_center_vis = unified_follow_desired(d, v_ego, 0.0, 0.0, 1.4, v_ceiling=v_ego, y_rel=0.0, path_lat=0.0, model_prob=0.85, radar=True)

  assert a_center_vis < a_center_uncorr < a_near < a_roadside < 0.0
  assert a_roadside >= -0.40  # mild roadside lift only
  assert a_near >= -0.75      # gentle near-path ease
  assert a_center_uncorr >= -UNCORR_RADAR_MAX_DECEL_MS2  # never hard-brakes uncorroborated
  assert a_center_vis <= -2.5  # full braking when vision corroborates


def test_overhead_sign_or_bridge_never_hard_brakes_and_releases_cleanly():
  """Overhead sign/bridge (model_prob=0, leaves radar beam at ~70 m): never hard-brakes."""
  ctrl = UnifiedLeadController()
  v = 60.0 * MPH
  d = 210.0
  dt = 0.05
  min_a = 0.0
  for _ in range(160):
    present = d > 70.0
    a = ctrl.step(
      dt=dt, present=present, gap=d if present else 0.0, v_ego=v, v_lead=0.0, a_lead=0.0,
      t_follow=1.4, lead_id=99 if present else None, seed_a=0.0,
      v_ceiling=60.0 * MPH, y_rel=0.0, path_lat=0.0, model_prob=0.0, radar=True,
    )
    min_a = min(min_a, a)
    v = max(0.0, v + a * dt)
    d -= v * dt
  assert min_a >= -UNCORR_RADAR_MAX_DECEL_MS2 - 0.05, f"overhead sign braked too hard: {min_a:.2f}"


def test_guardrail_on_curve_adjacent_lane_oncoming_and_frozen_ghost_rejected():
  """Curve-outside guardrail, adjacent lane, oncoming traffic, and frozen ghosts never acquire."""
  # Curve curving left (+y): stationary guardrail at y=0 is > 2 m off path by 80 m
  curve_x = [float(x) for x in range(0, 220, 10)]
  curve_y = [0.0012 * x * x for x in curve_x]
  assert not any(x[2] for x in _run_early(4.0, d0=160.0, y=0.0, v_rel=-26.8, path_x=curve_x, path_y=curve_y))
  # Adjacent lane
  assert not any(x[2] for x in _run_early(4.0, d0=180.0, y=3.5, v_rel=-26.8))
  # Oncoming vehicle
  assert not any(x[2] for x in _run_early(4.0, d0=200.0, y=0.0, v_rel=-45.0))
  # Frozen non-closing radar ghost
  assert not any(x[2] for x in _run_early(4.0, d0=180.0, y=0.0, v_rel=-26.8, frozen=True))


def test_stopped_car_339_early_radar_reduces_peak_decel():
  """3:39 PM scenario: early radar acquisition slows car before vision at 124 m and avoids -3.5 slam."""
  def sim(start_d):
    ctrl = UnifiedLeadController()
    v = 59.0 * MPH
    d = 250.0
    dt = 0.05
    min_a = 0.0
    v_at_124 = None
    for _ in range(500):
      if d <= 3.0 or v <= 0.1:
        break
      present = d <= start_d
      mp = 0.80 if d <= 124.0 else 0.05
      a = ctrl.step(
        dt=dt, present=present, gap=d, v_ego=v, v_lead=0.0, a_lead=0.0,
        t_follow=1.4, lead_id=1906 if present else None, seed_a=0.0,
        v_ceiling=59.0 * MPH, y_rel=0.0, path_lat=0.0, model_prob=mp, radar=True,
      )
      min_a = min(min_a, a)
      v = max(0.0, v + a * dt)
      d -= v * dt
      if v_at_124 is None and d <= 124.0:
        v_at_124 = v / MPH
    return v_at_124, min_a

  v_base, min_base = sim(124.0)
  v_early, min_early = sim(210.0)
  assert v_early < v_base - 5.0
  assert min_early > min_base + 0.4  # noticeably softer peak decel (avoids -3.5 slam)
