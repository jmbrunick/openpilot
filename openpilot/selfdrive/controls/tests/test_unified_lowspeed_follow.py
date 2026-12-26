"""Tests for unified low-speed time-gap follow, Pre-AP low-speed pedal fix,
and visibility-gated radar-only stationary launch filter.
"""
from types import SimpleNamespace

import pytest

from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.tesla.pedal.controller import PedalZeroTorque, PEDAL_DI_ZERO
from opendbc.car.tesla.preap.virtual_das import FeedforwardModel

NAP_T_FOLLOW = (0.7, 0.9, 1.1, 1.3, 1.5, 1.7, 1.9)
from openpilot.selfdrive.controls.lib.unified_lead import (
  STOP_BUFFER_M,
  STOP_DISTANCE_M,
  TRICKLE_A,
  UnifiedLeadController,
  gap_set_m,
  unified_follow_desired,
)
from openpilot.selfdrive.controls.lib import stop_gap as sg
from openpilot.selfdrive.controls.lib.preap_lowspeed_pedal import (
  FF_LOWSPEED_SCALE_0,
  ZERO_TORQUE_RAMP_HI_MPS,
  ZERO_TORQUE_RAMP_LO_MPS,
  install_preap_lowspeed_pedal_fix,
  lowspeed_positive_ff_scale,
  smooth_zero_torque_di,
  uninstall_preap_lowspeed_pedal_fix,
)
from openpilot.selfdrive.controls.lib.radar_launch_filter import (
  UnconfirmedRadarLaunchFilter,
  camera_visibility_clear,
  vision_lead_near_radar,
)
from openpilot.selfdrive.nap.coop_braking.coop_braking import CoopBrake


# =====================================================================
# 1. Unified time-gap equation from stop (0 mph) to highway (60 mph)
# =====================================================================

def test_unified_gap_scales_monotonically_across_speeds_and_settings():
  """One steady time-gap equation 3.0 + t_follow * v from 0 mph to 100 mph (no speed blend)."""
  speeds_mph = [0, 2, 5, 10, 20, 60, 100]
  speeds_ms = [s * CV.MPH_TO_MS for s in speeds_mph]

  for tf in NAP_T_FOLLOW:
    gaps = [gap_set_m(v, tf) for v in speeds_ms]
    assert gaps[0] == pytest.approx(STOP_BUFFER_M, abs=1e-6)
    assert gaps[0] == pytest.approx(STOP_DISTANCE_M, abs=1e-6)
    assert gaps[0] == pytest.approx(3.0, abs=1e-6)
    # Strictly increasing and purely linear across the entire 0 -> 100 mph range.
    for v, g in zip(speeds_ms, gaps):
      assert g == pytest.approx(3.0 + tf * v, abs=1e-6)
    for i in range(len(gaps) - 1):
      assert gaps[i + 1] > gaps[i]

  # At every nonzero speed, settings 1..7 strictly increase the target gap.
  for v in speeds_ms[1:]:
    by_setting = [gap_set_m(v, tf) for tf in NAP_T_FOLLOW]
    for i in range(len(by_setting) - 1):
      assert by_setting[i + 1] > by_setting[i]


def test_town_pullaway_not_starved_by_trickle_cap():
  """Lead accelerating 5 -> 20 mph in town: unified equation accelerates smoothly
  well above the old +0.12 m/s^2 trickle cap instead of dropping 40 m behind."""
  a_cmd = unified_follow_desired(
    gap=9.0, v_ego=4.0 * CV.MPH_TO_MS, v_lead=11.0 * CV.MPH_TO_MS,
    a_lead=0.8, t_follow=1.9, v_ceiling=13.4,
  )
  assert a_cmd > 0.5
  assert a_cmd > TRICKLE_A * 4.0


def test_no_launch_handicap_in_unified_controller():
  """UnifiedLeadController runs one equation from stop to highway (no 0.875x LaunchGap override)."""
  assert sg.LAUNCH_GAP_OPEN_SPEED_FRAC == 1.0
  ctrl = UnifiedLeadController()
  for _ in range(25):
    ctrl.step(dt=0.05, present=True, gap=3.2, v_ego=0.0, v_lead=0.0, a_lead=0.0,
              t_follow=1.9, lead_id=("radar", 1), v_ceiling=13.4)
  # Lead accelerates away
  cmds = []
  v_ego = 0.0
  v_lead = 0.5
  gap = 3.2
  for _ in range(40):
    v_lead = min(9.0, v_lead + 1.0 * 0.05)
    cmd = ctrl.step(dt=0.05, present=True, gap=gap, v_ego=v_ego, v_lead=v_lead, a_lead=1.0,
                    t_follow=1.9, lead_id=("radar", 1), v_ceiling=13.4)
    cmds.append(cmd)
    assert ctrl.launch_w == 0.0
    v_ego = max(0.0, v_ego + cmd * 0.05)
    gap = max(0.0, gap + (v_lead - v_ego) * 0.05)
  assert max(cmds) > 0.5
  assert gap < 22.0


# =====================================================================
# 2. Pre-AP low-speed pedal feedforward & zero-torque ramp fix
# =====================================================================

def test_smooth_zero_torque_ramp_eliminates_5mph_step():
  """Zero-torque offset ramps smoothly from 0 at 5 mph to learned value at 12 mph."""
  learned = 18.0
  assert smooth_zero_torque_di(0.0, learned, PEDAL_DI_ZERO) == 0.0
  assert smooth_zero_torque_di(4.99 * CV.MPH_TO_MS, learned, PEDAL_DI_ZERO) == 0.0
  assert smooth_zero_torque_di(5.0 * CV.MPH_TO_MS, learned, PEDAL_DI_ZERO) == 0.0
  # Just above 5.0 mph: tiny continuous increase, NOT an 18 DI step!
  di_5_1 = smooth_zero_torque_di(5.1 * CV.MPH_TO_MS, learned, PEDAL_DI_ZERO)
  assert 0.0 < di_5_1 < 0.5
  # Midpoint (8.5 mph) is half of learned value.
  di_mid = smooth_zero_torque_di(8.5 * CV.MPH_TO_MS, learned, PEDAL_DI_ZERO)
  assert di_mid == pytest.approx(0.5 * learned, abs=1e-6)
  # At/above 12 mph: full learned highway zero-torque offset.
  assert smooth_zero_torque_di(12.0 * CV.MPH_TO_MS, learned, PEDAL_DI_ZERO) == pytest.approx(learned)
  assert smooth_zero_torque_di(60.0 * CV.MPH_TO_MS, learned, PEDAL_DI_ZERO) == pytest.approx(learned)


def test_preap_lowspeed_pedal_install_fixes_surges_and_preserves_highway():
  """Installed fix tames 1-7 mph surges, leaves highway & calibrated tables untouched."""
  zt = PedalZeroTorque()
  zt.value = 18.0
  ff_default = FeedforwardModel()
  # Simulate a custom calibrated table (0 m/s @ +0.5 m/s^2 = 4.5 DI < 9.0 DI)
  ff_custom = FeedforwardModel()
  ff_custom.table[0] = [-5.0, -3.33, -1.67, 0.0, 4.5, 9.0, 13.5, 18.0, 22.5]

  before_5_6 = ff_default.get(0.37, 5.6 * CV.MPH_TO_MS, zt.get(5.6 * CV.MPH_TO_MS))
  before_3_0 = ff_default.get(0.57, 3.0 * CV.MPH_TO_MS, zt.get(3.0 * CV.MPH_TO_MS))
  before_hwy = ff_default.get(0.50, 60.0 * CV.MPH_TO_MS, zt.get(60.0 * CV.MPH_TO_MS))
  before_custom = ff_custom.get(0.50, 2.0 * CV.MPH_TO_MS, 0.0)

  install_preap_lowspeed_pedal_fix()
  try:
    # Idempotent second call
    install_preap_lowspeed_pedal_fix()

    after_5_6 = ff_default.get(0.37, 5.6 * CV.MPH_TO_MS, zt.get(5.6 * CV.MPH_TO_MS))
    after_3_0 = ff_default.get(0.57, 3.0 * CV.MPH_TO_MS, zt.get(3.0 * CV.MPH_TO_MS))
    after_hwy = ff_default.get(0.50, 60.0 * CV.MPH_TO_MS, zt.get(60.0 * CV.MPH_TO_MS))
    after_custom = ff_custom.get(0.50, 2.0 * CV.MPH_TO_MS, 0.0)

    # 5.6 mph surge drops by > 12 DI (eliminates 5 mph step + low-speed FF overshoot)
    assert after_5_6 < before_5_6 - 12.0
    # 3.0 mph surge drops substantially
    assert after_3_0 < before_3_0 - 3.0
    # Highway is bit-for-bit identical
    assert after_hwy == pytest.approx(before_hwy, abs=1e-9)
    # Custom calibrated table is untouched
    assert after_custom == pytest.approx(before_custom, abs=1e-9)
    # Negative (regen) commands at low speed are untouched
    assert ff_default.get(-0.5, 2.0 * CV.MPH_TO_MS, 0.0) == pytest.approx(-1.67, abs=0.05)
  finally:
    uninstall_preap_lowspeed_pedal_fix()

  # After uninstall, original behavior is restored
  assert ff_default.get(0.37, 5.6 * CV.MPH_TO_MS, zt.get(5.6 * CV.MPH_TO_MS)) == pytest.approx(before_5_6)


def test_lowspeed_ff_scale_bounds():
  assert lowspeed_positive_ff_scale(0.0) == pytest.approx(FF_LOWSPEED_SCALE_0)
  assert lowspeed_positive_ff_scale(5.0) == pytest.approx(1.0)
  assert lowspeed_positive_ff_scale(20.0) == pytest.approx(1.0)


# =====================================================================
# 3. Visibility-gated radar-only stationary hit handling after brake release
# =====================================================================

def test_camera_visibility_clear_guardrails():
  clear_cam = SimpleNamespace(exposureValPercent=0.10, integLines=30, measuredGreyFraction=0.45)
  dark_cam = SimpleNamespace(exposureValPercent=0.85, integLines=950, measuredGreyFraction=0.12)
  glare_cam = SimpleNamespace(exposureValPercent=0.05, integLines=5, measuredGreyFraction=0.96)
  black_cam = SimpleNamespace(exposureValPercent=0.20, integLines=50, measuredGreyFraction=0.03)

  assert camera_visibility_clear(clear_cam) is True
  assert camera_visibility_clear(clear_cam, clear_cam) is True
  # Fail-safe False when missing, dark, glare, black, or model invalid
  assert camera_visibility_clear(None, None) is False
  assert camera_visibility_clear(dark_cam) is False
  assert camera_visibility_clear(glare_cam) is False
  assert camera_visibility_clear(black_cam) is False
  assert camera_visibility_clear(clear_cam, dark_cam) is False
  assert camera_visibility_clear(clear_cam, model_valid=False) is False


def test_radar_launch_filter_clear_vs_poor_visibility_and_confirmed_lead():
  # Case A: Clear visibility + unconfirmed radar-only stationary return after brake release -> IGNORE
  f = UnconfirmedRadarLaunchFilter()
  assert not f.should_ignore(dt=0.05, brake_pressed=True, v_ego=0.0, lead_present=True,
                             radar=True, v_lead=0.0, d_rel=3.3, model_prob=0.0, visibility_clear=True)
  assert f.should_ignore(dt=0.05, brake_pressed=False, v_ego=0.0, lead_present=True,
                         radar=True, v_lead=0.1, d_rel=3.3, model_prob=0.0, visibility_clear=True)

  # Case B: Poor visibility -> NEVER ignore (fail-safe hold!)
  f_dark = UnconfirmedRadarLaunchFilter()
  f_dark.should_ignore(dt=0.05, brake_pressed=True, v_ego=0.0, lead_present=True,
                       radar=True, v_lead=0.0, d_rel=3.3, model_prob=0.0, visibility_clear=False)
  assert not f_dark.should_ignore(dt=0.05, brake_pressed=False, v_ego=0.0, lead_present=True,
                                  radar=True, v_lead=0.1, d_rel=3.3, model_prob=0.0, visibility_clear=False)

  # Case C: Vision-confirmed stopped car at matching distance -> NEVER ignore (holds on frame 1!)
  f_real = UnconfirmedRadarLaunchFilter()
  f_real.should_ignore(dt=0.05, brake_pressed=True, v_ego=0.0, lead_present=True,
                       radar=True, v_lead=0.0, d_rel=3.3, model_prob=0.95,
                       visibility_clear=True, vision_matches_dist=True)
  assert not f_real.should_ignore(dt=0.05, brake_pressed=False, v_ego=0.0, lead_present=True,
                                  radar=True, v_lead=0.0, d_rel=3.3, model_prob=0.95,
                                  visibility_clear=True, vision_matches_dist=True)

  # Case D: Disarms once ego accelerates past 3.5 m/s (~8 mph)
  assert not f.should_ignore(dt=0.05, brake_pressed=False, v_ego=4.0, lead_present=True,
                             radar=True, v_lead=0.0, d_rel=3.3, model_prob=0.0, visibility_clear=True)
  assert not f.active


def test_vision_lead_near_radar_matching():
  m = SimpleNamespace(leadsV3=[SimpleNamespace(prob=0.9, x=[12.3])])
  assert vision_lead_near_radar(m, 11.0) is True
  assert vision_lead_near_radar(m, 3.0) is False  # 9.3 m mismatch (seg 5 chevron sign)


def test_coop_brake_visibility_gated_unconfirmed_radar():
  """CoopBrake ignores unconfirmed radar-only stationary return only when visibility_clear=True."""
  cb_clear = CoopBrake()
  cb_clear.track_lead(1000.0, 0.0, {
    "present": True, "radar": True, "modelProb": 0.0,
    "vLead": 0.0, "vRel": 0.0, "dRel": 3.3, "visibility_clear": True,
  })
  assert not cb_clear.lead_blocks(1000.0)

  # Poor or unknown visibility (default False): still blocks!
  cb_dark = CoopBrake()
  cb_dark.track_lead(1000.0, 0.0, {
    "present": True, "radar": True, "modelProb": 0.0,
    "vLead": 0.0, "vRel": 0.0, "dRel": 3.3, "visibility_clear": False,
  })
  assert cb_dark.lead_blocks(1000.0)

  # Vision-confirmed stopped lead in clear visibility: still blocks!
  cb_real = CoopBrake()
  cb_real.track_lead(1000.0, 0.0, {
    "present": True, "radar": True, "modelProb": 0.90,
    "vLead": 0.0, "vRel": 0.0, "dRel": 3.3, "visibility_clear": True,
  })
  assert cb_real.lead_blocks(1000.0)


def test_preap_driver_brake_applied_arms_radar_launch_filter():
  """Dec 26 1:38 PM bug: Pre-AP leaves brakePressed=False; driver_braking() must read driverBrakeApplied."""
  from types import SimpleNamespace
  from openpilot.selfdrive.controls.lib.preap_driver_brake import driver_braking
  from openpilot.selfdrive.controls.lib.radar_launch_filter import UnconfirmedRadarLaunchFilter

  cs_braking = SimpleNamespace(brakePressed=False, driverBrakeApplied=True, brake=1.0)
  cs_released = SimpleNamespace(brakePressed=False, driverBrakeApplied=False, brake=0.0)
  cs_stock_brake = SimpleNamespace(brakePressed=True, driverBrakeApplied=False, brake=0.0)

  assert driver_braking(cs_braking) is True
  assert driver_braking(cs_released) is False
  assert driver_braking(cs_stock_brake) is True

  f = UnconfirmedRadarLaunchFilter()
  # Braking at stop on Pre-AP (brakePressed=False, driverBrakeApplied=True)
  assert not f.should_ignore(
    dt=0.05, brake_pressed=driver_braking(cs_braking), v_ego=0.2,
    lead_present=True, radar=True, v_lead=0.0, d_rel=10.0, model_prob=0.0,
    visibility_clear=True, vision_matches_dist=False,
  )
  # Release brake -> filter arms and ignores unconfirmed radar-only stationary hit in clear visibility
  assert f.should_ignore(
    dt=0.05, brake_pressed=driver_braking(cs_released), v_ego=0.2,
    lead_present=True, radar=True, v_lead=0.0, d_rel=9.2, model_prob=0.0,
    visibility_clear=True, vision_matches_dist=False,
  )
  assert f.active
  # Poor visibility -> still refuses to ignore (safety guardrail intact)
  assert not f.should_ignore(
    dt=0.05, brake_pressed=driver_braking(cs_released), v_ego=0.5,
    lead_present=True, radar=True, v_lead=0.0, d_rel=8.5, model_prob=0.0,
    visibility_clear=False, vision_matches_dist=False,
  )
