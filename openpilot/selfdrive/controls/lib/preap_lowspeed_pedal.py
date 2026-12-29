"""Pre-AP Tesla low-speed pedal feedforward & zero-torque ramp fix.

Fixes two root causes of low-speed acceleration surges on TESLA_MODEL_S_PREAP
(observed Dec 26, 2026: +1.4 to +2.4 m/s^2 actual acceleration on +0.12 to
+0.68 m/s^2 commanded acceleration at 1-7 mph):

1. PedalZeroTorque.get(v_ego) stepped instantaneously from 0 DI to the learned
   highway zero-torque offset (~15-25 DI) at v_ego == 5.0 mph. Because Model S
   regen ramps in gradually above 5 mph, that step slammed the pedal every time
   speed crossed 5.0 mph. We replace the step with a smooth linear ramp from
   5.0 mph (0%) to 12.0 mph (100%).

2. In ff_table_default.py, the 5-40 m/s positive feedforward rows had a 0.65
   field correction applied, but the 0 m/s row was left uncorrected (10.0 DI at
   +0.5 m/s^2 -> ~1.7 m/s^2 actual at 1-4 mph where there is no regen drag).
   When the default uncorrected 0 m/s row is in use, we smoothly scale the
   positive feedforward delta from 0.40 at 0 m/s to 1.0 at 5.0 m/s (11.2 mph).
   Calibrated external /data/vdas_ff_table.json tables are left untouched.

Self-contained: installed at runtime from card.py so opendbc_repo stays clean.
"""
from __future__ import annotations

import math

from opendbc.car.common.conversions import Conversions as CV

ZERO_TORQUE_RAMP_LO_MPS = 5.0 * CV.MPH_TO_MS   # 2.235 m/s: regen ~0 below here
ZERO_TORQUE_RAMP_HI_MPS = 12.0 * CV.MPH_TO_MS  # 5.364 m/s: highway regen established

FF_LOWSPEED_SCALE_0 = 0.40     # 0 m/s scale on uncorrected default positive row (10 DI -> 4 DI @ +0.5 m/s^2)
FF_LOWSPEED_END_MPS = 5.0      # m/s (~11.2 mph), where DEFAULT_TABLE[1] already has the 0.65 correction
FF_DEFAULT_UNCORRECTED_DI = 9.0  # DEFAULT_TABLE[0] has 10.0 DI at +0.5 m/s^2


def smooth_zero_torque_di(v_ego: float, learned_value: float, pedal_di_zero: float = 0.0) -> float:
  """Ramp zero-torque pedal offset smoothly from 0 at 5 mph to learned_value at 12 mph."""
  v = float(v_ego)
  if not math.isfinite(v) or v <= ZERO_TORQUE_RAMP_LO_MPS:
    return float(pedal_di_zero)
  if v >= ZERO_TORQUE_RAMP_HI_MPS:
    return float(learned_value)
  frac = (v - ZERO_TORQUE_RAMP_LO_MPS) / (ZERO_TORQUE_RAMP_HI_MPS - ZERO_TORQUE_RAMP_LO_MPS)
  return float(pedal_di_zero) + frac * (float(learned_value) - float(pedal_di_zero))


def lowspeed_positive_ff_scale(v_ego: float) -> float:
  """Smooth scale in [FF_LOWSPEED_SCALE_0, 1.0] across 0 -> 5.0 m/s."""
  v = max(0.0, float(v_ego))
  if v >= FF_LOWSPEED_END_MPS:
    return 1.0
  t = v / FF_LOWSPEED_END_MPS
  return FF_LOWSPEED_SCALE_0 + (1.0 - FF_LOWSPEED_SCALE_0) * t


def _table_has_uncorrected_zero_row(ff_model) -> bool:
  """True when the 0 m/s row is still the uncorrected 10 DI @ +0.5 m/s^2 default."""
  try:
    speed_bp = ff_model.speed_bp
    accel_bp = ff_model.accel_bp
    table = ff_model.table
    if not speed_bp or float(speed_bp[0]) > 0.5:
      return False
    # Find the +0.5 m/s^2 column (index 4 in DEFAULT_TABLE)
    for idx, a in enumerate(accel_bp):
      if abs(float(a) - 0.5) < 1e-3:
        return float(table[0][idx]) >= FF_DEFAULT_UNCORRECTED_DI
  except Exception:
    return False
  return False


_installed = False
_orig_zt_get = None
_orig_ff_get = None


def install_preap_lowspeed_pedal_fix() -> None:
  """Install smooth zero-torque ramp and low-speed positive FF scaling."""
  global _installed, _orig_zt_get, _orig_ff_get
  if _installed:
    return

  from opendbc.car.tesla.pedal.controller import PedalZeroTorque, PEDAL_DI_ZERO
  from opendbc.car.tesla.preap.virtual_das import FeedforwardModel

  _orig_zt_get = PedalZeroTorque.get
  _orig_ff_get = FeedforwardModel.get

  def _wrapped_zt_get(self, v_ego: float) -> float:
    return smooth_zero_torque_di(v_ego, self.value, PEDAL_DI_ZERO)

  def _wrapped_ff_get(self, a_cmd: float, v_ego: float, zero_torque_di: float = 0.0) -> float:
    raw = float(_orig_ff_get(self, a_cmd, v_ego, zero_torque_di))
    if a_cmd > 0.0 and v_ego < FF_LOWSPEED_END_MPS and _table_has_uncorrected_zero_row(self):
      scale = lowspeed_positive_ff_scale(v_ego)
      # Scale only the positive effort above zero_torque_di, preserving continuity at a_cmd == 0.
      delta = raw - float(zero_torque_di)
      if delta > 0.0:
        return float(zero_torque_di) + delta * scale
    return raw

  _wrapped_zt_get._nap_lowspeed_pedal_fix = True  # ty: ignore[missing-attribute]
  _wrapped_ff_get._nap_lowspeed_pedal_fix = True  # ty: ignore[missing-attribute]
  PedalZeroTorque.get = _wrapped_zt_get
  FeedforwardModel.get = _wrapped_ff_get
  _installed = True


def uninstall_preap_lowspeed_pedal_fix() -> None:
  """Test helper: restore original opendbc methods."""
  global _installed, _orig_zt_get, _orig_ff_get
  if not _installed:
    return
  from opendbc.car.tesla.pedal.controller import PedalZeroTorque
  from opendbc.car.tesla.preap.virtual_das import FeedforwardModel

  if _orig_zt_get is not None:
    PedalZeroTorque.get = _orig_zt_get
  if _orig_ff_get is not None:
    FeedforwardModel.get = _orig_ff_get
  _orig_zt_get = None
  _orig_ff_get = None
  _installed = False

# ---------------------------------------------------------------------------
# Pre-AP lead-departure launch accel cap boost (called from controlsd.py).
# When a camera-confirmed lead pulls away from a stop / low speed, smoothly
# lifts the Pre-AP low-speed accel ceiling (~0.70 m/s^2 off the line up to
# ~1.15 m/s^2) while LongControl still caps output at long_plan.aTarget.
# Tapers back to the normal Pre-AP cruising profile with hysteresis once ego
# catches up in speed / time-gap or rises toward cruising speed.
# ---------------------------------------------------------------------------
LAUNCH_CAP_V_BP = (0.0, 1.5, 4.0, 8.0, 12.5)   # m/s (0, 3.4, 9, 18, 28 mph)
LAUNCH_CAP_A_MAX = (0.70, 1.05, 1.15, 1.15, 0.90)  # m/s^2
LAUNCH_CAP_MODEL_PROB_MIN = 0.50
LAUNCH_CAP_ENTER_V_EGO_MAX = 10.0  # m/s (~22 mph)
LAUNCH_CAP_EXIT_V_EGO_MAX = 12.5   # m/s (~28 mph)
LAUNCH_CAP_ENTER_DV_MIN = 0.10     # m/s: lead actively pulling away faster than ego
LAUNCH_CAP_EXIT_DV_MIN = 0.00      # m/s: strictly off whenever closing (v_lead <= v_ego)
LAUNCH_CAP_LEAD_V_MIN = 0.12       # m/s: lead must actually be moving forward
LAUNCH_CAP_GAP_MIN_M = 2.5
LAUNCH_CAP_GAP_MAX_M = 45.0
LAUNCH_CAP_RISE_TAU_S = 0.05
LAUNCH_CAP_FALL_TAU_S = 0.35
# Standstill launch ceiling: a boost entered at or below this ego speed is a
# from-standstill launch and stays allowed while the gap opens; rolling boosts
# require d >= gap_set so we never lift the accel cap while inside the gap.
LAUNCH_CAP_STANDSTILL_V_MAX = 1.0
LAUNCH_CAP_GAP_FADE_M = 1.0


def _interp_launch_cap(v_ego: float) -> float:
  v = float(v_ego)
  if v <= LAUNCH_CAP_V_BP[0]:
    return LAUNCH_CAP_A_MAX[0]
  if v >= LAUNCH_CAP_V_BP[-1]:
    return LAUNCH_CAP_A_MAX[-1]
  for i in range(len(LAUNCH_CAP_V_BP) - 1):
    x0, x1 = LAUNCH_CAP_V_BP[i], LAUNCH_CAP_V_BP[i + 1]
    if v <= x1:
      t = (v - x0) / (x1 - x0)
      return LAUNCH_CAP_A_MAX[i] + t * (LAUNCH_CAP_A_MAX[i + 1] - LAUNCH_CAP_A_MAX[i])
  return LAUNCH_CAP_A_MAX[-1]


class PreAPLaunchCapBoost:
  """Smooth hysteresis boost to pid_accel_limits[1] when a confirmed lead pulls away."""

  def __init__(self) -> None:
    self.active = False
    self.from_standstill = False
    self.w = 0.0

  def reset(self) -> None:
    self.active = False
    self.from_standstill = False
    self.w = 0.0

  def apply(self, pid_accel_limits: tuple[float, float], *, dt: float,
            long_active: bool, should_stop: bool, fcw: bool,
            v_ego: float, a_target: float, t_follow: float,
            lead_present: bool, lead_v: float, lead_d: float,
            lead_model_prob: float) -> tuple[float, float]:
    a_min, base_a_max = float(pid_accel_limits[0]), float(pid_accel_limits[1])
    if not long_active or should_stop or fcw or not lead_present:
      self.reset()
      return a_min, base_a_max

    v_e = max(0.0, float(v_ego))
    v_l = float(lead_v)
    d = float(lead_d)
    dv = v_l - v_e
    confirmed = float(lead_model_prob) >= LAUNCH_CAP_MODEL_PROB_MIN
    in_range = LAUNCH_CAP_GAP_MIN_M < d < LAUNCH_CAP_GAP_MAX_M
    gap_set = max(0.5, float(t_follow)) * max(v_e, v_l) + 3.0

    # Strictly never boost when closing on a slower or stopped lead (dv <= 0).
    if dv <= LAUNCH_CAP_EXIT_DV_MIN or v_l < LAUNCH_CAP_LEAD_V_MIN or float(a_target) <= 0.0:
      self.reset()
      return a_min, base_a_max

    entered = False
    at_standstill = v_e <= LAUNCH_CAP_STANDSTILL_V_MAX
    outside_gap = d >= gap_set
    if not self.active:
      if (confirmed and in_range and v_e < LAUNCH_CAP_ENTER_V_EGO_MAX
          and dv >= LAUNCH_CAP_ENTER_DV_MIN and (at_standstill or outside_gap)):
        self.active = True
        self.from_standstill = at_standstill
        entered = True
    else:
      if not confirmed or not in_range or v_e >= LAUNCH_CAP_EXIT_V_EGO_MAX:
        self.active = False
        self.from_standstill = False

    if self.active:
      # Taper smoothly as speed approaches exit and as ego catches lead speed inside gap_set.
      v_fade = 1.0 if v_e <= 9.0 else max(0.0, (LAUNCH_CAP_EXIT_V_EGO_MAX - v_e) / (LAUNCH_CAP_EXIT_V_EGO_MAX - 9.0))
      if self.from_standstill:
        gap_fade = 1.0
      elif d >= gap_set:
        gap_fade = 1.0
      else:
        gap_fade = max(0.0, min(1.0, (d - (gap_set - LAUNCH_CAP_GAP_FADE_M)) / max(LAUNCH_CAP_GAP_FADE_M, 1e-3)))
      if d > gap_set or dv >= LAUNCH_CAP_ENTER_DV_MIN:
        catch_fade = 1.0
      else:
        catch_fade = max(0.0, min(1.0, dv / max(LAUNCH_CAP_ENTER_DV_MIN, 1e-3)))
      target_w = v_fade * gap_fade * catch_fade
    else:
      target_w = 0.0

    if entered:
      # Engage immediately on confirmed lead departure (no 0.5 s 0.30 m/s^2 flat spot;
      # LongControl still caps at a_target and VDAS/pedal smoothing shapes the ramp).
      self.w = target_w
    else:
      frame = max(0.0, min(0.1, float(dt)))
      tau = LAUNCH_CAP_RISE_TAU_S if target_w > self.w else LAUNCH_CAP_FALL_TAU_S
      self.w += min(1.0, frame / (tau + frame)) * (target_w - self.w)
      if target_w <= 0.0 and self.w < 1e-3:
        self.w = 0.0

    boost_cap = _interp_launch_cap(v_e)
    boosted = base_a_max + self.w * max(0.0, boost_cap - base_a_max)
    return a_min, max(base_a_max, boosted)
