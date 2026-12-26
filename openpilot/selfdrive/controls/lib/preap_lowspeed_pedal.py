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

  _wrapped_zt_get._nap_lowspeed_pedal_fix = True
  _wrapped_ff_get._nap_lowspeed_pedal_fix = True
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
