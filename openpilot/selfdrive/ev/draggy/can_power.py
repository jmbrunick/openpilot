"""Pre-AP motor power from bus 0 DI_torque1 (opendbc tesla_preap.dbc).

BO_ 264 DI_torque1 (0x108), bus 0 on the Pre-AP Model S:
  SG_ DI_torqueMotor : 16|13@1- (0.25,0) [-750|750] "Nm"   SNA -4096 (raw)
  SG_ DI_motorRPM    : 32|16@1- (1,0) [-17000|17000] "RPM" SNA -32768 (raw)
Both signals are little-endian (Intel) and signed. Torque is positive while
driving and negative while regenerating; RPM is positive in Drive.

  P_kW = torque_Nm * rpm * 2*pi / 60 / 1000
  hp   = kW * 1.34102
"""
from __future__ import annotations

import math

DI_TORQUE1_ADDR = 0x108
DI_TORQUE1_BUS = 0
TORQUE_SCALE = 0.25
TORQUE_SNA_RAW = -4096
RPM_SNA_RAW = -32768
KW_TO_HP = 1.34102


def _signed(value: int, bits: int) -> int:
  return value - (1 << bits) if value & (1 << (bits - 1)) else value


def decode_di_torque1(dat: bytes) -> tuple[float, float] | None:
  """Return (motor torque Nm, motor RPM) or None if the frame is short or SNA."""
  if dat is None or len(dat) < 6:
    return None
  raw = int.from_bytes(bytes(dat[:8]).ljust(8, b"\x00"), "little")
  tq_raw = _signed((raw >> 16) & 0x1FFF, 13)
  rpm_raw = _signed((raw >> 32) & 0xFFFF, 16)
  if tq_raw == TORQUE_SNA_RAW or rpm_raw == RPM_SNA_RAW:
    return None
  return tq_raw * TORQUE_SCALE, float(rpm_raw)


def motor_power_kw(torque_nm: float, rpm: float) -> float:
  return float(torque_nm) * float(rpm) * 2.0 * math.pi / 60.0 / 1000.0


def kw_to_hp(kw: float) -> float:
  return float(kw) * KW_TO_HP
