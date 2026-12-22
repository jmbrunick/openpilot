"""Driver seat-presence detection via GTW_driverPresent CAN signal + non-Pre-AP fallback.

On Pre-AP Tesla Model S, the Gateway broadcasts GTW_status (CAN ID 0x348 / 840)
on Chassis CAN:
  - GTW_driverPresent   : bit 2 (byte 0, mask 0x04)
  - GTW_driverIsLeaving : bit 5 (byte 0, mask 0x20)

On vehicles without GTW_status, falls back cleanly to ignition/onroad start while
parked + face detected, resetting when offroad.
"""
from __future__ import annotations

from dataclasses import dataclass

GTW_STATUS_ADDR = 0x348  # 840 decimal in tesla_preap.dbc
GTW_DRIVER_PRESENT_MASK = 0x04  # 2|1@0+ (byte 0, bit 2)
GTW_DRIVER_IS_LEAVING_MASK = 0x20  # 5|1@0+ (byte 0, bit 5)

DEFAULT_LEAVE_DEBOUNCE_S = 4.0
DEFAULT_FALLBACK_DELAY_S = 1.5
PARKED_SPEED_MS = 0.5


def decode_gtw_status(data: bytes | bytearray) -> tuple[bool, bool] | None:
  """Decode (driver_present, driver_is_leaving) from a GTW_status (0x348) payload."""
  if not data or len(data) < 1:
    return None
  b0 = int(data[0])
  return (bool(b0 & GTW_DRIVER_PRESENT_MASK), bool(b0 & GTW_DRIVER_IS_LEAVING_MASK))


@dataclass(frozen=True)
class PresenceEvent:
  seated: bool
  seat_entered: bool
  seat_left: bool
  source: str  # "gtw" | "fallback" | "none"


class DriverPresenceTracker:
  """Tracks seat-entry and debounced seat-exit transitions."""

  def __init__(
    self,
    leave_debounce_s: float = DEFAULT_LEAVE_DEBOUNCE_S,
    fallback_delay_s: float = DEFAULT_FALLBACK_DELAY_S,
    parked_speed_ms: float = PARKED_SPEED_MS,
    allow_startup_in_motion: bool = True,
  ) -> None:
    self.leave_debounce_s = float(leave_debounce_s)
    self.fallback_delay_s = float(fallback_delay_s)
    self.parked_speed_ms = float(parked_speed_ms)
    # Cold boot while already rolling: the first fallback seat entry may happen in motion.
    self.allow_startup_in_motion = bool(allow_startup_in_motion)
    self._startup_entry_open = True

    self.has_gtw_signal = False
    self._gtw_present = False
    self._gtw_leaving = False
    self._gtw_last_rx = -1e9

    self.seated = False
    self._absent_since: float | None = None
    self._onroad_since: float | None = None

  def update_can_frame(self, address: int, data: bytes | bytearray, now: float) -> bool:
    """Ingest one raw CAN frame. Returns True if it was GTW_status."""
    if int(address) != GTW_STATUS_ADDR:
      return False
    decoded = decode_gtw_status(data)
    if decoded is None:
      return False
    self.has_gtw_signal = True
    self._gtw_present, self._gtw_leaving = decoded
    self._gtw_last_rx = float(now)
    return True

  def step(
    self,
    now: float,
    onroad: bool,
    v_ego: float,
    face_detected: bool,
  ) -> PresenceEvent:
    """Advance presence state and return any rising/falling seat transition."""
    now = float(now)

    # Offroad always ends an active seat session cleanly
    if not onroad:
      self._onroad_since = None
      self._absent_since = None
      if self.seated:
        self.seated = False
        return PresenceEvent(seated=False, seat_entered=False, seat_left=True, source="gtw" if self.has_gtw_signal else "fallback")
      return PresenceEvent(seated=False, seat_entered=False, seat_left=False, source="none")

    if self._onroad_since is None:
      self._onroad_since = now

    # Primary path: Pre-AP GTW_driverPresent signal
    if self.has_gtw_signal:
      if self._gtw_present:
        self._absent_since = None
        if not self.seated:
          self.seated = True
          return PresenceEvent(seated=True, seat_entered=True, seat_left=False, source="gtw")
        return PresenceEvent(seated=True, seat_entered=False, seat_left=False, source="gtw")

      # GTW_driverPresent is False -> debounce before resetting session
      if self.seated:
        if self._absent_since is None:
          self._absent_since = now
        elif (now - self._absent_since) >= self.leave_debounce_s:
          self.seated = False
          self._absent_since = None
          return PresenceEvent(seated=False, seat_entered=False, seat_left=True, source="gtw")
      return PresenceEvent(seated=self.seated, seat_entered=False, seat_left=False, source="gtw")

    # Fallback path: non-Pre-AP cars without GTW_status
    if not self.seated:
      speed_ok = abs(float(v_ego)) <= self.parked_speed_ms or (self.allow_startup_in_motion and self._startup_entry_open)
      if (now - self._onroad_since) >= self.fallback_delay_s and speed_ok and face_detected:
        self._startup_entry_open = False
        self.seated = True
        return PresenceEvent(seated=True, seat_entered=True, seat_left=False, source="fallback")
      return PresenceEvent(seated=False, seat_entered=False, seat_left=False, source="fallback")

    return PresenceEvent(seated=True, seat_entered=False, seat_left=False, source="fallback")
