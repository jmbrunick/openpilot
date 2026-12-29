"""Stop-sign departure confirmation and the shared flashing-red state.

Justin (Dec 29, 2026): at a stop sign, once the car has dropped below 1 mph and
his foot then leaves the brake (driverBrakeApplied true -> false), the stop is
confirmed and the car may move again. A flashing red is treated as a stop sign.
A solid red light keeps holding as before.

StopDeparture is fed every card step with speed and driverBrakeApplied.

State between processes uses two params (JSON), because stoplightd (camera),
card (co-op braking) and plannerd are separate processes:
  EVFlashingRedState    written by stoplightd: {"flashing": bool, "t": monotonic}
  EVFlashingRedDeparted written by card: {"t": monotonic} when a qualified
                        brake release happened at a stop sign / flashing red
"""
from __future__ import annotations

import json
import time

from openpilot.common.constants import CV

PARAM_ENABLED = "EVFlashingRed"
PARAM_STATE = "EVFlashingRedState"
PARAM_DEPARTED = "EVFlashingRedDeparted"

DEPART_SPEED_MS = 1.0 * CV.MPH_TO_MS   # below 1 mph
STATE_STALE_S = 3.0
DEPARTED_HOLD_S = 12.0                # a departure stays valid this long (or until well underway)
UNDERWAY_MS = 10.0 * CV.MPH_TO_MS


class StopDeparture:
  """Tracks 'dropped below 1 mph, brake was on, then brake released'."""

  def __init__(self) -> None:
    self.prev_brake = False
    self.below_since_brake = False   # speed went below 1 mph while the brake was held
    self.brake_seen = False

  def reset(self) -> None:
    self.below_since_brake = False
    self.brake_seen = False

  def update(self, v_ego: float, brake: bool) -> bool:
    """Returns True on the step where a qualifying release happens."""
    brake = bool(brake)
    v = float(v_ego)
    released = False
    if brake:
      if not self.prev_brake:
        # New brake application: only counts if the car gets below 1 mph while held.
        self.below_since_brake = v < DEPART_SPEED_MS - 1e-6
        self.brake_seen = True
      elif v < DEPART_SPEED_MS - 1e-6:
        self.below_since_brake = True
    else:
      if self.prev_brake and self.brake_seen and self.below_since_brake:
        released = True
      if self.prev_brake:
        self.brake_seen = False
        self.below_since_brake = False
    self.prev_brake = brake
    return released


def _read_json(params, key) -> dict:
  try:
    raw = params.get(key)
    if not raw:
      return {}
    if isinstance(raw, bytes):
      raw = raw.decode()
    if isinstance(raw, dict):
      return raw
    return json.loads(raw)
  except Exception:
    return {}


def _write_json(params, key, value: dict) -> None:
  try:
    params.put(key, value)
  except Exception:
    pass


def enabled(params) -> bool:
  try:
    raw = params.get(PARAM_ENABLED, return_default=True)
    return True if raw is None else bool(raw)
  except Exception:
    return True


def publish_flashing(params, flashing: bool, now: float | None = None, yellow: bool = False) -> None:
  _write_json(params, PARAM_STATE, {"flashing": bool(flashing), "yellow": bool(yellow),
                                   "t": float(time.monotonic() if now is None else now)})


def flashing_yellow_confirmed(params, now: float | None = None) -> bool:
  d = _read_json(params, PARAM_STATE)
  if not d or not bool(d.get("yellow")) or bool(d.get("flashing")):
    return False
  try:
    age = (time.monotonic() if now is None else now) - float(d.get("t", -1e9))
  except (TypeError, ValueError):
    return False
  return 0.0 <= age <= STATE_STALE_S


def flashing_confirmed(params, now: float | None = None) -> bool:
  d = _read_json(params, PARAM_STATE)
  if not d or not bool(d.get("flashing")):
    return False
  t = float(d.get("t", -1e9))
  now = time.monotonic() if now is None else now
  return 0.0 <= now - t <= STATE_STALE_S


def publish_departed(params, now: float | None = None) -> None:
  _write_json(params, PARAM_DEPARTED, {"t": float(time.monotonic() if now is None else now)})


def departed(params, v_ego: float, now: float | None = None) -> bool:
  d = _read_json(params, PARAM_DEPARTED)
  if not d:
    return False
  now = time.monotonic() if now is None else now
  age = now - float(d.get("t", -1e9))
  return 0.0 <= age <= DEPARTED_HOLD_S and float(v_ego) < UNDERWAY_MS


def note_confirmed_flashing_red(lat: float, lon: float, heading: float, drive: str = "",
                               road_name: str = "", now: float | None = None):
  """Save a confirmed flashing red as a pending stop, the same way learned stops are saved.

  Uses the personal map store (map_user.sqlite). When the learn-stops module is
  present its pending convention (record-only, no auto promotion) is followed.
  Returns the saved row or None. Never raises.
  """
  try:
    from openpilot.selfdrive.ev.map_bundle import KIND_STOP
    from openpilot.selfdrive.ev.map_personal import PersonalMapStore
    promote = 2
    try:
      import openpilot.selfdrive.ev.learn_stops  # noqa: F401  (PR #499)
      promote = 999999
    except Exception:
      pass
    store = PersonalMapStore()
    try:
      return store.upsert_learned_control(
        kind=KIND_STOP, lat=float(lat), lon=float(lon), heading=float(heading), drive=str(drive),
        status="pending", road_name=road_name, score=0.8, now=now, auto_promote_passes=promote,
      )
    finally:
      try:
        store.close()
      except Exception:
        pass
  except Exception:
    return None
