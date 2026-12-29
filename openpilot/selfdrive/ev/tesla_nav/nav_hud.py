"""Glanceable onroad nav icon state + placement (no raylib, unit-testable).

Shows a small icon-only badge on the bottom-left of the comma 3X onroad view
ONLY while tesla_navd is actively receiving a live destination from the Tesla
(status file state == "active", fresh, sync toggle On). Hidden otherwise.

Reads tesla_navd's status JSON (cached by mtime, re-checked at most every
CHECK_PERIOD_S) and params; opens no msgq sockets.
"""
from __future__ import annotations

import json
import os
import time
from pathlib import Path
from typing import Any

from openpilot.selfdrive.ev.tesla_nav.config import STATUS_PATH
from openpilot.selfdrive.ev.tesla_nav.turn_speed import (
  MAX_APPROACH_DIST_M,
  NAV_STALE_S,
  classify_maneuver_speed,
)

CHECK_PERIOD_S = 1.0
STATUS_STALE_S = 90.0   # tesla_navd polls every 10-60 s; older than this = not live
ICON_SIZE = 72.0

HIDDEN = "hidden"
LINKED = "linked"      # live Tesla destination synced
SLOWING = "slowing"    # linked + pre-turn speed ceiling being applied now


def nav_icon_state(
  status: dict[str, Any] | None,
  *,
  sync_enabled: bool,
  now: float,
  turn_slow_active: bool = False,
) -> str:
  """HIDDEN / LINKED / SLOWING from tesla_navd's status snapshot."""
  if not sync_enabled or not isinstance(status, dict):
    return HIDDEN
  if str(status.get("state") or "") != "active":
    return HIDDEN
  try:
    last_poll = float(status.get("last_poll_ts") or 0.0)
  except (TypeError, ValueError):
    return HIDDEN
  if last_poll <= 0.0 or now - last_poll > STATUS_STALE_S or last_poll - now > STATUS_STALE_S:
    return HIDDEN
  has_dest = bool(str(status.get("destination") or "").strip()) or (
    status.get("latitude") is not None and status.get("longitude") is not None)
  if not has_dest:
    return HIDDEN
  return SLOWING if turn_slow_active else LINKED


def turn_slow_active_from_nav(
  *,
  enabled: bool,
  valid: bool,
  maneuver_type: str,
  maneuver_modifier: str,
  maneuver_distance_m: float,
  age_s: float,
) -> bool:
  """True when the pre-turn ceiling logic would be capping for this navInstruction."""
  if not enabled or not valid:
    return False
  try:
    d = float(maneuver_distance_m)
    age = float(age_s)
  except (TypeError, ValueError):
    return False
  if not (0.0 <= age <= NAV_STALE_S and 0.0 < d <= MAX_APPROACH_DIST_M):
    return False
  return classify_maneuver_speed(maneuver_type, maneuver_modifier) is not None


def nav_icon_rect(
  content: tuple[float, float, float, float],
  *,
  radar_hud: bool,
  dm_icon_visible: bool,
  alert_active: bool,
  is_rhd: bool = False,
  size: float = ICON_SIZE,
) -> tuple[float, float, float, float] | None:
  """Icon box (x, y, w, h) in the bottom-left, clear of every existing element.

  Layout on the 3X (content ~= 2100x1020 inside the 30 px border):
    * driver-monitoring icon: bottom-left circle, content x+30..x+222, bottom 222 px
    * radar HUD panel (NAPRadarHud): content x+24..x+1004, bottom 400 px
    * speed-sign plate + Yes/No/Temp buttons: left column content x+60..x+260
    * small/mid alerts cover the bottom 271 / 420 px across the full width
  So: alerts showing -> hide (same as the driver icon). Radar HUD on -> sit just
  above the radar panel, right of the sign column. Otherwise -> bottom-left,
  right of the driver icon (at the corner itself if that icon is hidden).
  RHD moves the driver icon to the right, so the left corner is free.
  """
  if alert_active:
    return None
  cx, cy, _, ch = (float(v) for v in content)
  bottom = cy + ch
  if radar_hud:
    radar_top = bottom - min(380.0, ch - 24.0) - 20.0
    return (cx + 60.0 + 200.0 + 24.0, radar_top - 16.0 - size, size, size)
  x = cx + 222.0 + 24.0 if (dm_icon_visible and not is_rhd) else cx + 30.0
  return (x, bottom - 24.0 - size, size, size)


class NavHudStateReader:
  """Cached, non-blocking reader for the icon state."""

  def __init__(self, params: Any = None, status_path: Path | str | None = None, clock=time.time) -> None:  # noqa: TID251
    self._params = params
    self.status_path = Path(status_path) if status_path is not None else STATUS_PATH
    self.clock = clock
    self._last_check = -1e9
    self._mtime = None
    self._status: dict[str, Any] | None = None
    self._sync_enabled = False

  @property
  def params(self) -> Any:
    if self._params is None:
      from openpilot.common.params import Params
      self._params = Params()
    return self._params

  def _refresh(self, now_mono: float) -> None:
    if now_mono - self._last_check < CHECK_PERIOD_S:
      return
    self._last_check = now_mono
    try:
      self._sync_enabled = bool(self.params.get_bool("EVTeslaNavEnabled"))
    except Exception:
      self._sync_enabled = False
    try:
      mtime = os.path.getmtime(self.status_path)
    except OSError:
      self._status = None
      self._mtime = None
      return
    if mtime != self._mtime:
      self._mtime = mtime
      try:
        raw = json.loads(self.status_path.read_text(encoding="utf-8"))
        self._status = raw if isinstance(raw, dict) else None
      except (OSError, ValueError):
        self._status = None

  def read(self, turn_slow_active: bool = False, now_mono: float | None = None) -> str:
    self._refresh(time.monotonic() if now_mono is None else now_mono)
    try:
      return nav_icon_state(self._status, sync_enabled=self._sync_enabled,
                            now=float(self.clock()), turn_slow_active=turn_slow_active)
    except Exception:
      return HIDDEN
