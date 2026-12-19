"""Max Speed Updates Map Limit (EVMaxSpeedUpdatesMap).

When the toggle is On and the driver changes MAX with the cruise stalk while
engaged in Cap or Follow on a road with a known map limit:

* The new MAX takes effect immediately as the cruise target, in Cap too
  (raising MAX above the posted limit is no longer capped back down). The
  hold lasts until the road's posted limit changes, the driver disengages,
  or the toggle is turned Off.
* A 10 s settle timer starts and restarts on every further stalk change.
* When MAX has stayed unchanged for 10 s (still engaged, road still valid),
  that speed is saved as the road's limit through the existing manual
  override path (NAPSpeedLimitManual, same as the LIMIT-plate popup), so
  mapd stores it as a confirmed override and the LIMIT plate updates.

Offset: HUD MAX is the raw map limit plus the live offset (user offset,
hypermile). The saved value is therefore MAX minus that offset, so the
offset is not counted twice when the saved limit is used later. Manual
overrides are 5 mph steps from 5 to 85, so the result is rounded to the
nearest 5 mph.

A pending save is cancelled when the driver disengages, turns the toggle
Off, or the road's posted limit changes, or the map limit drops out before
the 10 s pass. Nothing is saved when the settled value already equals the
road's current limit. Params are written once, on the settle transition.

Toggle Off: this module does nothing and card behavior is unchanged.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from openpilot.common.constants import CV
from openpilot.selfdrive.nap import speed_units

PARAM_MAX_SPEED_UPDATES_MAP = "EVMaxSpeedUpdatesMap"
SETTLE_S = 10.0
POSTED_EPS_KPH = 0.5
STEP_EPS_KPH = 0.55
STALK_STEPS_KPH = (1.0, CV.MPH_TO_KPH, 5.0, 5.0 * CV.MPH_TO_KPH)
MANUAL_MIN_MPH = 5
MANUAL_MAX_MPH = 85
MANUAL_STEP_MPH = 5
V_CRUISE_UNSET = 255
# map speed modes (openpilot.selfdrive.mapd.constants)
MODE_CAP = 2
MODE_FOLLOW = 3


def read_enabled(params) -> bool:
  """EVMaxSpeedUpdatesMap, default On. Unreadable -> Off (keep old behavior)."""
  try:
    return bool(params.get_bool(PARAM_MAX_SPEED_UPDATES_MAP))
  except Exception:
    return False


def is_stalk_step(prev_kph: float | None, cur_kph: float) -> bool:
  """True when MAX moved by a Tesla stalk step (1 or 5 mph / kph)."""
  if prev_kph is None:
    return False
  if not (0.0 < prev_kph < V_CRUISE_UNSET) or not (0.0 < cur_kph < V_CRUISE_UNSET):
    return False
  delta = abs(float(cur_kph) - float(prev_kph))
  if delta <= 0.3:
    return False
  return any(abs(delta - s) < STEP_EPS_KPH for s in STALK_STEPS_KPH)


def limit_mph_for_max(max_kph: float, offset_kph: float, metric: bool = False) -> int | None:
  """Raw map limit (mph, nearest 5) that makes limit + offset equal MAX.
  metric: km/h, nearest 5, 5..150."""
  if metric:
    raw_kph = float(max_kph) - float(offset_kph)
    kph = int(math.floor(raw_kph / speed_units.STEP + 0.5)) * speed_units.STEP
    if not (speed_units.KPH_MIN <= kph <= speed_units.KPH_MAX):
      return None
    return kph
  raw_mph = (float(max_kph) - float(offset_kph)) * CV.KPH_TO_MPH
  mph = int(math.floor(raw_mph / MANUAL_STEP_MPH + 0.5)) * MANUAL_STEP_MPH
  if not (MANUAL_MIN_MPH <= mph <= MANUAL_MAX_MPH):
    return None
  return mph


def _same(a: float | None, b: float | None) -> bool:
  if a is None or b is None:
    return False
  return abs(float(a) - float(b)) < POSTED_EPS_KPH


def _valid(kph: float | None) -> bool:
  return kph is not None and 0.0 < float(kph) < V_CRUISE_UNSET


@dataclass
class MaxSpeedMapResult:
  hold_kph: float | None = None   # MAX to use as the cruise target now
  adjust: bool = False            # driver changed MAX on this cycle
  save_mph: int | None = None     # write this to NAPSpeedLimitManual now (once)


class MaxSpeedMapOverride:
  def __init__(self) -> None:
    self.reset()

  def reset(self) -> None:
    self.last_raw_kph: float | None = None
    self.hold_kph: float | None = None
    self.hold_posted_kph: float | None = None
    self.pending = False
    self.pending_since = 0.0
    self.pending_posted_kph: float | None = None

  def _cancel_pending(self) -> None:
    self.pending = False
    self.pending_posted_kph = None

  def update(
    self,
    *,
    enabled: bool,
    engaged: bool,
    mode: int,
    raw_kph: float,
    raw_posted_kph: float | None,
    offset_kph: float = 0.0,
    now: float,
    long_active: bool = True,
    self_wrote_pedal: bool = False,
    stalk_routed_elsewhere: bool = False,
    take_speed_now: bool = False,
    metric: bool = False,
  ) -> MaxSpeedMapResult:
    """One card cycle. raw_posted_kph is the raw map limit (no offset)."""
    maps_control = mode in (MODE_CAP, MODE_FOLLOW)
    if take_speed_now and enabled and engaged:
      # Double SET / take-speed-now: MAX goes back to the posted limit.
      self.reset()
    if not enabled or not engaged or not maps_control:
      self.reset()
      if long_active and _valid(raw_kph):
        self.last_raw_kph = float(raw_kph)
      return MaxSpeedMapResult()

    posted_ok = raw_posted_kph is not None and float(raw_posted_kph) > 0.0

    # Road's posted limit changed: the new road owns MAX again.
    if posted_ok:
      if self.hold_kph is not None and not _same(self.hold_posted_kph, raw_posted_kph):
        self.hold_kph = None
        self.hold_posted_kph = None
      if self.pending and not _same(self.pending_posted_kph, raw_posted_kph):
        self._cancel_pending()

    adjust = False
    if long_active and _valid(raw_kph):
      if (not self_wrote_pedal and not stalk_routed_elsewhere
          and is_stalk_step(self.last_raw_kph, raw_kph)):
        adjust = True
      self.last_raw_kph = float(raw_kph)

    if adjust and posted_ok:
      self.hold_kph = float(raw_kph)
      self.hold_posted_kph = float(raw_posted_kph)
      self.pending = True
      self.pending_since = float(now)
      self.pending_posted_kph = float(raw_posted_kph)
    elif adjust:
      # No valid road: nothing to save to, and no override of an unknown limit.
      self._cancel_pending()

    save_mph = None
    if self.pending and posted_ok and float(now) - self.pending_since >= SETTLE_S:
      self._cancel_pending()
      if self.hold_kph is not None:
        mph = limit_mph_for_max(self.hold_kph, offset_kph, metric)
        cur_mph = int(round(float(raw_posted_kph) * (1.0 if metric else CV.KPH_TO_MPH)))
        if mph is not None and mph != cur_mph:
          save_mph = mph

    return MaxSpeedMapResult(self.hold_kph, adjust, save_mph)


def save_manual_limit(mph: int, seq: float, params=None, metric: bool = False) -> bool:
  """Save through the LIMIT-popup manual override path (NAPSpeedLimitManual).
  mph is in display units (km/h when metric)."""
  try:
    from openpilot.selfdrive.mapd.limit_source import request_manual
    return bool(request_manual(int(mph), float(seq), params, metric=metric))
  except Exception:
    return False
