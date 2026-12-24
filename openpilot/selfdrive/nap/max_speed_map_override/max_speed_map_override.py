"""Max Speed Updates Map Limit (EVMaxSpeedUpdatesMap).

When the toggle is On and the driver changes MAX with the cruise stalk while
engaged in Cap or Follow on a road with a known map limit:

* The new MAX takes effect immediately as the cruise target, in Cap too
  (raising MAX above the posted limit is no longer capped back down). The
  hold lasts until the road's posted limit changes, a speed sign is confirmed,
  the driver disengages, or the toggle is turned Off.
* Changing MAX never saves to the map data by itself, no matter how long it
  sits. Instead, when the stalk change leaves MAX different from the road's
  current limit (MAX minus offset, rounded to 5), a pending map-limit change is
  tracked: anchored at the car's location (way_id, lat, lon, heading) on the
  first bump, with a 5 s commit window. Every further stalk change keeps the
  first-bump anchor and restarts the 5 s window from that latest change.
* Pulling the engage stalk toward the driver (Pre-AP MAIN pull, counted by
  carState.napStalkSeq) while openpilot is engaged and the window is open
  commits the pending speed as a forward-only limit region from the first-bump
  anchor through NAPSpeedLimitManual. mapd stores it and republishes the
  road's limit, so the HUD speed limit follows on its next map update.
* The pending change is cleared, without saving, when the 5 s window passes
  with no pull, when MAX is adjusted back to the road's current limit, or when
  the driver disengages, turns the toggle Off, confirms a speed sign, does a
  double SET (take-speed-now), the road's posted limit changes, or the map
  limit drops out.

Offset: HUD MAX is the raw map limit plus the live offset (user offset,
hypermile). The saved value is therefore MAX minus that offset, so the
offset is not counted twice when the saved limit is used later. Manual
overrides are 5 mph steps from 5 to 85, so the result is rounded to the
nearest 5 mph.

Toggle Off: this module does nothing and card behavior is unchanged.
"""
from __future__ import annotations

import json
import math
from dataclasses import dataclass

from openpilot.common.constants import CV
from openpilot.selfdrive.nap import speed_units

PARAM_MAX_SPEED_UPDATES_MAP = "EVMaxSpeedUpdatesMap"
PARAM_SIGN_PROMPT = "NAPSpeedSignPrompt"
COMMIT_WINDOW_S = 5.0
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


def read_sign_confirm_seq(params) -> int | None:
  """Return the prompt id when the latest NAPSpeedSignPrompt was answered Yes."""
  try:
    raw = params.get(PARAM_SIGN_PROMPT)
    if raw is None or raw == b"" or raw == "":
      return None
    if isinstance(raw, (bytes, bytearray)):
      raw = raw.decode()
    d = json.loads(raw) if isinstance(raw, str) else dict(raw)
    if isinstance(d, dict) and d.get("answered") and d.get("yes") and d.get("id") is not None:
      return int(d["id"])
  except Exception:
    return None
  return None


def _valid_anchor(anchor: dict | None) -> dict | None:
  if not isinstance(anchor, dict):
    return None
  try:
    way_id = int(anchor.get("way_id") or 0)
    lat = float(anchor["lat"])
    lon = float(anchor["lon"])
    heading = float(anchor["heading"])
  except (KeyError, TypeError, ValueError):
    return None
  if way_id <= 0 or not (math.isfinite(lat) and math.isfinite(lon) and math.isfinite(heading)):
    return None
  return {"way_id": way_id, "lat": lat, "lon": lon, "heading": heading}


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
  save_mph: int | None = None     # write this to NAPSpeedLimitManual now (once), on a stalk pull
  save_anchor: dict | None = None # first-bump location {way_id, lat, lon, heading}
  committed_by_pull: bool = False # True on the cycle an engage-stalk pull committed the pending limit
  released_by_sign: bool = False  # True on the cycle a confirmed sign released the hold


class MaxSpeedMapOverride:
  def __init__(self) -> None:
    self._last_sign_confirm_seq: int | None = None
    self.reset()

  def reset(self) -> None:
    self.last_raw_kph: float | None = None
    self.hold_kph: float | None = None
    self.hold_posted_kph: float | None = None
    self.pending = False
    self.pending_since = 0.0
    self.pending_posted_kph: float | None = None
    self.pending_anchor: dict | None = None

  def _cancel_pending(self) -> None:
    self.pending = False
    self.pending_posted_kph = None
    self.pending_anchor = None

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
    anchor: dict | None = None,
    sign_confirm_seq: int | None = None,
    stalk_pull: bool = False,
  ) -> MaxSpeedMapResult:
    """One card cycle. raw_posted_kph is the raw map limit (no offset).
    stalk_pull: the driver pulled the engage stalk toward them this cycle."""
    # Track confirmed-sign events even while disengaged so a stale confirmation
    # does not trigger later, while a fresh confirmation immediately releases any
    # stalk hold and cancels any pending stalk save.
    sign_confirmed = False
    if sign_confirm_seq is not None:
      seq_i = int(sign_confirm_seq)
      if seq_i != self._last_sign_confirm_seq:
        if self._last_sign_confirm_seq is not None or self.hold_kph is not None or self.pending:
          sign_confirmed = True
        self._last_sign_confirm_seq = seq_i

    maps_control = mode in (MODE_CAP, MODE_FOLLOW)
    if take_speed_now and enabled and engaged:
      # Double SET / take-speed-now: MAX goes back to the posted limit.
      self.reset()
      stalk_pull = False  # the second pull of a double SET is take-speed-now, not a commit
    if not enabled or not engaged or not maps_control:
      self.reset()
      if long_active and _valid(raw_kph):
        self.last_raw_kph = float(raw_kph)
      return MaxSpeedMapResult()

    posted_ok = raw_posted_kph is not None and float(raw_posted_kph) > 0.0

    released_by_sign = False
    if sign_confirmed:
      self.hold_kph = None
      self.hold_posted_kph = None
      self._cancel_pending()
      released_by_sign = True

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
      # Anchor at the first stalk bump of this adjustment sequence, not when it is committed.
      if not self.pending or self.pending_anchor is None:
        self.pending_anchor = _valid_anchor(anchor)
      self.hold_kph = float(raw_kph)
      self.hold_posted_kph = float(raw_posted_kph)
      self.pending = True
      self.pending_since = float(now)
      self.pending_posted_kph = float(raw_posted_kph)
    elif adjust:
      # No valid road: nothing to save to, and no override of an unknown limit.
      self._cancel_pending()

    def pending_mph() -> int | None:
      """Pending limit (display units) when it differs from the road's current limit."""
      if not (self.pending and posted_ok and self.hold_kph is not None):
        return None
      mph = limit_mph_for_max(self.hold_kph, offset_kph, metric)
      cur_mph = int(round(float(raw_posted_kph) * (1.0 if metric else CV.KPH_TO_MPH)))
      if mph is None or mph == cur_mph:
        return None
      return mph

    # MAX adjusted back to the road's current limit: nothing left to commit.
    if adjust and self.pending and posted_ok and pending_mph() is None:
      self._cancel_pending()

    # 5 s commit window passed with no engage-stalk pull: drop the pending change.
    if self.pending and float(now) - self.pending_since >= COMMIT_WINDOW_S:
      self._cancel_pending()

    save_mph = None
    save_anchor = None
    committed = False
    if stalk_pull and self.pending and posted_ok:
      mph = pending_mph()
      anchor_out = self.pending_anchor
      self._cancel_pending()
      if mph is not None:
        save_mph = mph
        save_anchor = anchor_out
        committed = True

    return MaxSpeedMapResult(self.hold_kph, adjust, save_mph, save_anchor, committed, released_by_sign)


def save_manual_limit(mph: int, seq: float, params=None, metric: bool = False,
                      anchor: dict | None = None) -> bool:
  """Save a forward-only stalk limit override through NAPSpeedLimitManual.
  mph is in display units (km/h when metric)."""
  try:
    from openpilot.selfdrive.mapd.limit_source import request_manual
    return bool(request_manual(int(mph), float(seq), params, metric=metric,
                               anchor=_valid_anchor(anchor), forward_only=True))
  except Exception:
    return False
