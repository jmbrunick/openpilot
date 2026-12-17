"""Tiered auto-confirm decision for one open speed-sign prompt. Pure; no I/O.

Justin, Dec 8 2026. Daytime auto-confirm is on by default since Dec 17 2026 (NAPSpeedSignAutoConfirm = 1); night stays manual
until the thresholds are validated on ev-alpha drive data.

  school        never auto-confirms, in either tier (prompt stays for the driver)
  construction  never persisted; with NAPSpeedSignConstructionTemp = 1 a solid read is
                applied as a this-drive Temp limit, only if it does not RAISE the limit
  tier 1        conf >= T_high, >= 2 agreeing reads, no conflicting read, context known:
                confirm on the sign alone (no OSM / Tesla cross-check)
  tier 2        T_low <= conf < T_high, >= 2 agreeing reads, no conflict, context known,
                car past the sign: confirm only when raw OSM and the debounced Tesla base
                limit are both known and EQUAL, and the sign is within 5 mph (inclusive,
                either direction) of that agreed limit. One map missing, or the two maps
                disagreeing: manual (Justin Dec 9 2026, replaces "within 5 of either map")
  daytime       tier 1 and tier 2 only run in daylight (Justin Dec 13 2026), unless allow_night. Dusk, night or an unknown
                sun position (no GPS time) -> manual, reason "night" / "daytime_unknown". The sun check
                is daylight.py (solar elevation >= 3 deg). Construction Temp is not gated by it.
  digit reader  digit_agree False (the digit reader ran and disagreed with v8) is ALWAYS manual,
                reason "digit_disagrees". With require_digit_agree, digit_agree None (no digit reader on
                this build) is manual too, reason "digit_missing". require_digit_agree defaults False.
  already       the road section the car is on is already a confirmed sign override (a Yes or an
  confirmed     earlier auto-confirm; liveMapDataNAP source "sign") at the same mph and way as this
                read -> action SKIP, reason "already_confirmed": no prompt, nothing stored again, day
                or night. A different mph, or no confirmed override, prompts as before.
  else          manual

Defaults from the Dec 8 offline analysis (docs-nap/speed-sign-autoconfirm.md):
T_high 0.95 — on the v8 reader this is reached by almost no reads, so tier 1 is
effectively dormant until field data validates a lower value. T_low 0.85.
"""
from __future__ import annotations

from dataclasses import dataclass

T_HIGH = 0.95
T_LOW = 0.85
MAP_WINDOW_MPH = 5    # Justin Dec 9 2026: tier-2 window tightened from 15 to 5 mph
MIN_AGREE_READS = 2

MANUAL = "manual"
CONFIRM = "confirm"
TEMP = "temp"
WAIT = "wait"
SKIP = "skip"        # already confirmed on this road: close the prompt, store nothing
MPH_TO_MS = 0.44704


@dataclass(frozen=True)
class Decision:
  action: str          # manual | confirm | temp | wait | skip
  tier: int = 0        # 1 / 2 for confirm, 0 otherwise
  reason: str = ""
  source: str = ""     # "sign" (tier 1), "osm" (tier 2: both maps agree), "temp"


def map_limits(md) -> tuple[int | None, int | None, int | None]:
  """(raw OSM mph, debounced Tesla base mph, current published limit mph); None when unknown."""
  if md is None:
    return None, None, None
  try:
    osm = int(getattr(md, "osmRawMph", 0) or 0)
  except (TypeError, ValueError):
    osm = 0
  try:
    tesla = int(getattr(md, "teslaBaseMph", 0) or 0) if bool(getattr(md, "teslaValid", False)) else 0
  except (TypeError, ValueError):
    tesla = 0
  cur = None
  try:
    if bool(getattr(md, "speedLimitValid", False)):
      v = float(getattr(md, "speedLimit", 0.0) or 0.0)
      cur = int(round(v / 0.44704)) if v > 0 else None
  except (TypeError, ValueError):
    cur = None
  return (osm if osm > 0 else None), (tesla if tesla > 0 else None), cur


def confirmed_override_mph(md, way_id: int) -> int | None:
  """mph of the confirmed sign override mapd is applying on way_id right now, else None.

  liveMapDataNAP.source == "sign" means speedLimit is a stored override (a driver Yes or an auto-confirm);
  "temp" (this-drive construction limit), "tesla" and "osm" are not confirmations. The override only
  counts on the way the sign was read on, so a different road never suppresses a prompt."""
  if md is None or int(way_id or 0) <= 0:
    return None
  try:
    if str(getattr(md, "source", "") or "") != "sign" or not bool(getattr(md, "speedLimitValid", False)):
      return None
    if bool(getattr(md, "tempActive", False)) or int(getattr(md, "wayId", 0) or 0) != int(way_id):
      return None
    v = float(getattr(md, "speedLimit", 0.0) or 0.0)
  except (TypeError, ValueError):
    return None
  return int(round(v / MPH_TO_MS)) if v > 0 else None


def within_window(mph: int, osm: int | None, tesla: int | None, window: int = MAP_WINDOW_MPH) -> str:
  """'osm' when raw OSM and the Tesla base are both known, equal, and the sign is within `window` mph
  (inclusive, either direction) of that agreed limit; else ''.

  Justin Dec 9 2026: tier 2 needs both maps to agree. "osm" is kept as the stored auto source because
  mapd/speed_overrides.py only accepts auto in ("tesla", "osm", "sign")."""
  if osm is None or tesla is None or int(osm) != int(tesla):
    return ""
  return "osm" if abs(int(mph) - int(osm)) <= window else ""


def maps_agree(osm: int | None, tesla: int | None) -> bool:
  return osm is not None and tesla is not None and int(osm) == int(tesla)


def decide(p, md, *, t_high: float = T_HIGH, t_low: float = T_LOW, past_sign: bool = False,
           construction_temp: bool = False, window: int = MAP_WINDOW_MPH,
           daytime: bool | None = None, require_digit_agree: bool = False,
           allow_night: bool = False) -> Decision:
  """p: confirm.Proposal (mph, conf, reads, agree_conf, conflict, ctx_known, school, construction,
  digit_agree). daytime: True / False from daylight.is_daytime, None when unknown. It fails closed:
  tier 1 and tier 2 need daytime is True, unless allow_night (NAPSpeedSignAutoConfirmNight, default off) is set.
  allow_night only lifts the daylight block; school, construction, maps and digit-reader gates stay."""
  if p is None or int(getattr(p, "mph", 0) or 0) <= 0:
    return Decision(MANUAL, reason="no_prompt")
  mph = int(p.mph)
  if bool(getattr(p, "school", False)):
    return Decision(MANUAL, reason="school")
  if getattr(p, "digit_agree", None) is False:
    return Decision(MANUAL, reason="digit_disagrees")   # the digit reader ran and read another mph
  if not bool(getattr(p, "ctx_known", False)):
    return Decision(MANUAL, reason="no_context")
  reads = int(getattr(p, "reads", 0) or 0)
  conflict = bool(getattr(p, "conflict", False))
  ac = float(getattr(p, "agree_conf", 0.0) or 0.0)
  conf = ac if ac > 0.0 else float(p.conf)
  solid = reads >= MIN_AGREE_READS and not conflict and conf >= float(t_low)
  osm, tesla, cur = map_limits(md)
  if bool(getattr(p, "construction", False)):
    # Never a persistent override. Temp only, and only when it cannot raise the limit.
    if not construction_temp:
      return Decision(MANUAL, reason="construction")
    if not solid:
      return Decision(MANUAL, reason="construction_weak")
    if cur is None:
      return Decision(MANUAL, reason="construction_no_limit")
    if mph > cur:
      return Decision(MANUAL, reason="construction_raises")
    return Decision(TEMP, reason="construction", source="temp")
  if confirmed_override_mph(md, int(getattr(p, "way_id", 0) or 0)) == mph:
    return Decision(SKIP, reason="already_confirmed")   # day or night; a different mph never gets here
  if conflict:
    return Decision(MANUAL, reason="conflict")
  if reads < MIN_AGREE_READS:
    return Decision(MANUAL, reason="single_read")
  if conf < float(t_low):
    return Decision(MANUAL, reason="low_conf")
  if daytime is not True and not allow_night:
    return Decision(MANUAL, reason="night" if daytime is False else "daytime_unknown")
  if require_digit_agree and getattr(p, "digit_agree", None) is not True:
    return Decision(MANUAL, reason="digit_missing")
  if conf >= float(t_high):
    return Decision(CONFIRM, tier=1, reason="tier1", source="sign")
  if not past_sign:
    # The maps still describe the zone before the sign: compare once the car is past it.
    return Decision(WAIT, reason="before_zone")
  if osm is None and tesla is None:
    return Decision(MANUAL, reason="no_map")
  if not maps_agree(osm, tesla):
    # Justin Dec 9 2026: one map missing, or the two maps disagree -> the driver decides.
    return Decision(MANUAL, reason="one_map_missing" if (osm is None or tesla is None) else "maps_disagree")
  src = within_window(mph, osm, tesla, window)
  if not src:
    return Decision(MANUAL, reason="map_disagrees")
  return Decision(CONFIRM, tier=2, reason="tier2", source=src)
