"""Speed limit source selection (PR #391 design).

A) EVSpeedLimitPreferOsm: global source toggle. Off (default) keeps the
   existing order: confirmed sign > Tesla-learned > live Tesla > OSM.
   On: confirmed sign > OSM (Tesla is still read and shown, never used).
   Per road: the driver's manual override from the LIMIT popup (B / C).
B/C) NAPSpeedLimitManual {"mph", "seq"} from the LIMIT-plate long-press popup
   (arrows / tap on the Tesla or OSM value / Save). mapd keys it to the way and
   heading the car is on now and stores it as a confirmed override row starting
   at the car (both directions from there on, never behind; #387). Clear uses
   NAPSpeedSignClearOverride.
Optional rule: EVSpeedLimitOsmFallback (default On). When the Tesla value
   that would win (learned or live) and the tagged OSM limit differ by more
   than FALLBACK_DIFF_MPH, OSM is used and the spot goes on the sign review
   list. Estimated (road-type default) OSM never triggers it.
"""
from __future__ import annotations

import json

from openpilot.selfdrive.mapd.tesla_limit import MPH_TO_MS, SOURCE_LEARNED, SOURCE_TESLA, select_current
from openpilot.selfdrive.nap import speed_units

PARAM_PREFER_OSM = "EVSpeedLimitPreferOsm"
PARAM_OSM_FALLBACK = "EVSpeedLimitOsmFallback"
PARAM_MANUAL = "NAPSpeedLimitManual"
FALLBACK_DIFF_MPH = 20
FALLBACK_DIFF_KPH = 30
SOURCE_OSM_FALLBACK = "osm_fallback"


def choose_current(sign_ms: float | None, tesla_mph: int, osm_ms: float, learned_ms: float | None = None, *,
                   prefer_osm: bool = False, fallback_on: bool = True, osm_tagged_mph: int = 0,
                   hold_ms: float | None = None, osm_estimated: bool = True, metric: bool = False
                   ) -> tuple[float, str | None, bool]:
  """(limit m/s, source, disagreement fallback fired).

  source as select_current ("sign" / "tesla_learned" / "tesla" / None for OSM),
  plus SOURCE_OSM_FALLBACK when the > 20 mph rule picked OSM."""
  if sign_ms is not None:
    return float(sign_ms), "sign", False
  # A held Yes (SignHold, #392) is a confirmed sign: it beats the source choice too.
  if hold_ms is not None and hold_ms > 0:
    return float(hold_ms), "sign", False
  if prefer_osm:
    return float(osm_ms), None, False
  cur_ms, src = select_current(None, tesla_mph, osm_ms, learned_ms, osm_estimated=osm_estimated, metric=metric)
  if fallback_on and src in (SOURCE_TESLA, SOURCE_LEARNED) and int(osm_tagged_mph) > 0:
    if metric:
      # km/h mode: compare in km/h; > 20 mph (32 km/h) is > 30 km/h.
      cur_kph = int(round(cur_ms * speed_units.MS_TO_KPH))
      osm_kph = int(round(int(osm_tagged_mph) * MPH_TO_MS * speed_units.MS_TO_KPH))
      if abs(cur_kph - osm_kph) > FALLBACK_DIFF_KPH:
        return float(osm_ms), SOURCE_OSM_FALLBACK, True
      return cur_ms, src, False
    cur_mph = int(round(cur_ms / MPH_TO_MS))
    if abs(cur_mph - int(osm_tagged_mph)) > FALLBACK_DIFF_MPH:
      return float(osm_ms), SOURCE_OSM_FALLBACK, True
  return cur_ms, src, False


def parse_manual(raw, metric: bool | None = None) -> dict | None:
  """{"mph": 5..85 step 5, "seq": float} or None.

  km/h requests carry {"kph": 5..150 step 5, "unit": "kph"} (plus "mph" = nearest mph
  for older readers). metric=True accepts only km/h requests, metric=False only mph
  ones, None (default) accepts either."""
  if raw is None:
    return None
  try:
    d = json.loads(raw) if isinstance(raw, (str, bytes, bytearray)) else dict(raw)
    seq = float(d["seq"])
  except Exception:
    return None
  if speed_units.record_is_kph(d):
    if metric is False:
      return None
    try:
      kph = int(d["kph"])
    except (TypeError, ValueError):
      return None
    if not speed_units.valid_unit(kph, True):
      return None
    out: dict = {"mph": speed_units.kph_to_mph_int(kph), "kph": kph, "unit": "kph", "seq": seq}
  else:
    if metric is True:
      return None
    try:
      mph = int(d["mph"])
    except Exception:
      return None
    if not (5 <= mph <= 85) or mph % 5:
      return None
    out = {"mph": mph, "seq": seq}
  if d.get("forward_only"):
    out["forward_only"] = True
  try:
    if (d.get("way_id") is not None and int(d["way_id"]) > 0
        and d.get("lat") is not None and d.get("lon") is not None and d.get("heading") is not None):
      out["way_id"] = int(d["way_id"])
      out["lat"] = float(d["lat"])
      out["lon"] = float(d["lon"])
      out["heading"] = float(d["heading"])
  except (TypeError, ValueError):
    pass
  return out


def manual_confirmed(raw, way_id: int | None, lat: float | None, lon: float | None,
                     bearing: float | None, metric: bool | None = None) -> dict | None:
  """NAPSpeedSignConfirmed-style payload for SpeedOverrides.consume.

  Uses the embedded anchor (way_id, lat, lon, heading) when present (e.g. a
  stalk override anchored at the first stalk bump), else the car's current
  position (LIMIT-plate popup)."""
  m = parse_manual(raw, metric)
  if m is None:
    return None
  use_way = m.get("way_id", way_id)
  use_lat = m.get("lat", lat)
  use_lon = m.get("lon", lon)
  use_hdg = m.get("heading", bearing)
  if not use_way or use_lat is None or use_lon is None or use_hdg is None:
    return None
  out = {"mph": m["mph"], "seq": m["seq"], "way_id": int(use_way), "heading": float(use_hdg),
          "lat": float(use_lat), "lon": float(use_lon), "sign_lat": float(use_lat), "sign_lon": float(use_lon),
          "manual": True}
  if m.get("forward_only"):
    out["forward_only"] = True
  return speed_units.stamp_record(out, m)


def step_mph(mph: int, up: bool, metric: bool = False) -> int:
  """Popup arrows: 5 mph steps (an off-grid value snaps to the next 5), kept in 5..85.
  metric: 5 km/h steps, kept in 5..150 km/h."""
  return speed_units.step_unit(mph, up, metric)


def request_manual(mph: int, seq: float, params=None, metric: bool = False,
                   anchor: dict | None = None, forward_only: bool = False) -> bool:
  """mph is in display units: mph, or km/h when metric."""
  payload: dict = {**speed_units.make_request_fields(mph, metric), "seq": float(seq)}
  if forward_only:
    payload["forward_only"] = True
  if isinstance(anchor, dict):
    try:
      w = int(anchor.get("way_id") or 0)
      if w > 0 and anchor.get("lat") is not None and anchor.get("lon") is not None and anchor.get("heading") is not None:
        payload["way_id"] = w
        payload["lat"] = float(anchor["lat"])
        payload["lon"] = float(anchor["lon"])
        payload["heading"] = float(anchor["heading"])
    except (TypeError, ValueError):
      pass
  if parse_manual(payload) is None:
    return False
  try:
    if params is None:
      from openpilot.common.params import Params
      params = Params()
    params.put(PARAM_MANUAL, payload)
    return True
  except Exception:
    return False
