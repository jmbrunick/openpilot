#!/usr/bin/env python3
"""GPS → OSM speed-limit lookup for NAP.

Publishes liveMapDataNAP. Does not actuate; card.py / the long planner consume
the limit through the existing vCruise path.
"""
import math
import os
import time

import openpilot.cereal.messaging as messaging
from openpilot.common.params import Params
from openpilot.common.realtime import Ratekeeper
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.mapd.constants import osm_sign_lead_m
from openpilot.selfdrive.mapd.db_paths import default_db_path
from openpilot.selfdrive.mapd.gps_fix import (
  LAST_GPS_WRITE_PERIOD_S,
  gps_sample_from_sm,
  persist_last_gps_position,
)
from openpilot.selfdrive.mapd.map_speed_policy import keep_rural_default_ms, map_source_for
from openpilot.selfdrive.mapd.osm_db import OsmSpeedLimitDB
from openpilot.selfdrive.mapd.short_segment import FreshYes, ShortSegmentHold, filter_next as short_filter_next, limit_profile
from openpilot.selfdrive.mapd.speed_overrides import CLEAR_PARAM as SIGN_CLEAR_PARAM, PARAM as SIGN_CONFIRMED_PARAM, SpeedOverrides, along_way, effective_next
from openpilot.selfdrive.mapd.roundabout_map import PARAM_RING, RingCache, roundabout_comfort_speed_ms
from openpilot.selfdrive.mapd.roundabout_status import RingDataWatch, map_msg_valid
from openpilot.selfdrive.mapd.tesla_limit import (
  PARAM_ENABLE as TESLA_PARAM, PARAM_PRIMARY as TESLA_PRIMARY_PARAM, MapdTeslaHook, SignHold, next_for_priority,
)
from openpilot.selfdrive.mapd import temp_limit
from openpilot.selfdrive.mapd import limit_source
from openpilot.selfdrive.nap import speed_units

MAPD_HZ = 2.0
RELOAD_PERIOD_S = 15.0


def resume_prior(tesla, osm_fallback_on: bool) -> dict:
  """Learned / live Tesla limit for the opposite-direction resume saved with a confirmed sign."""
  out = {"learned": None, "tesla_mph": 0, "osm_fallback_on": bool(osm_fallback_on)}
  if tesla is None:
    return out
  try:
    learned = tesla.learned_store()
    out["learned"] = learned if learned is not None and learned.has_active() else None
    out["tesla_mph"] = int(tesla.primary_mph(time.monotonic(), None) or 0)
  except Exception:
    pass
  return out


def _db_path(params: Params) -> str:
  try:
    raw = params.get("EVMapSpeedDbPath") or ""
  except Exception:
    raw = ""
  if isinstance(raw, bytes):
    raw = raw.decode("utf-8", errors="ignore")
  raw = str(raw).strip()
  return raw or default_db_path()


def _v_ego_ms(sm) -> float:
  """Wheel vEgo when carState is live; else GNSS speed. OSM 1.5 s lag offset."""
  if sm.recv_frame.get("carState", -1) > 0:
    try:
      v = float(sm["carState"].vEgo)
      if math.isfinite(v) and v > 0.0:
        return v
    except Exception:
      pass
  for sock in ("gpsLocationExternal", "gpsLocation"):
    if sm.recv_frame.get(sock, -1) <= 0:
      continue
    try:
      v = float(sm[sock].speed)
    except Exception:
      continue
    if math.isfinite(v) and v > 0.0:
      return v
  return 0.0


def _param_bool(params: Params, key: str) -> bool:
  try:
    return bool(params.get_bool(key))
  except Exception:
    return False


def main():
  params = Params()
  sm = messaging.SubMaster(["gpsLocationExternal", "gpsLocation", "carState", "liveSpeedSignNAP", "coneLineNAP"])
  pm = messaging.PubMaster(["liveMapDataNAP"])
  rk = Ratekeeper(MAPD_HZ, print_delay_threshold=None)

  db = OsmSpeedLimitDB(_db_path(params))
  last_reload = 0.0
  last_gps_write = 0.0
  rural_prev = None
  last_limit_log = None
  last_path = db.path

  overrides = SpeedOverrides()
  # Oct 26: posted segments under 100 yd with a > 15 mph jump are written out (short_segment.py).
  short_hold = ShortSegmentHold()
  fresh_yes = FreshYes()   # Nov 1: a Yes is published once past its sign, never written out
  odo_m, odo_t = 0.0, None
  last_short_log = None
  last_legacy_log = None
  ring_cache = RingCache()
  ring_watch = RingDataWatch()
  # Tesla map limit CAN read. Runs while EVTeslaLimitPrimary (default on:
  # Tesla sets the current limit) or EVTeslaLimitEnable (log + review notes)
  # is on. The `can` socket only exists while one of them is on.
  tesla: MapdTeslaHook | None = None
  # Oct 27: a Yes holds past its way section (next sign / road change / ~2 km).
  sign_hold = SignHold()
  auto_confirm_seq = 0
  # Speed-sign Temp (NAPSpeedSignTemp): this drive only, in memory, never saved.
  temp = temp_limit.TempLimit()
  # PR #391: source toggle (A), popup manual entry (B/C), > 20 mph Tesla-vs-OSM fallback.
  prefer_osm = False
  osm_fallback_on = True
  fallback_key = None

  def _publish_ring(payload: dict) -> None:
    try:
      params.put(PARAM_RING, payload)
    except Exception:
      cloudlog.exception("mapd: NAPRoundaboutRing write failed")

  cloudlog.info("mapd starting, db=%s", db.path)
  if not os.path.isfile(db.path):
    cloudlog.warning("mapd: no OSM sqlite at %s — Settings → NAP → Download US Maps (ODbL)", db.path)

  metric = speed_units.read_metric(params)   # IsMetric: speed-limit units km/h instead of mph

  while True:
    sm.update(0)
    now = time.monotonic()
    if now - last_reload > RELOAD_PERIOD_S:
      new_metric = speed_units.read_metric(params)
      if new_metric != metric:
        metric = new_metric
        cloudlog.warning("mapd: speed-limit units now %s", speed_units.unit_label(metric))
        if tesla is not None:
          tesla.reader.metric = metric
          tesla.reader.fusion = type(tesla.reader.fusion)()   # drop values held in the old units
      path = _db_path(params)
      if path != last_path:
        db.close()
        db.path = path
        last_path = path
      db.open()
      overrides.load()
      for e_fix in overrides.fix_starts(db):
        cloudlog.info("mapd: sign override %s mph way=%s started at the read point; moved %.0f m up to the sign (%s)",
                      e_fix["mph"], e_fix["way_id"], e_fix["cut_m"], e_fix["sign_at"])
      last_reload = now
      tesla_log_on = _param_bool(params, TESLA_PARAM)
      tesla_primary_on = _param_bool(params, TESLA_PRIMARY_PARAM)
      tesla_on = tesla_log_on or tesla_primary_on
      if tesla_on and tesla is None:
        try:
          tesla = MapdTeslaHook(messaging)
          tesla.reader.metric = metric
          cloudlog.info("mapd: Tesla map limit on")
        except Exception:
          cloudlog.exception("mapd: Tesla map limit init failed")
      elif not tesla_on and tesla is not None:
        tesla = None
        cloudlog.info("mapd: Tesla map limit off")
      prefer_osm = _param_bool(params, limit_source.PARAM_PREFER_OSM)
      try:
        fb = params.get_bool(limit_source.PARAM_OSM_FALLBACK)
        osm_fallback_on = True if fb is None else bool(fb)
      except Exception:
        osm_fallback_on = True
      if tesla is not None:
        tesla.flags_on = tesla_log_on
        tesla.primary_on = tesla_primary_on
      if tesla is not None and db.loaded:
        try:
          tesla.attach_map(db)
        except Exception:
          cloudlog.exception("mapd: Tesla learned positions failed")
      if db.loaded:
        note = ring_watch.check(db.path)
        if note is not None:
          getattr(cloudlog, note[0])(note[1])

    lat, lon, bearing, gps_ok = gps_sample_from_sm(sm, now=now)
    if gps_ok and (last_gps_write == 0.0 or (now - last_gps_write) >= LAST_GPS_WRITE_PERIOD_S):
      persist_last_gps_position(params, lat, lon)
      last_gps_write = now
    v_ego_ms = _v_ego_ms(sm) if gps_ok else 0.0
    if odo_t is not None:
      odo_m += max(0.0, _v_ego_ms(sm)) * max(0.0, min(1.0, now - odo_t))
    odo_t = now
    match = db.lookup(lat, lon, bearing, v_ego_ms=v_ego_ms) if gps_ok and db.loaded else None
    end_seq0 = temp.end_seq
    try:
      temp.advance(now, _v_ego_ms(sm))
      sign_live = sm["liveSpeedSignNAP"] if sm.recv_frame.get("liveSpeedSignNAP", -1) > 0 else None
      raw_temp = params.get(temp_limit.PARAM)
      if raw_temp is not None:
        params.remove(temp_limit.PARAM)
        started = temp.consume(raw_temp, match, lat if gps_ok else None, lon if gps_ok else None,
                               bearing, db=db, sign_live=sign_live)
        if started is not None:
          cloudlog.info("mapd: temp limit %s mph start %s", started.mph, started.info)
          temp_limit.log_event({"event": "start", "mph": started.mph, "read_seq": started.read_seq, **started.info})
          temp_limit.write_state(params, temp, now)
      if sm.updated.get("liveSpeedSignNAP", False):
        temp.note_sign(sign_live)
      if sm.updated.get("coneLineNAP", False):
        temp.note_cones(sm["coneLineNAP"])
    except Exception:
      cloudlog.exception("mapd: temp limit input failed")
    # Driver-confirmed sign (HUD YES): key it to this way + heading, once.
    try:
      raw_conf = params.get(SIGN_CONFIRMED_PARAM)
    except Exception:
      raw_conf = None
    if raw_conf is not None:
      try:
        added = overrides.consume(raw_conf, match, bearing, now, way_coords=db.way_coords, db=db,
                          **resume_prior(tesla, osm_fallback_on))
        if raw_conf is not None:
          params.remove(SIGN_CONFIRMED_PARAM)
        if added is not None and str(added.get("source", "")).startswith("sign_auto"):
          auto_confirm_seq += 1
        if added is not None:
          sl = sm["liveSpeedSignNAP"] if sm.recv_frame.get("liveSpeedSignNAP", -1) > 0 else None
          yes_exact_ms = speed_units.record_ms(added) if speed_units.record_is_kph(added) else None
          sign_hold.start(int(added["mph"]), match.road_name if match is not None else "", now,
                          lat if gps_ok else None, lon if gps_ok else None,
                          int(sl.signSeq) if sl is not None else None, limit_ms=yes_exact_ms)
          fresh_yes.start(int(added["mph"]), now, added.get("lat"), added.get("lon"), added.get("heading"), limit_ms=yes_exact_ms)
          short_hold.note_yes(int(added["mph"]), now, limit_ms=yes_exact_ms)
          cloudlog.info("mapd: sign override way=%s heading=%s mph=%s", added["way_id"], added["heading"], added["mph"])
      except Exception:
        cloudlog.exception("mapd: sign override failed")
    # LIMIT-plate popup (arrows / tap Tesla or OSM / Save): a confirmed row from the car's spot on.
    try:
      raw_man = params.get(limit_source.PARAM_MANUAL)
    except Exception:
      raw_man = None
    if raw_man is not None:
      try:
        params.remove(limit_source.PARAM_MANUAL)
        conf = limit_source.manual_confirmed(raw_man, int(match.way_id) if match is not None else None,
                                             lat if gps_ok else None, lon if gps_ok else None, bearing, metric=metric)
        added = overrides.consume(conf, match, bearing, now, way_coords=db.way_coords, db=db,
                                             **resume_prior(tesla, osm_fallback_on)) if conf is not None else None
        cloudlog.warning("mapd: manual limit %s way=%s heading=%s stored=%s", (conf or {}).get("mph"),
                         (conf or {}).get("way_id"), bearing, added is not None)
      except Exception:
        cloudlog.exception("mapd: manual limit failed")
    try:
      clear_req = bool(params.get_bool(SIGN_CLEAR_PARAM))
    except Exception:
      clear_req = False
    if clear_req:
      try:
        params.remove(SIGN_CLEAR_PARAM)
        sign_hold.reset()
        fresh_yes.clear()
        gone = (overrides.clear(int(match.way_id), bearing, lat, lon, match.coords or db.way_coords(int(match.way_id)), db=db)
                if match is not None else [])
        cloudlog.warning("mapd: sign override clear way=%s bearing=%s removed=%s",
                         int(match.way_id) if match is not None else 0, bearing, [g["mph"] for g in gone])
      except Exception:
        cloudlog.exception("mapd: sign override clear failed")
    # Span rows need the way polyline; a match with a next limit can arrive
    # without coords, so fall back to the stored way.
    sign_ms = (overrides.limit_ms(int(match.way_id), bearing, lat, lon, match.coords or db.way_coords(int(match.way_id)),
                                           db=db)
               if match is not None else None)
    legacy = overrides.find_legacy(int(match.way_id), bearing) if match is not None else None
    lkey = (int(match.way_id), int(legacy["mph"])) if legacy is not None else None
    if lkey is not None and lkey != last_legacy_log:
      # Not applied. Logged so it can be checked against signs on later drives.
      cloudlog.warning("mapd: legacy override present: %s mph vs OSM %.0f mph way=%s heading=%s name=%r (not applied)",
                       int(legacy["mph"]), float(match.speed_limit_ms) * 2.23694, int(match.way_id),
                       legacy.get("heading"), match.road_name)
    last_legacy_log = lkey

    try:
      if sign_hold.active and sm.updated.get("liveSpeedSignNAP", False):
        sign_hold.note_sign(sm["liveSpeedSignNAP"].signSeq, sm["liveSpeedSignNAP"].signMph)
    except Exception:
      cloudlog.exception("mapd: sign hold note failed")
    hold_ms = sign_hold.update(now, match.road_name if match is not None else "",
                               lat if gps_ok else None, lon if gps_ok else None)
    if sign_hold.end_reason is not None:
      cloudlog.info("mapd: sign hold %s mph ended (%s)", sign_hold.end_reason[1], sign_hold.end_reason[0])

    tesla_st = None
    if tesla is not None:
      try:
        tesla.update_can()
        tesla_st = tesla.state(now)
        tesla.note_sign(sm["liveSpeedSignNAP"] if sm.recv_frame.get("liveSpeedSignNAP", -1) > 0 else None, now)
      except Exception:
        cloudlog.exception("mapd: Tesla map limit update failed")

    msg = messaging.new_message("liveMapDataNAP")
    msg.valid = map_msg_valid(gps_ok=gps_ok, db_loaded=db.loaded, matched=match is not None, ring_hint=False)
    d = msg.liveMapDataNAP
    d.latitude = lat
    d.longitude = lon
    d.bearingDeg = float(bearing or 0.0)
    d.dbLoaded = bool(db.loaded)
    d.source = "osm"
    d.autoConfirmSeq = auto_confirm_seq
    osm_raw_mph = 0
    learn_way, learn_s, learned = None, None, None
    if tesla_st is not None:
      d.teslaBaseMph = int(tesla_st.base_mph)
      d.teslaMppMph = int(tesla_st.mpp_mph)
      d.teslaConf = int(tesla_st.conf)
      d.teslaValid = bool(tesla_st.valid)
    if match is not None:
      est = bool(getattr(match, "estimated", False))
      lim_ms = float(match.speed_limit_ms)
      if sign_ms is None:
        # Oct 13: untagged rural tertiary/secondary stays 55 along the same road.
        lim_ms = keep_rural_default_ms(lim_ms, estimated=est, highway=match.highway,
                                       road_name=match.road_name, prev=rural_prev)
      rural_prev = (match.road_name, match.highway, lim_ms)
      # Raw OSM (tagged or road-type default), never the sign override.
      osm_raw_mph = int(round(lim_ms * 2.23694)) if lim_ms > 0 else 0
      d.osmRawMph = osm_raw_mph
      # Current limit: confirmed sign > active Tesla-learned section > Tesla
      # base (held through dropouts) > OSM (Tesla parts: EVTeslaLimitPrimary).
      tesla_mph, learned_ms = 0, None
      if tesla is not None:
        try:
          tesla_mph = tesla.primary_mph(now, (match.road_name, str(match.highway or "").replace("_link", "")),
                                        road_context=(match, lat, lon, bearing, db))
          learned = tesla.learned_store()
          if learned is not None:
            aw = along_way(lat, lon, match.coords or db.way_coords(int(match.way_id)))
            learn_way, learn_s = int(match.way_id), (aw[0] if aw is not None else None)
            learned_ms = learned.limit_ms(learn_way, learn_s)
        except Exception:
          cloudlog.exception("mapd: Tesla primary limit failed")
      yes_ms = fresh_yes.current(now, lat if gps_ok else None, lon if gps_ok else None) if sign_hold.active else None
      if yes_ms is not None and (sign_ms is None or abs(float(sign_ms) - yes_ms) > 0.3):
        sign_ms = yes_ms     # fresh Yes, car past its sign: beats an older section still covering here
      cur_ms, cur_src, fell_back = limit_source.choose_current(
        sign_ms, tesla_mph, lim_ms, learned_ms, prefer_osm=prefer_osm, fallback_on=osm_fallback_on,
        osm_tagged_mph=0 if est else osm_raw_mph, hold_ms=hold_ms, osm_estimated=est, metric=metric)
      fkey = (int(match.way_id), int(tesla_mph), osm_raw_mph) if fell_back else None
      if fkey is not None and fkey != fallback_key:
        reason = f"osm_fallback_tesla_{int(tesla_mph) or round(float(learned_ms or 0) * 2.23694)}_osm_{osm_raw_mph}"
        cloudlog.warning("mapd: Tesla vs OSM over %d mph: using OSM (%s)", limit_source.FALLBACK_DIFF_MPH, reason)
        d.reviewFlag = True
        d.reviewReason = reason
        try:
          if tesla is not None:
            tesla.flagger.note_disagree(now, time.time(), lat, lon, bearing, v_ego_ms,  # noqa: TID251  wall time in the flag line
                                        match.road_name, int(tesla_mph), osm_raw_mph, int(match.way_id), reason=reason)
        except Exception:
          cloudlog.exception("mapd: fallback review flag failed")
      fallback_key = fkey
      learned_fn = learned.limit_ms if learned is not None and learned.has_active() else None
      prof, prof_walked = [], 0.0
      try:
        prof, prof_walked = limit_profile(overrides.applied_entries(db), db, int(match.way_id),
                                          match.coords or db.way_coords(int(match.way_id)), lat, lon, bearing,
                                          learned=learned_fn)
        raw_cur_ms = float(cur_ms)
        if tesla is not None and tesla.primary.road_change.released:
          short_hold.reset()    # turned onto a new road: its saved value or map limit applies now
          tesla.primary.road_change.released = False
        cur_ms = short_hold.update(raw_cur_ms, cur_src, odo_m, prof, prof_walked, now=now)
        skey = (round(raw_cur_ms, 1), round(float(cur_ms), 1)) if short_hold.held else None
        if skey is not None and skey != last_short_log:
          cloudlog.info("mapd: short segment written out: %.0f mph held over %.0f mph (src=%s)",
                        float(cur_ms) * 2.23694, raw_cur_ms * 2.23694, cur_src)
        last_short_log = skey
      except Exception:
        cloudlog.exception("mapd: short segment filter failed")
      d.speedLimit = float(cur_ms)
      d.speedLimitValid = True
      d.source = cur_src or map_source_for(est)
      key = (int(match.way_id), d.source, round(float(d.speedLimit), 1))
      if key != last_limit_log:
        last_limit_log = key
        src = ("default" if est else "tagged") + (" sign" if sign_ms is not None else (" hold" if hold_ms is not None else ""))
        msg_txt = " ".join((
          f"mapd_limit way={int(match.way_id)}", f"name={match.road_name!r}", f"hw={match.highway}",
          f"mph={float(d.speedLimit) * 2.23694:.0f}", f"raw_mph={float(match.speed_limit_ms) * 2.23694:.0f}",
          f"src={src}", f"pub={d.source}", f"tesla={tesla_mph}",
        ))
        cloudlog.error(msg_txt)
      # Next limit follows the effective limit ahead: confirmed sections >
      # active Tesla-learned sections > OSM. Live Tesla has no lookahead, so
      # this is walked from the sign / learned / OSM value, never the live
      # Tesla one; next_for_priority below then drops a lower plain-OSM change
      # while a sign / Tesla / learned value is the current limit, and a next
      # equal to the published value.
      osm_next = ((float(match.next_speed_limit_ms), float(match.next_distance_m))
                  if float(match.next_speed_limit_ms) > 0 else None)
      walk_ms = float(sign_ms if sign_ms is not None else lim_ms)
      next_origin: list = []
      try:
        nxt = effective_next(overrides.applied_entries(db), db, int(match.way_id),
                             match.coords or db.way_coords(int(match.way_id)), lat, lon, bearing,
                             walk_ms, sign_ms is not None, osm_next, osm_sign_lead_m(v_ego_ms),
                             learned=learned.limit_ms if learned is not None and learned.has_active() else None,
                             origin=next_origin)
      except Exception:
        cloudlog.exception("mapd: effective next limit failed")
        nxt = osm_next
        next_origin = ["osm"]
      try:
        nxt = short_filter_next(float(d.speedLimit), nxt, prof, prof_walked)
      except Exception:
        cloudlog.exception("mapd: short segment next failed")
      # Lookahead follows the current-limit priority: while a sign, live Tesla
      # or a learned section sets the limit, a lower plain-OSM change ahead is
      # not published (Dec 29 MAX wander). OSM as the source keeps its lookahead.
      nxt = next_for_priority(nxt, float(d.speedLimit), d.source, next_origin[0] if next_origin else None)
      # Temp beats everything above (sign sections, Tesla, OSM) until it ends.
      try:
        temp_ms = temp.tick(match, match.coords or db.way_coords(int(match.way_id)), lat, lon, bearing,
                            _v_ego_ms(sm), float(d.speedLimit), osm_raw_mph,
                            int(tesla_st.base_mph) if tesla_st is not None else 0,
                            bool(tesla_st.valid) if tesla_st is not None else False)
        nxt = temp_limit.apply_to_msg(d, temp, temp_ms, nxt)
      except Exception:
        cloudlog.exception("mapd: temp limit failed")
      d.nextSpeedLimit = float(nxt[0]) if nxt is not None else 0.0
      d.nextSpeedLimitDistance = float(nxt[1]) if nxt is not None else 0.0
      d.roadName = match.road_name
      d.highway = match.highway
      d.wayId = int(match.way_id)
      d.matchDistance = float(match.distance_m)
    else:
      short_hold.reset()
      try:
        temp.tick(None, None, lat, lon, bearing, _v_ego_ms(sm), 0.0)
        temp_limit.apply_to_msg(d, temp, None, None)
      except Exception:
        cloudlog.exception("mapd: temp limit failed")
    if temp.end_seq != end_seq0 and temp.last_end is not None:
      cloudlog.info("mapd: temp limit ended %s", temp.last_end)
      temp_limit.log_event({"event": "end", **temp.last_end})
      temp_limit.write_state(params, temp, now)
    # Same road as the published speed limit. Freeway / trunk matches drop
    # nearby residential loops (I-74 Maritime / Seaway false RB).
    current_hw = match.highway if match is not None else None
    rb = db.find_roundabout(lat, lon, bearing, current_highway=current_hw, v_ego_ms=v_ego_ms,
                            current_coords=(match.coords if match is not None else None)) if gps_ok and db.loaded else None
    if rb is not None and (rb.on_roundabout or rb.approaching):
      d.onRoundabout = bool(rb.on_roundabout)
      d.approachingRoundabout = bool(rb.approaching)
      d.roundaboutDistance = float(rb.distance_m)
      d.roundaboutWayId = int(rb.way_id)
      # Ring geometry (center / radius / sense) for controlsd via param, and a
      # ring speed that keeps the inner lane ≤ 2.5 m/s² (OSM maxspeed still caps).
      geom = ring_cache.update(db, int(rb.way_id), lat, lon, now, publish=_publish_ring)
      if geom is not None:
        d.roundaboutSpeedLimit = float(roundabout_comfort_speed_ms(
          geom.radius_m, geom.lanes, max(float(rb.speed_limit_ms), float(geom.maxspeed_ms))))
      else:
        d.roundaboutSpeedLimit = float(rb.speed_limit_ms)
      # A ring has no maxspeed to match. Keep the message valid for its hint.
      msg.valid = map_msg_valid(gps_ok=gps_ok, db_loaded=db.loaded, matched=match is not None, ring_hint=True)
    if tesla is not None:
      try:
        # Learn where the debounced Tesla base disagrees with raw OSM (way None = off the map: closes the section).
        tesla.learn_tick(now, time.time(), learn_way, learn_s, osm_raw_mph, v_ego_ms,  # noqa: TID251  wall time for pass gaps
                         lat, lon, bearing, match.road_name if match is not None else "", metric=metric)
      except Exception:
        cloudlog.exception("mapd: Tesla learned limits failed")
      try:
        flag = tesla.flag_tick(now, time.time(), lat, lon, bearing, _v_ego_ms(sm),  # noqa: TID251  wall time in the flag line
                               match.road_name if match is not None else "", osm_raw_mph, gps_ok)
        if flag is not None:
          d.reviewFlag = True
          d.reviewReason = flag["reason"]
          cloudlog.info("mapd: review flag %s %s", flag["kind"], flag["reason"])
      except Exception:
        cloudlog.exception("mapd: review flag failed")
    pm.send("liveMapDataNAP", msg)
    rk.keep_time()


if __name__ == "__main__":
  main()
