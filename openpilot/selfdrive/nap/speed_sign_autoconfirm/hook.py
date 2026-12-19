"""speedsignd glue for tiered auto-confirm + school / construction context.

speedsignd calls, and nothing else:
  hook.on_read(tid, ctx)                 each planned read (ctx from context.read_context)
  hook.proposal_fields(tid, votes, mph)  kwargs for PlateState.propose on a burst release
  hook.tick(plate, md, gps, now, params, unix_ms=...) once per loop, after answers are polled
  gps_unix_ms(sm, now)                   GPS clock for the daylight check (daylight.py)

Decision gates added Dec 13 2026 (all inside tiers.decide; daytime auto-confirm default ON since Dec 17 2026; night default OFF):
  daylight      tier 1 / tier 2 only when the sun is >= 3 deg up (daylight.py); else manual
  digit reader  Proposal.digit_agree False -> manual always; REQUIRE_DIGIT_AGREE (False until the
                speed-sign-digit-reader branch fills digit_mph / digit_conf / digit_agree) makes None manual too
  already       the road already has a confirmed sign override at this mph (liveMapDataNAP source "sign")
  confirmed     -> the prompt closes quietly, outcome "already_confirmed", nothing stored (only while enabled)

Params (daytime master switch default on; others default off / data-derived; see tiers.py):
  EVSpeedSignAutoConfirm        BOOL  1     tiered auto-confirm master switch (daytime; default ON since Dec 17 2026)
  EVSpeedSignAutoConfirmHigh    FLOAT 0.95  T_high (tier 1, sign alone)
  EVSpeedSignAutoConfirmLow     FLOAT 0.85  T_low  (tier 2 floor, map window)
  EVSpeedSignAutoConfirmWindowMph INT 5     tier-2 window: sign within this many mph of the limit OSM and Tesla agree on (both known and equal)
  EVSpeedSignConstructionTemp   BOOL  0     apply solid construction reads as Temp (never saved)
  EVSpeedSignAutoConfirmNight   BOOL  0     allow tier 1 / 2 auto-confirm at night / unknown daylight too

Every prompt is logged on close (always, ~300 B per prompt, capped) to
speedsign_feedback/prompts.jsonl: mph, conf, agreeing reads, school / construction flags,
OSM / Tesla / current limit at the read, what the tiers would decide, and the outcome
(yes / no / temp / timeout / replaced / auto_*). That is the validation data set.
"""
from __future__ import annotations

import json
import math
import os
import time

from openpilot.selfdrive.nap.speed_sign_autoconfirm import daylight, tiers
from openpilot.selfdrive.nap.speed_sign_autoconfirm.daylight import gps_unix_ms  # noqa: F401  (speedsignd calls it)
from openpilot.selfdrive.nap.speed_sign_autoconfirm.context import ContextBook

PARAM = "EVSpeedSignAutoConfirm"
PARAM_HIGH = "EVSpeedSignAutoConfirmHigh"
PARAM_LOW = "EVSpeedSignAutoConfirmLow"
PARAM_CONSTR = "EVSpeedSignConstructionTemp"
PARAM_WINDOW = "EVSpeedSignAutoConfirmWindowMph"
PARAM_NIGHT = "EVSpeedSignAutoConfirmNight"
PARAM_PERIOD_S = 5.0
HEADING_DEG = 60.0
AFTER_READ_M = 60.0
MAX_AFTER_READ_M = 400.0
LOG_PATH = "/data/media/0/nap/speedsign_feedback/prompts.jsonl"
LOG_MAX_BYTES = 8 * 1024 * 1024
# False until speed-sign-digit-reader lands: digit_agree None (no digit reader) then does not block.
# digit_agree False always blocks. Set True to require digit_agree True for every auto-confirm.
REQUIRE_DIGIT_AGREE = False
DIGIT_MIN_CONF = 0.5          # agree@0.5: the digit reader must read the same mph with conf >= 0.5


def digit_fields(digit_mph, digit_conf, mph: int) -> dict:
  """Proposal extra for one prompt from the digit reader's read; {} when it did not run (digit_mph None).
  speed-sign-digit-reader may pass digit_agree itself instead; this is the shared convention."""
  if digit_mph is None:
    return {}
  m, c = int(digit_mph or 0), float(digit_conf or 0.0)
  return {"digit_mph": m, "digit_conf": round(c, 4), "digit_agree": bool(m == int(mph) and c >= DIGIT_MIN_CONF)}


def _hav_m(lat1, lon1, lat2, lon2) -> float:
  p = math.radians
  return 6371000.0 * math.hypot(p(lon2 - lon1) * math.cos(p((lat1 + lat2) / 2)), p(lat2 - lat1))


def past_sign(p, gps) -> bool:
  """Same geometry gate as speedsignd/auto_confirm.py: located read, same heading, 60-400 m past it."""
  if p is None or gps is None:
    return False
  lat, lon, bearing = gps
  if lat is None or lon is None or bearing is None:
    return False
  if int(p.way_id or 0) <= 0 or not (p.lat or p.lon):
    return False
  if abs((float(bearing) - float(p.heading) + 180.0) % 360.0 - 180.0) > HEADING_DEG:
    return False
  return AFTER_READ_M <= _hav_m(p.lat, p.lon, lat, lon) <= MAX_AFTER_READ_M


def votes_summary(votes, mph: int) -> dict:
  """Agreeing reads for `mph` among a track's burst votes (two_stage.read_vote tuples)."""
  agree, other = [], False
  for v in votes or []:
    try:
      vm, vc = int(v[0] or 0), float(v[1] or 0.0)
    except (TypeError, ValueError, IndexError):
      continue
    if vm == int(mph):
      agree.append(vc)
    elif vm:
      other = True
  return {"reads": len(agree), "agree_conf": round(min(agree), 4) if agree else 0.0, "conflict": other}


def _int_param(params, key, default, lo, hi):
  try:
    v = params.get(key)
    if v is None or v in (b"", ""):
      return default
    i = int(round(float(v)))
    return i if lo <= i <= hi else default
  except Exception:
    return default


def _float_param(params, key, default):
  try:
    v = params.get(key)
    if v is None or v in (b"", ""):
      return default
    f = float(v)
    return f if 0.0 < f <= 1.0 else default
  except Exception:
    return default


class SpeedSignAutoConfirm:
  def __init__(self, log_path: str | None = None) -> None:
    self.book = ContextBook()
    self.enabled = False
    self.construction_temp = False
    self.t_high = tiers.T_HIGH
    self.t_low = tiers.T_LOW
    self.window = tiers.MAP_WINDOW_MPH
    self.require_digit_agree = REQUIRE_DIGIT_AGREE
    self.allow_night = False
    self._param_t = -1e9
    self.log_path = log_path or LOG_PATH
    self._open: dict | None = None
    self.count = 0
    self.skipped = 0

  # ---- speedsignd hooks
  def on_read(self, tid, ctx) -> None:
    self.book.add(tid, ctx)

  def proposal_fields(self, tid, votes, mph: int, digit: dict | None = None) -> dict:
    """digit: optional {digit_mph, digit_conf[, digit_agree]} from the digit reader."""
    out = dict(self.book.summary(tid))
    out.update(votes_summary(votes, mph))
    if digit:
      out.update(digit if "digit_agree" in digit else digit_fields(digit.get("digit_mph"), digit.get("digit_conf"), mph))
    return out

  def refresh(self, params, now: float) -> None:
    if now - self._param_t < PARAM_PERIOD_S:
      return
    self._param_t = now
    try:
      self.enabled = bool(params.get_bool(PARAM))
      try:
        metric = bool(params.get_bool("IsMetric"))
      except Exception:
        metric = False
      if self.enabled and metric:
        self.enabled = False   # US reader off in km/h mode
    except Exception:
      self.enabled = False
    try:
      self.construction_temp = bool(params.get_bool(PARAM_CONSTR))
    except Exception:
      self.construction_temp = False
    try:
      self.allow_night = bool(params.get_bool(PARAM_NIGHT))
    except Exception:
      self.allow_night = False
    hi = _float_param(params, PARAM_HIGH, tiers.T_HIGH)
    lo = _float_param(params, PARAM_LOW, tiers.T_LOW)
    self.t_high, self.t_low = (hi, lo) if lo <= hi else (tiers.T_HIGH, tiers.T_LOW)
    self.window = _int_param(params, PARAM_WINDOW, tiers.MAP_WINDOW_MPH, 0, 20)

  def tick(self, plate, md, gps, now: float, params=None, request=None, request_temp=None,
           unix_ms: int | None = None) -> tiers.Decision | None:
    """Observe (always) and, when enabled, act on the open prompt. Returns the decision applied, if any.
    unix_ms: GPS clock (gps_unix_ms) for the daylight check; None -> daytime unknown -> manual."""
    if params is not None:
      self.refresh(params, now)
    if plate is None:
      return None
    self._observe(plate, md, now)
    p = plate.proposal
    if p is None:
      return None
    elev = self._sun_elev(p, gps, unix_ms)
    d = tiers.decide(p, md, t_high=self.t_high, t_low=self.t_low, past_sign=past_sign(p, gps),
                     construction_temp=self.construction_temp,
                     window=self.window, daytime=daylight.is_daytime(elev),
                     require_digit_agree=self.require_digit_agree,
                     allow_night=self.allow_night)
    if self._open is not None and self._open.get("seq") == int(p.seq):
      self._open["decision"] = d.reason
      self._open["sun_elev"] = None if elev is None else round(elev, 1)
    if d.action == tiers.SKIP and self.enabled:
      return self._apply_skip(plate, p, d, now)
    if d.action == tiers.TEMP and self.construction_temp:
      return self._apply_temp(plate, p, d, request_temp)
    if d.action == tiers.CONFIRM and self.enabled:
      return self._apply_confirm(plate, p, d, now, request)
    return None

  @staticmethod
  def _sun_elev(p, gps, unix_ms) -> float | None:
    """Solar elevation at the car (GPS fix, else where the sign was read); None when unknown."""
    lat, lon = (gps[0], gps[1]) if gps is not None and gps[0] is not None and gps[1] is not None else (p.lat, p.lon)
    return daylight.sun_elevation_deg(lat, lon, unix_ms)

  # ---- actions
  def _apply_skip(self, plate, p, d, now):
    # The road already carries this mph as a confirmed override: nothing to ask, nothing to store.
    plate._close(p, "already_confirmed")
    self.skipped += 1
    self._observe(plate, None, now)
    return d

  @staticmethod
  def _rec(p) -> dict:
    rec = {"lat": p.lat, "lon": p.lon, "bearing": p.heading}
    sf = getattr(p, "sign_fields", None)
    if callable(sf):
      rec.update(sf())
    return rec

  def _apply_confirm(self, plate, p, d, now, request):
    if request is None:
      from openpilot.selfdrive.mapd.speed_overrides import request_override as request
    ok = request(int(p.mph), self._rec(p), now, way_id=int(p.way_id), heading=float(p.heading), auto=d.source)
    if not ok:
      return None   # mapd refused the row: leave the prompt to the driver
    plate.confirmed_mph = p.mph
    plate._close(p, f"auto_tier{d.tier}")
    self.count += 1
    self._observe(plate, None, now)
    return d

  def _apply_temp(self, plate, p, d, request_temp):
    # Construction: this drive only (mapd/temp_limit.py). Never request_override, never saved.
    if request_temp is None:
      from openpilot.selfdrive.mapd.temp_limit import request_temp
    ok = request_temp(int(p.mph), self._rec(p), read_seq=int(p.seq), way_id=int(p.way_id), heading=float(p.heading))
    if not ok:
      return None
    plate.temp_mph = p.mph
    plate._close(p, "auto_temp")
    self._observe(plate, None, time.monotonic())
    return d

  # ---- prompt log
  def _observe(self, plate, md, now: float) -> None:
    p = plate.proposal
    seq = int(p.seq) if p is not None else None
    if self._open is not None and self._open["seq"] != seq:
      lc = getattr(plate, "last_close", None) or (None, None)
      row = dict(self._open)
      row["outcome"] = lc[1] if lc[0] == row["seq"] else "replaced"
      row["open_s"] = round(float(now) - row.pop("_t"), 1)
      self._log(row)
      self._open = None
    if p is not None and self._open is None:
      osm, tesla, cur = tiers.map_limits(md)
      self._open = {
        "t": round(time.time(), 1), "_t": float(now), "seq": seq, "mph": int(p.mph),  # noqa: TID251  wall-clock row
        "conf": round(float(p.conf), 4), "agree_conf": float(getattr(p, "agree_conf", 0.0) or 0.0),
        "reads": int(getattr(p, "reads", 0) or 0), "conflict": bool(getattr(p, "conflict", False)),
        "ctx_known": bool(getattr(p, "ctx_known", False)), "school": bool(getattr(p, "school", False)),
        "construction": bool(getattr(p, "construction", False)), "way_id": int(p.way_id or 0),
        "osm": osm, "tesla": tesla, "limit": cur, "enabled": self.enabled,
        "construction_temp": self.construction_temp, "t_high": self.t_high, "t_low": self.t_low,
        "window": self.window, "sun_elev": None, "require_digit": self.require_digit_agree,
        "digit_mph": int(getattr(p, "digit_mph", 0) or 0), "digit_conf": float(getattr(p, "digit_conf", 0.0) or 0.0),
        "digit_agree": getattr(p, "digit_agree", None),
        "allow_night": self.allow_night,
        "decision": "",
      }

  def _log(self, row: dict) -> None:
    try:
      os.makedirs(os.path.dirname(self.log_path), exist_ok=True)
      if os.path.exists(self.log_path) and os.path.getsize(self.log_path) > LOG_MAX_BYTES:
        return
      with open(self.log_path, "a") as f:
        f.write(json.dumps(row, separators=(",", ":")) + "\n")
    except OSError:
      pass
