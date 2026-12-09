"""speedsignd glue for tiered auto-confirm + school / construction context.

speedsignd calls, and nothing else:
  hook.on_read(tid, ctx)                 each planned read (ctx from context.read_context)
  hook.proposal_fields(tid, votes, mph)  kwargs for PlateState.propose on a burst release
  hook.tick(plate, md, gps, now, params) once per loop, after answers are polled

Params (all default off / data-derived; see tiers.py):
  NAPSpeedSignAutoConfirm        BOOL  0     tiered auto-confirm master switch
  NAPSpeedSignAutoConfirmHigh    FLOAT 0.95  T_high (tier 1, sign alone)
  NAPSpeedSignAutoConfirmLow     FLOAT 0.85  T_low  (tier 2 floor, map window)
  NAPSpeedSignAutoConfirmWindowMph INT 5     tier-2 window: sign within this many mph of the limit OSM and Tesla agree on (both known and equal)
  NAPSpeedSignConstructionTemp   BOOL  0     apply solid construction reads as Temp (never saved)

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

from openpilot.selfdrive.nap.speed_sign_autoconfirm import tiers
from openpilot.selfdrive.nap.speed_sign_autoconfirm.context import ContextBook

PARAM = "NAPSpeedSignAutoConfirm"
PARAM_HIGH = "NAPSpeedSignAutoConfirmHigh"
PARAM_LOW = "NAPSpeedSignAutoConfirmLow"
PARAM_CONSTR = "NAPSpeedSignConstructionTemp"
PARAM_WINDOW = "NAPSpeedSignAutoConfirmWindowMph"
PARAM_PERIOD_S = 5.0
HEADING_DEG = 60.0
AFTER_READ_M = 60.0
MAX_AFTER_READ_M = 400.0
LOG_PATH = "/data/media/0/nap/speedsign_feedback/prompts.jsonl"
LOG_MAX_BYTES = 8 * 1024 * 1024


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
    self._param_t = -1e9
    self.log_path = log_path or LOG_PATH
    self._open: dict | None = None
    self.count = 0

  # ---- speedsignd hooks
  def on_read(self, tid, ctx) -> None:
    self.book.add(tid, ctx)

  def proposal_fields(self, tid, votes, mph: int) -> dict:
    out = dict(self.book.summary(tid))
    out.update(votes_summary(votes, mph))
    return out

  def refresh(self, params, now: float) -> None:
    if now - self._param_t < PARAM_PERIOD_S:
      return
    self._param_t = now
    try:
      self.enabled = bool(params.get_bool(PARAM))
    except Exception:
      self.enabled = False
    try:
      self.construction_temp = bool(params.get_bool(PARAM_CONSTR))
    except Exception:
      self.construction_temp = False
    hi = _float_param(params, PARAM_HIGH, tiers.T_HIGH)
    lo = _float_param(params, PARAM_LOW, tiers.T_LOW)
    self.t_high, self.t_low = (hi, lo) if lo <= hi else (tiers.T_HIGH, tiers.T_LOW)
    self.window = _int_param(params, PARAM_WINDOW, tiers.MAP_WINDOW_MPH, 0, 20)

  def tick(self, plate, md, gps, now: float, params=None, request=None, request_temp=None) -> tiers.Decision | None:
    """Observe (always) and, when enabled, act on the open prompt. Returns the decision applied, if any."""
    if params is not None:
      self.refresh(params, now)
    if plate is None:
      return None
    self._observe(plate, md, now)
    p = plate.proposal
    if p is None:
      return None
    d = tiers.decide(p, md, t_high=self.t_high, t_low=self.t_low, past_sign=past_sign(p, gps),
                     construction_temp=self.construction_temp,
                     window=self.window)
    if self._open is not None and self._open.get("seq") == int(p.seq):
      self._open["decision"] = d.reason
    if d.action == tiers.TEMP and self.construction_temp:
      return self._apply_temp(plate, p, d, request_temp)
    if d.action == tiers.CONFIRM and self.enabled:
      return self._apply_confirm(plate, p, d, now, request)
    return None

  # ---- actions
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
        "window": self.window,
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
