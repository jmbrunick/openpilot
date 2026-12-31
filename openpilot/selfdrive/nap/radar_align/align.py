"""Online radar-camera auto-alignment estimator and yRel correction.

Coordinate conventions (openpilot car frame):
  - Radar track: dRel (+forward, m), yRel (+left, m).
  - Camera lead (modelV2.leadsV3[0]): x[0] (+forward from camera, m),
    y[0] (+right, m). In radar's frame:
      vision_d_rel = x[0] - RADAR_TO_CAMERA_M
      vision_y_rel = -y[0]  (+left)
  - Raw lateral residual (radar minus camera, +left):
      err = yRel_raw - vision_y_rel = yRel_raw + y[0]
    Model: err ~= yaw_rad * dRel + lat_m
      yaw_rad > 0: radar shifts targets further left with distance (aimed right)
      lat_m > 0:   constant leftward bias
  - Correction applied to raw radar points before Track update, lead fusion,
    early radar lead, cone line, and path obstacle scan:
      yRel_corr = yRel_raw * cos(eff_yaw) - dRel_raw * sin(eff_yaw) - eff_lat
    Learning always observes yRel_raw (captured before correction) so there is
    no feedback loop.
"""
from __future__ import annotations

from collections import deque
import json
import math
from typing import Any

PARAM_ENABLED = "EVRadarAutoAlign"        # BOOL, default On
PARAM_STATE = "EVRadarAutoAlignState"     # JSON, persisted across drives

RADAR_TO_CAMERA_M = 1.52

# Bosch radar CAN alert matrix (bus 1, 0x501 TeslaRadarAlertMatrix)
RADAR_BUS = 1
ADDR_ALERT = 0x501
ALERT_BIT_ADJUSTMENT_REQ = 4
ALERT_BIT_ADJUSTMENT_NOT_OK = 5
SGU_CONFIRM_FRAMES = 2

# Sample qualification gates
MIN_VISION_PROB = 0.70
MIN_SPEED_MPS = 8.0          # ~18 mph
MAX_STEER_DEG = 3.0
MAX_YAW_RATE_RAD_S = 0.025   # ~1.4 deg/s
MIN_DREL_M = 10.0
MAX_DREL_M = 120.0
MAX_RANGE_DIFF_M = 5.0
MAX_RAW_ERR_M = 4.0
SAMPLE_INTERVAL_S = 0.25     # accept at most 4 Hz

# Range-binned robust fit parameters
BIN_WIDTH_M = 10.0
NUM_BINS = 11                # [10, 20), ..., [110, 120]
BIN_MAX_SAMPLES = 40
MIN_BIN_SAMPLES = 2
MIN_SAMPLES = 40             # ~10 s of straight-road matched lead
FADE_SAMPLES = 40            # smooth 0 -> 1 fade over 40 additional samples
MIN_RANGE_SPREAD_M = 20.0    # require >= 20 m spread across populated bins
FIT_INTERVAL_SAMPLES = 10
HUBER_DELTA_M = 0.35
RIDGE_YAW = 1e-4             # tiny numerical stabilizer (no bias on yaw)
RIDGE_LAT = 1e-2
EMA_ALPHA = 0.15

# Physical safety clamps
MAX_YAW_DEG = 4.0
MAX_YAW_RAD = math.radians(MAX_YAW_DEG)
MAX_LAT_M = 1.0

# Informational alert thresholds ("Radar alignment needs adjustment", once/drive)
# - 0.75 deg produces 0.79 m (~2.6 ft) lateral shift at 60 m.
# - 0.45 m (~1.5 ft) is 30% of the 1.5 m path half-width at all ranges.
# - 0.65 m (~2.1 ft) combined shift at 60 m catches moderate yaw + lateral together.
ALERT_YAW_DEG = 0.75
ALERT_YAW_RAD = math.radians(ALERT_YAW_DEG)
ALERT_LAT_M = 0.45
ALERT_COMBINED_60M = 0.65
ALERT_REF_RANGE_M = 60.0
ALERT_MIN_SPEED_MPS = 2.0
ALERT_HOLD_S = 5.0

PARAM_CHECK_INTERVAL_S = 1.0
SAVE_INTERVAL_S = 30.0
STATE_VERSION = 1


def _median(xs: list[float]) -> float:
  s = sorted(xs)
  n = len(s)
  if n == 0:
    return 0.0
  mid = n // 2
  return s[mid] if (n & 1) else 0.5 * (s[mid - 1] + s[mid])


def _clamp(v: float, lo: float, hi: float) -> float:
  return lo if v < lo else hi if v > hi else v


def _bit(dat: bytes, index: int) -> bool:
  byte_i, bit_i = divmod(index, 8)
  if byte_i >= len(dat):
    return False
  return bool((dat[byte_i] >> bit_i) & 1)


def fit_huber_line(
  pts: list[tuple[float, float, float]],
  huber_delta: float = HUBER_DELTA_M,
  ridge_yaw: float = RIDGE_YAW,
  ridge_lat: float = RIDGE_LAT,
  iters: int = 8,
) -> tuple[float, float] | None:
  """Fit err = yaw * d + lat to [(d, err, weight), ...] with Huber IRLS."""
  if len(pts) < 2:
    return None
  yaw = 0.0
  lat = 0.0
  for _ in range(iters):
    s_w = s_wx = s_wy = s_wxx = s_wxy = 0.0
    for x, y, base_w in pts:
      if base_w <= 0.0:
        continue
      r = y - (yaw * x + lat)
      ar = abs(r)
      hw = 1.0 if ar <= huber_delta else (huber_delta / ar)
      w = base_w * hw
      s_w += w
      s_wx += w * x
      s_wy += w * y
      s_wxx += w * x * x
      s_wxy += w * x * y
    a = s_wxx + ridge_yaw
    b = s_wx
    c = s_w + ridge_lat
    det = a * c - b * b
    if abs(det) < 1e-9:
      return None
    yaw = (c * s_wxy - b * s_wy) / det
    lat = (a * s_wy - b * s_wxy) / det
  if not (math.isfinite(yaw) and math.isfinite(lat)):
    return None
  return yaw, lat


class _AlignedPoint:
  """Lightweight read-only proxy for a radar point with corrected yRel."""
  __slots__ = ("_pt", "yRel")

  def __init__(self, pt: Any, y_rel: float) -> None:
    self._pt = pt
    self.yRel = float(y_rel)

  def __getattr__(self, name: str) -> Any:
    return getattr(self._pt, name)


class RadarAutoAlign:
  """Online radar-to-camera alignment estimator, corrector, and alert tracker."""

  def __init__(self, params: Any = None) -> None:
    self._params = params
    self._params_initialized = params is not None

    self.enabled = True
    self._enabled_check_t = -1e9

    self.yaw_rad = 0.0
    self.lat_m = 0.0
    self.sample_count = 0
    self.range_spread_m = 0.0
    self.confident = False
    self.confidence = 0.0
    self._confident_at_samples = 0

    self._bins: list[deque[tuple[float, float]]] = [
      deque(maxlen=BIN_MAX_SAMPLES) for _ in range(NUM_BINS)
    ]
    self._last_sample_t = -1e9
    self._samples_since_fit = 0

    # Persistence throttling
    self._last_save_t = -1e9
    self._dirty = False

    # SGU alert matrix tracking (CAN 0x501 on bus 1)
    self._sgu_streak = 0
    self.sgu_needs_adjust = False

    # Once-per-drive informational alert latch
    self._alert_started_t: float | None = None
    self._alert_done = False

    self._load_state()
    self._refresh_enabled(0.0, force=True)

  def _get_params(self) -> Any:
    if not self._params_initialized:
      self._params_initialized = True
      try:
        from openpilot.common.params import Params
        self._params = Params()
      except Exception:
        self._params = None
    return self._params

  def _refresh_enabled(self, t: float, force: bool = False) -> bool:
    if not force and (t - self._enabled_check_t) < PARAM_CHECK_INTERVAL_S and t >= self._enabled_check_t:
      return self.enabled
    self._enabled_check_t = t
    p = self._get_params()
    if p is None:
      return self.enabled
    try:
      val = p.get_bool(PARAM_ENABLED)
      self.enabled = True if val is None else bool(val)
    except Exception:
      pass
    return self.enabled

  def _load_state(self) -> None:
    p = self._get_params()
    if p is None:
      return
    try:
      raw = p.get(PARAM_STATE)
      if not raw:
        return
      if isinstance(raw, bytes):
        raw = raw.decode("utf-8", errors="ignore")
      data = json.loads(raw)
      if not isinstance(data, dict):
        return
      yaw = float(data.get("yaw_rad", 0.0))
      lat = float(data.get("lat_m", 0.0))
      samples = int(data.get("samples", 0))
      spread = float(data.get("range_spread_m", 0.0))
      confident = bool(data.get("confident", False))
      if not (math.isfinite(yaw) and math.isfinite(lat) and math.isfinite(spread)):
        return
      self.yaw_rad = _clamp(yaw, -MAX_YAW_RAD, MAX_YAW_RAD)
      self.lat_m = _clamp(lat, -MAX_LAT_M, MAX_LAT_M)
      self.sample_count = max(0, samples)
      self.range_spread_m = max(0.0, spread)
      if confident and self.sample_count >= MIN_SAMPLES and self.range_spread_m >= MIN_RANGE_SPREAD_M:
        self.confident = True
        self.confidence = 1.0
        self._confident_at_samples = max(0, self.sample_count - FADE_SAMPLES)
    except Exception:
      return

  def _save_state(self, t: float, force: bool = False) -> None:
    if not self._dirty or not self.confident:
      return
    if not force and (t - self._last_save_t) < SAVE_INTERVAL_S and t >= self._last_save_t:
      return
    p = self._get_params()
    if p is None:
      return
    payload = json.dumps({
      "version": STATE_VERSION,
      "yaw_rad": round(self.yaw_rad, 6),
      "lat_m": round(self.lat_m, 4),
      "samples": int(self.sample_count),
      "range_spread_m": round(self.range_spread_m, 2),
      "confident": bool(self.confident),
    })
    try:
      p.put(PARAM_STATE, payload)
      self._last_save_t = t
      self._dirty = False
    except Exception:
      pass

  @property
  def active(self) -> bool:
    return self.enabled and self.confidence > 0.0

  @property
  def effective_yaw_rad(self) -> float:
    return self.confidence * self.yaw_rad if self.enabled else 0.0

  @property
  def effective_lat_m(self) -> float:
    return self.confidence * self.lat_m if self.enabled else 0.0

  def correct_y(self, d_rel: float, y_rel: float) -> float:
    """Apply learned rotation + lateral offset correction to a radar point's yRel."""
    if not self.active:
      return float(y_rel)
    eff_yaw = self.confidence * self.yaw_rad
    eff_lat = self.confidence * self.lat_m
    return float(y_rel) * math.cos(eff_yaw) - float(d_rel) * math.sin(eff_yaw) - eff_lat

  def correct_points(self, points: Any, t: float = 0.0) -> tuple[Any, dict[int, float]]:
    """Return (corrected_points, raw_y_by_track_id) without mutating live messages."""
    self._refresh_enabled(t)
    raw_y: dict[int, float] = {}
    for pt in points:
      try:
        raw_y[int(pt.trackId)] = float(pt.yRel)
      except Exception:
        continue
    if not self.active:
      return points, raw_y
    eff_yaw = self.confidence * self.yaw_rad
    eff_lat = self.confidence * self.lat_m
    cos_y = math.cos(eff_yaw)
    sin_y = math.sin(eff_yaw)
    out = []
    for pt in points:
      try:
        d_raw = float(pt.dRel)
        y_raw = float(pt.yRel)
        y_corr = y_raw * cos_y - d_raw * sin_y - eff_lat
        out.append(_AlignedPoint(pt, y_corr))
      except Exception:
        out.append(pt)
    return out, raw_y

  def observe_can(self, can_messages: Any) -> None:
    """Inspect Bosch radar CAN 0x501 alert matrix for adjustmentReq / adjustmentNotOk."""
    if can_messages is None:
      return
    for msg in can_messages:
      try:
        if (int(msg.src) & 0x7F) != RADAR_BUS or int(msg.address) != ADDR_ALERT:
          continue
        dat = bytes(msg.dat)
        req = _bit(dat, ALERT_BIT_ADJUSTMENT_REQ) or _bit(dat, ALERT_BIT_ADJUSTMENT_NOT_OK)
        if req:
          self._sgu_streak += 1
          if self._sgu_streak >= SGU_CONFIRM_FRAMES:
            self.sgu_needs_adjust = True
        else:
          self._sgu_streak = 0
      except Exception:
        continue

  def observe_sample(
    self,
    d_rel: float,
    y_raw: float,
    vision_d_rel: float,
    vision_y_rel: float,
    vision_prob: float,
    v_ego: float,
    steer_deg: float,
    t: float,
    measured: bool = True,
    yaw_rate: float | None = None,
  ) -> bool:
    """Ingest one matched radar-vs-camera lead observation. Returns True if accepted."""
    self._refresh_enabled(t)
    if not self.enabled or not measured:
      return False
    if not (math.isfinite(d_rel) and math.isfinite(y_raw)
            and math.isfinite(vision_d_rel) and math.isfinite(vision_y_rel)
            and math.isfinite(vision_prob) and math.isfinite(v_ego)
            and math.isfinite(steer_deg)):
      return False
    if vision_prob < MIN_VISION_PROB:
      return False
    if v_ego < MIN_SPEED_MPS or abs(steer_deg) > MAX_STEER_DEG:
      return False
    if yaw_rate is not None and math.isfinite(yaw_rate) and abs(yaw_rate) > MAX_YAW_RATE_RAD_S:
      return False
    if d_rel < MIN_DREL_M or d_rel > MAX_DREL_M:
      return False
    if abs(d_rel - vision_d_rel) > MAX_RANGE_DIFF_M:
      return False
    err = y_raw - vision_y_rel
    if abs(err) > MAX_RAW_ERR_M:
      return False
    if (t - self._last_sample_t) < SAMPLE_INTERVAL_S and t >= self._last_sample_t:
      return False

    self._last_sample_t = t
    bin_idx = int((d_rel - MIN_DREL_M) / BIN_WIDTH_M)
    bin_idx = 0 if bin_idx < 0 else (NUM_BINS - 1 if bin_idx >= NUM_BINS else bin_idx)
    self._bins[bin_idx].append((d_rel, err))
    self.sample_count += 1
    self._samples_since_fit += 1

    if self.confident and self.confidence < 1.0:
      prog = (self.sample_count - self._confident_at_samples) / float(FADE_SAMPLES)
      self.confidence = _clamp(prog, 0.0, 1.0)

    if self.sample_count >= MIN_SAMPLES and self._samples_since_fit >= FIT_INTERVAL_SAMPLES:
      self._samples_since_fit = 0
      self._refit(t)

    self._save_state(t)
    return True

  def observe_lead(
    self,
    sm: Any,
    lead_one: dict[str, Any],
    raw_y_by_id: dict[int, float],
    v_ego: float,
    t: float,
    tracks: dict[int, Any] | None = None,
  ) -> bool:
    """Convenience hook called from RadarD.update() after lead_one association."""
    if not self._refresh_enabled(t):
      return False
    if not lead_one or not lead_one.get("present") or not lead_one.get("radar"):
      return False
    tid = lead_one.get("radarTrackId")
    if tid is None or int(tid) not in raw_y_by_id:
      return False
    if tracks is not None:
      tr = tracks.get(int(tid))
      if tr is not None and not bool(getattr(tr, "measured", True)):
        return False
    try:
      model = sm["modelV2"]
      leads_v3 = model.leadsV3
      if not len(leads_v3):
        return False
      lv = leads_v3[0]
      if not len(lv.x) or not len(lv.y):
        return False
      vision_prob = float(lv.prob)
      vision_d_rel = float(lv.x[0]) - RADAR_TO_CAMERA_M
      vision_y_rel = -float(lv.y[0])
      steer_deg = float(sm["carState"].steeringAngleDeg)
      yaw_rate = None
      try:
        oz = model.orientationRate.z
        if len(oz):
          yaw_rate = float(oz[0])
      except Exception:
        yaw_rate = None
    except Exception:
      return False

    return self.observe_sample(
      d_rel=float(lead_one["dRel"]),
      y_raw=raw_y_by_id[int(tid)],
      vision_d_rel=vision_d_rel,
      vision_y_rel=vision_y_rel,
      vision_prob=vision_prob,
      v_ego=float(v_ego),
      steer_deg=steer_deg,
      t=float(t),
      measured=True,
      yaw_rate=yaw_rate,
    )

  def _refit(self, t: float) -> None:
    pts: list[tuple[float, float, float]] = []
    for dq in self._bins:
      if len(dq) >= MIN_BIN_SAMPLES:
        md = _median([p[0] for p in dq])
        me = _median([p[1] for p in dq])
        pts.append((md, me, math.sqrt(len(dq))))
    if len(pts) < 2:
      return
    spread = max(p[0] for p in pts) - min(p[0] for p in pts)
    if spread < MIN_RANGE_SPREAD_M:
      return
    fit = fit_huber_line(pts)
    if fit is None:
      return
    yaw_fit = _clamp(fit[0], -MAX_YAW_RAD, MAX_YAW_RAD)
    lat_fit = _clamp(fit[1], -MAX_LAT_M, MAX_LAT_M)

    self.range_spread_m = max(self.range_spread_m, spread)
    first_confident = not self.confident
    if first_confident:
      self.yaw_rad = yaw_fit
      self.lat_m = lat_fit
      self.confident = True
      self._confident_at_samples = self.sample_count
      self.confidence = _clamp(1.0 / float(FADE_SAMPLES), 0.0, 1.0)
    else:
      self.yaw_rad = _clamp((1.0 - EMA_ALPHA) * self.yaw_rad + EMA_ALPHA * yaw_fit, -MAX_YAW_RAD, MAX_YAW_RAD)
      self.lat_m = _clamp((1.0 - EMA_ALPHA) * self.lat_m + EMA_ALPHA * lat_fit, -MAX_LAT_M, MAX_LAT_M)
    self._dirty = True
    if first_confident:
      self._save_state(t, force=True)

  def needs_adjustment(self) -> bool:
    """True when learned misalignment or Bosch SGU alert warrants physical adjustment."""
    if not self.enabled:
      return False
    if self.sgu_needs_adjust:
      return True
    if not self.confident:
      return False
    if abs(self.yaw_rad) >= ALERT_YAW_RAD:
      return True
    if abs(self.lat_m) >= ALERT_LAT_M:
      return True
    combined_60 = abs(self.lat_m + ALERT_REF_RANGE_M * math.sin(self.yaw_rad))
    return combined_60 >= ALERT_COMBINED_60M

  def update_alert(self, v_ego: float, t: float) -> bool:
    """Once-per-drive informational alert pulse (True for ALERT_HOLD_S seconds)."""
    self._refresh_enabled(t)
    if not self.enabled or self._alert_done:
      return False
    if self._alert_started_t is not None:
      if (t - self._alert_started_t) >= ALERT_HOLD_S or t < self._alert_started_t:
        self._alert_done = True
        return False
      return True
    if v_ego >= ALERT_MIN_SPEED_MPS and self.needs_adjustment():
      self._alert_started_t = t
      return True
    return False
