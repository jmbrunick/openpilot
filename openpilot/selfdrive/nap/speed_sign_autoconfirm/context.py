"""School and construction context around a read speed-limit sign.

Pure numpy (the 3X image has no cv2). Works on the NV12 capture crop the
reader already copied (speedsignd two_stage read), converted to HSV at half
resolution (OpenCV convention: H 0-180, S/V 0-255).

Regions, relative to the sign box (x, y, w, h) in crop pixels:
  up    the plate band right above the sign: x0..x1, y0-0.45h .. y0-0.02h
        (SCHOOL / WORK ZONE / ROAD WORK plates sit here)
  side  the same band height beside the sign, 0.1w..1.0w out on each side
        (foliage, sunset sky and street lights fill these too; a plate does not)
  box   the sign face, inset 10%
  edge  four 0.15w/0.15h strips around the box (an orange border / backing)

School (fluorescent yellow-green or yellow SCHOOL panel above the sign):
  up_fyg >= SCHOOL_UP and side_fyg <= SCHOOL_SIDE_RATIO * up_fyg and box_fyg <= SCHOOL_BOX_MAX.
Construction (solid orange block: WORK ZONE / ROAD WORK plate, orange border or backing):
  (up_or >= CONSTR_UP and up_or > CONSTR_SIDE_RATIO * side_or and box_or < CONSTR_BOX_MAX
   and up_red < 0.5 * up_or)
  or (edge_or_min >= CONSTR_EDGE_MIN and edge_red < 0.5 * edge_or and side_or < 0.5 * edge_or)
  Orange is H 5-19 with S >= 140; brake lights / tail lights are H <= 4 or >= 170 (red) and
  are counted separately so they cannot pass as orange; sunsets and autumn trees fill the
  side bands as much as the up band (and stay below S 140 / up 0.5 in the data), so the
  block + side-contrast rule rejects them.

Tuned Dec 8 2026 on speedsign-train dataset_d11 (23.9k labelled boxes, 433 school boxes in
31 passes, 2 physical construction speed signs): see docs-nap/speed-sign-autoconfirm.md.
"""
from __future__ import annotations

import numpy as np

FYG = (22, 48, 80, 40)       # hue lo, hue hi, S min, V min (yellow through fluorescent yellow-green)
ORANGE = (5, 19, 140, 60)
RED = (170, 4, 140, 60)      # wraps through 0

SCHOOL_UP = 0.12
SCHOOL_SIDE_RATIO = 0.4
SCHOOL_BOX_MAX = 0.10
CONSTR_UP = 0.50
CONSTR_SIDE_RATIO = 2.0
CONSTR_BOX_MAX = 0.35
CONSTR_EDGE_MIN = 0.25


def rgb_to_hsv(rgb: np.ndarray) -> np.ndarray:
  """uint8 RGB (..., 3) -> uint8 HSV in OpenCV's convention (H 0-180)."""
  f = rgb.astype(np.float32)
  r, g, b = f[..., 0], f[..., 1], f[..., 2]
  v = np.maximum(np.maximum(r, g), b)
  mn = np.minimum(np.minimum(r, g), b)
  d = v - mn
  s = np.where(v > 0, d * 255.0 / np.maximum(v, 1e-6), 0.0)
  dd = np.maximum(d, 1e-6)
  h = np.where(v == r, (g - b) / dd * 60.0,
       np.where(v == g, 120.0 + (b - r) / dd * 60.0, 240.0 + (r - g) / dd * 60.0))
  h = np.where(d > 0, h, 0.0)
  h = np.mod(h, 360.0) / 2.0
  return np.stack([np.clip(np.round(h), 0, 179), np.clip(np.round(s), 0, 255), np.clip(np.round(v), 0, 255)],
                  axis=-1).astype(np.uint8)


def nv12_to_hsv_half(y: np.ndarray, uv: np.ndarray) -> np.ndarray | None:
  """NV12 planes (Y h x w, interleaved UV h/2 x w) -> HSV at half resolution (BT.601 limited)."""
  if y is None or uv is None or y.ndim != 2 or uv.ndim != 2:
    return None
  hh, ww = y.shape[0] // 2, y.shape[1] // 2
  hh, ww = min(hh, uv.shape[0]), min(ww, uv.shape[1] // 2)
  if hh < 2 or ww < 2:
    return None
  yy = y[:hh * 2, :ww * 2].astype(np.float32).reshape(hh, 2, ww, 2).mean(axis=(1, 3))
  u = uv[:hh, 0:ww * 2:2].astype(np.float32) - 128.0
  v = uv[:hh, 1:ww * 2:2].astype(np.float32) - 128.0
  c = 1.164 * (yy - 16.0)
  rgb = np.stack([c + 1.596 * v, c - 0.392 * u - 0.813 * v, c + 2.017 * u], axis=-1)
  return rgb_to_hsv(np.clip(rgb, 0, 255).astype(np.uint8))


def _mask(sub: np.ndarray, spec) -> np.ndarray:
  lo, hi, smin, vmin = spec
  h = sub[..., 0].astype(np.int16)
  hm = ((h >= lo) & (h <= hi)) if lo <= hi else ((h >= lo) | (h <= hi))
  return hm & (sub[..., 1] >= smin) & (sub[..., 2] >= vmin)


def _region(hsv, x0, y0, x1, y1):
  H, W = hsv.shape[:2]
  x0, x1 = int(max(0, x0)), int(min(W, x1))
  y0, y1 = int(max(0, y0)), int(min(H, y1))
  if x1 - x0 < 2 or y1 - y0 < 2:
    return None
  return hsv[y0:y1, x0:x1]


def _frac(sub, spec) -> float:
  if sub is None or sub.size == 0:
    return 0.0
  return float(_mask(sub, spec).mean())


def features(hsv: np.ndarray, box) -> dict:
  """Colour fractions around box = (x, y, w, h) in hsv pixel coordinates."""
  x0, y0, bw, bh = (float(v) for v in box)
  x1, y1 = x0 + bw, y0 + bh
  up = _region(hsv, x0, y0 - 0.45 * bh, x1, y0 - 0.02 * bh)
  lft = _region(hsv, x0 - 1.0 * bw, y0 - 0.45 * bh, x0 - 0.1 * bw, y0 + 0.3 * bh)
  rgt = _region(hsv, x1 + 0.1 * bw, y0 - 0.45 * bh, x1 + 1.0 * bw, y0 + 0.3 * bh)
  face = _region(hsv, x0 + 0.1 * bw, y0 + 0.1 * bh, x1 - 0.1 * bw, y1 - 0.1 * bh)
  edges = [
    _region(hsv, x0 - 0.15 * bw, y0 - 0.15 * bh, x1 + 0.15 * bw, y0),
    _region(hsv, x0 - 0.15 * bw, y1, x1 + 0.15 * bw, y1 + 0.15 * bh),
    _region(hsv, x0 - 0.15 * bw, y0, x0, y1),
    _region(hsv, x1, y0, x1 + 0.15 * bw, y1),
  ]
  e_or = [_frac(e, ORANGE) for e in edges]
  return {
    "up_fyg": _frac(up, FYG), "side_fyg": max(_frac(lft, FYG), _frac(rgt, FYG)), "box_fyg": _frac(face, FYG),
    "up_or": _frac(up, ORANGE), "side_or": max(_frac(lft, ORANGE), _frac(rgt, ORANGE)), "box_or": _frac(face, ORANGE),
    "up_red": _frac(up, RED),
    "edge_or": float(sum(e_or) / len(e_or)), "edge_or_min": float(min(e_or)),
    "edge_red": float(sum(_frac(e, RED) for e in edges) / len(edges)),
    "up_ok": up is not None,
  }


def is_school(f: dict) -> bool:
  return bool(f.get("up_ok")) and f["up_fyg"] >= SCHOOL_UP and \
    f["side_fyg"] <= SCHOOL_SIDE_RATIO * f["up_fyg"] and f["box_fyg"] <= SCHOOL_BOX_MAX


def is_construction(f: dict) -> bool:
  plate = bool(f.get("up_ok")) and f["up_or"] >= CONSTR_UP and f["up_or"] > CONSTR_SIDE_RATIO * f["side_or"] \
    and f["box_or"] < CONSTR_BOX_MAX and f["up_red"] < 0.5 * f["up_or"]
  border = f["edge_or_min"] >= CONSTR_EDGE_MIN and f["edge_red"] < 0.5 * f["edge_or"] \
    and f["side_or"] < 0.5 * f["edge_or"]   # a border hugs the sign; a sunset fills the sides too
  return bool(plate or border)


def classify_hsv(hsv: np.ndarray, box) -> dict:
  f = features(hsv, box)
  return {"school": is_school(f), "construction": is_construction(f),
          **{k: round(float(v), 3) for k, v in f.items() if k != "up_ok"}}


def read_context(crop, frame_box) -> dict | None:
  """Context for one read. crop = Nv12DetectCrop (y, uv, crop=(x, y, w, h) in frame px);
  frame_box = the sign box (x, y, w, h) in frame px. None when it cannot be computed."""
  try:
    if crop is None or frame_box is None or getattr(crop, "uv", None) is None:
      return None
    hsv = nv12_to_hsv_half(crop.y, crop.uv)
    if hsv is None:
      return None
    cx, cy = float(crop.crop[0]), float(crop.crop[1])
    x, y, w, h = (float(v) for v in frame_box)
    if w < 4 or h < 4:
      return None
    return classify_hsv(hsv, ((x - cx) / 2.0, (y - cy) / 2.0, w / 2.0, h / 2.0))
  except Exception:
    return None


class ContextBook:
  """Per-track school / construction hits across a track's reads (speedsignd main loop)."""
  MAX_TRACKS = 64

  def __init__(self) -> None:
    self.t: dict = {}

  def add(self, tid, ctx: dict | None) -> None:
    if tid is None or not ctx:
      return
    e = self.t.setdefault(tid, {"n": 0, "school": 0, "construction": 0})
    e["n"] += 1
    e["school"] += int(bool(ctx.get("school")))
    e["construction"] += int(bool(ctx.get("construction")))
    if len(self.t) > self.MAX_TRACKS:
      for k in list(self.t)[: len(self.t) - self.MAX_TRACKS]:
        self.t.pop(k, None)

  def summary(self, tid) -> dict:
    e = self.t.get(tid)
    if not e or e["n"] <= 0:
      return {"ctx_known": False, "school": False, "construction": False, "ctx_reads": 0}
    # Any read seeing a SCHOOL panel / orange block flags the sign: both flags only
    # ever move a sign away from persistent auto-confirm, so the cheap side is "any".
    return {"ctx_known": True, "school": e["school"] > 0, "construction": e["construction"] > 0, "ctx_reads": e["n"]}
