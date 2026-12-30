"""Pure-numpy signal lamp shape classifier (round / left / right / unknown).

Runs on the device with numpy only (no OpenCV, scipy, or PIL). Uses a full-res
luma crop around the detected lamp plus the half-res V chroma plane.
"""
from __future__ import annotations

from collections import Counter

import numpy as np

TEMPLATE_N = 24
CROP_HALF_PX = 48  # 96x96 full-res luma, 48x48 half-res chroma


def _resize_nn(a: np.ndarray, n: int = TEMPLATE_N) -> np.ndarray:
  h, w = a.shape
  yi = np.minimum(((np.arange(n) + 0.5) * h / n).astype(np.intp), h - 1)
  xi = np.minimum(((np.arange(n) + 0.5) * w / n).astype(np.intp), w - 1)
  return a[yi][:, xi].astype(np.float32)


def _norm_mask(m: np.ndarray) -> np.ndarray:
  ys, xs = np.nonzero(m)
  if len(xs) == 0:
    return np.zeros((TEMPLATE_N, TEMPLATE_N), dtype=np.float32)
  a = m[ys.min():ys.max() + 1, xs.min():xs.max() + 1]
  h, w = a.shape
  s = max(h, w)
  sq = np.zeros((s, s), dtype=np.float32)
  y0 = (s - h) // 2
  x0 = (s - w) // 2
  sq[y0:y0 + h, x0:x0 + w] = a
  return _resize_nn(sq, TEMPLATE_N)


def _raster_polygon(size: int, pts: list[tuple[float, float]]) -> np.ndarray:
  """Fill a simple polygon on a (size, size) bool grid using ray casting."""
  yy, xx = np.mgrid[0:size, 0:size]
  px = xx.astype(np.float32) + 0.5
  py = yy.astype(np.float32) + 0.5
  inside = np.zeros((size, size), dtype=bool)
  n = len(pts)
  for i in range(n):
    x1, y1 = pts[i]
    x2, y2 = pts[(i + 1) % n]
    cond = (y1 > py) != (y2 > py)
    x_int = x1 + (py - y1) * (x2 - x1) / (y2 - y1 + 1e-12)
    inside ^= cond & (px < x_int)
  return inside


def _build_templates() -> dict[str, np.ndarray]:
  s = 48
  c = s / 2.0
  yy, xx = np.mgrid[0:s, 0:s]
  circle = ((xx + 0.5 - c) ** 2 + (yy + 0.5 - c) ** 2) <= (c - 0.5) ** 2
  res: dict[str, np.ndarray] = {"round": _norm_mask(circle)}
  for name, hw, head, shaft in (
    ("left", 24.0, 26.0, 8.0),
    ("left2", 20.0, 22.0, 6.0),
    ("left3", 24.0, 18.0, 10.0),
  ):
    poly = [
      (0.0, c), (head, c - hw), (head, c - shaft), (s - 1.0, c - shaft),
      (s - 1.0, c + shaft), (head, c + shaft), (head, c + hw),
    ]
    res[name] = _norm_mask(_raster_polygon(s, poly))
  res["right"] = res["left"][:, ::-1].copy()
  res["right2"] = res["left2"][:, ::-1].copy()
  res["right3"] = res["left3"][:, ::-1].copy()
  return res


TEMPLATES = _build_templates()


def _iou(a: np.ndarray, b: np.ndarray) -> float:
  denom = float(np.maximum(a, b).sum())
  if denom <= 1e-6:
    return 0.0
  return float(np.minimum(a, b).sum() / denom)


def _center_component(mask: np.ndarray) -> np.ndarray | None:
  h, w = mask.shape
  ys, xs = np.nonzero(mask)
  if len(xs) == 0:
    return None
  j = int(np.argmin((ys - h * 0.5) ** 2 + (xs - w * 0.5) ** 2))
  seen = np.zeros_like(mask, dtype=bool)
  start = (int(ys[j]), int(xs[j]))
  seen[start] = True
  stack = [start]
  while stack:
    y, x = stack.pop()
    for dy in (-1, 0, 1):
      yy = y + dy
      if yy < 0 or yy >= h:
        continue
      for dx in (-1, 0, 1):
        xx = x + dx
        if 0 <= xx < w and mask[yy, xx] and not seen[yy, xx]:
          seen[yy, xx] = True
          stack.append((yy, xx))
  return seen


def extract_crop(y_full: np.ndarray | None, v_half: np.ndarray | None,
                 x: float, y: float, half: int = CROP_HALF_PX) -> tuple[np.ndarray, np.ndarray] | None:
  """Zero-padding-safe (y_crop, v_crop) centered at full-res (x, y)."""
  if y_full is None or v_half is None:
    return None
  fh, fw = y_full.shape[:2]
  vh, vw = v_half.shape[:2]
  cx = int(round(x))
  cy = int(round(y))
  x0, x1 = cx - half, cx + half
  y0, y1 = cy - half, cy + half
  if x0 < 0 or y0 < 0 or x1 > fw or y1 > fh:
    return None
  vx0, vx1 = x0 // 2, x1 // 2
  vy0, vy1 = y0 // 2, y1 // 2
  if vx0 < 0 or vy0 < 0 or vx1 > vw or vy1 > vh:
    return None
  yc = y_full[y0:y1, x0:x1]
  vc = v_half[vy0:vy1, vx0:vx1]
  if yc.shape != (half * 2, half * 2) or vc.shape != (half, half):
    return None
  return yc, vc


def classify_lamp_shape(lamp, crop: tuple[np.ndarray, np.ndarray] | None) -> str:
  """Return 'round', 'left', 'right', or 'unknown'."""
  if crop is None:
    return "unknown"
  y = crop[0].astype(np.float32)
  v = crop[1].astype(np.float32) - 128.0
  vv = np.repeat(np.repeat(v, 2, axis=0), 2, axis=1)
  h, w = y.shape
  rx = int(min(w // 2 - 1, max(13.0, lamp.w * 0.6 + 3.0)))
  ry = int(min(h // 2 - 1, max(13.0, lamp.h * 0.6 + 3.0)))
  region = np.zeros((h, w), dtype=bool)
  region[max(0, h // 2 - ry):h // 2 + ry + 1, max(0, w // 2 - rx):w // 2 + rx + 1] = True

  chroma = vv if lamp.color == "red" else -vv
  signal = y + 1.6 * chroma
  # At night chroma blooms; the bright full-resolution luma core preserves shape.
  if (float(np.median(y[~region])) < 75.0
      and float(y[h // 2 - 10:h // 2 + 11, w // 2 - 10:w // 2 + 11].max()) >= 205.0):
    signal = y

  peak = float(np.percentile(signal[region], 98))
  bg = min(float(np.percentile(signal[region], 15)), peak - 10.0)
  votes: Counter[str] = Counter()
  for frac in (0.35, 0.50, 0.65):
    thr = bg + frac * (peak - bg)
    comp = _center_component((signal >= thr) & region)
    if comp is None:
      continue
    ys, xs = np.nonzero(comp)
    ch = int(ys.max() - ys.min() + 1)
    cw = int(xs.max() - xs.min() + 1)
    if ch < 3 or cw < 4:
      votes["unknown"] += 1
      continue
    norm = _norm_mask(comp)
    scores = {k: _iou(norm, tmpl) for k, tmpl in TEMPLATES.items()}
    r_sc = scores["round"]
    l_sc = max(scores["left"], scores["left2"], scores["left3"])
    ri_sc = max(scores["right"], scores["right2"], scores["right3"])
    fill = float(comp.sum()) / float(max(1, ch * cw))
    if max(ch, cw) < 7:
      best = "unknown"
    elif l_sc >= 0.58 and (l_sc - r_sc) >= 0.08 and (l_sc - ri_sc) >= 0.06 and fill <= 0.68:
      best = "left"
    elif ri_sc >= 0.58 and (ri_sc - r_sc) >= 0.08 and (ri_sc - l_sc) >= 0.06 and fill <= 0.68:
      best = "right"
    elif r_sc >= 0.68 and (r_sc - max(l_sc, ri_sc)) >= 0.05:
      best = "round"
    else:
      best = "unknown"
    votes[best] += 1
  if not votes:
    return "unknown"
  best, cnt = votes.most_common(1)[0]
  return best if cnt >= 2 else "unknown"
