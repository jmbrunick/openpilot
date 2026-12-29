"""Lightweight central-face feature extraction & matching (ARM64-friendly).

Focuses strictly on the central face (eyes, nose, mouth) so hats, hair, and
background do not break matching. Splits features into an upper band
(eyes/brow/bridge) and a lower band (nose/mouth/philtrum/jaw) with
illumination normalization (day vs. night IR) and adaptive sunglasses/occlusion
weighting so dark sunglasses smoothly shift weight onto nose & mouth.

Uses only numpy and stdlib (no OpenCV/cv2, which is not installed in the
comma 3X runtime). The image ops below reproduce the cv2 results they replace.

"""
from __future__ import annotations

from dataclasses import dataclass
from typing import TypeGuard, Any

import numpy as np


# ---------------------------------------------------------------------------
# Pure-NumPy image ops (replacements for cv2.cvtColor/resize/CLAHE/GaussianBlur/Sobel)
# ---------------------------------------------------------------------------

def bgr_to_gray(img: np.ndarray) -> np.ndarray:
  """cv2.cvtColor(..., COLOR_BGR2GRAY) equivalent (fixed-point BT.601)."""
  b = img[..., 0].astype(np.float64)
  g = img[..., 1].astype(np.float64)
  r = img[..., 2].astype(np.float64)
  y = (b * 1868.0 + g * 9617.0 + r * 4899.0) / 16384.0
  if img.dtype == np.uint8:
    return np.clip(np.rint(y), 0, 255).astype(np.uint8)
  return y.astype(img.dtype)


def _axis_area_matrix(n_src: int, n_dst: int) -> np.ndarray:
  scale = n_src / n_dst
  m = np.zeros((n_dst, n_src), dtype=np.float64)
  for i in range(n_dst):
    a = i * scale
    b = (i + 1) * scale
    lo = int(np.floor(a))
    hi = min(int(np.ceil(b)), n_src)
    idx = np.arange(lo, hi)
    m[i, idx] = (np.minimum(b, idx + 1) - np.maximum(a, idx)) / scale
  return m


def _resize_area(src: np.ndarray, oh: int, ow: int) -> np.ndarray:
  h, w = src.shape
  out = src.astype(np.float64)
  if oh != h:
    out = _axis_area_matrix(h, oh) @ out
  if ow != w:
    out = out @ _axis_area_matrix(w, ow).T
  return out


def resize(src: np.ndarray, size: tuple[int, int]) -> np.ndarray:
  """cv2.resize(..., interpolation=cv2.INTER_AREA) equivalent for 2D arrays.

  size is (width, height), like cv2.
  """
  ow, oh = int(size[0]), int(size[1])
  h, w = src.shape[:2]
  if oh == h and ow == w:
    return src.copy()
  out = _resize_area(src, oh, ow)
  if src.dtype == np.uint8:
    return np.clip(np.rint(out), 0, 255).astype(np.uint8)
  return out.astype(src.dtype)


def _gauss_kernel(sigma: float) -> np.ndarray:
  ksize = int(round(sigma * 4 * 2 + 1)) | 1
  x = np.arange(ksize, dtype=np.float64) - (ksize - 1) * 0.5
  k = np.exp(-0.5 / (sigma * sigma) * x * x)
  return k / k.sum()


def gaussian_blur(src: np.ndarray, sigma: float) -> np.ndarray:
  """cv2.GaussianBlur(src, (0, 0), sigmaX=sigma) equivalent (float32, reflect-101 borders)."""
  k = _gauss_kernel(sigma)
  r = len(k) // 2
  s = src.astype(np.float64)
  p = np.pad(s, ((0, 0), (r, r)), mode="reflect")
  tmp = np.zeros_like(s)
  for i, kv in enumerate(k):
    tmp += kv * p[:, i:i + s.shape[1]]
  p = np.pad(tmp, ((r, r), (0, 0)), mode="reflect")
  out = np.zeros_like(s)
  for i, kv in enumerate(k):
    out += kv * p[i:i + s.shape[0], :]
  return out.astype(np.float32)


def sobel(src: np.ndarray, dx: int, dy: int) -> np.ndarray:
  """cv2.Sobel(src, cv2.CV_32F, dx, dy, ksize=3) equivalent (reflect-101 borders)."""
  s = src.astype(np.float64)
  p = np.pad(s, 1, mode="reflect")
  h, w = s.shape

  def win(oy, ox):
    return p[1 + oy:1 + oy + h, 1 + ox:1 + ox + w]

  if dx == 1 and dy == 0:
    # smooth vertically [1,2,1], differentiate horizontally [-1,0,1]
    left = win(-1, -1) + 2 * win(0, -1) + win(1, -1)
    right = win(-1, 1) + 2 * win(0, 1) + win(1, 1)
    return (right - left).astype(np.float32)
  if dx == 0 and dy == 1:
    top = win(-1, -1) + 2 * win(-1, 0) + win(-1, 1)
    bot = win(1, -1) + 2 * win(1, 0) + win(1, 1)
    return (bot - top).astype(np.float32)
  raise ValueError("unsupported Sobel order")


def clahe(src: np.ndarray, clip_limit: float = 2.0, tiles: tuple[int, int] = (4, 4)) -> np.ndarray:
  """cv2.createCLAHE(clipLimit, tileGridSize).apply(uint8) equivalent."""
  img = src.astype(np.uint8, copy=False)
  h, w = img.shape
  tiles_x, tiles_y = tiles
  hist_size = 256
  bottom = (tiles_y - (h % tiles_y)) % tiles_y
  right = (tiles_x - (w % tiles_x)) % tiles_x
  ext = np.pad(img, ((0, bottom), (0, right)), mode="reflect") if (bottom or right) else img
  eh, ew = ext.shape
  th, tw = eh // tiles_y, ew // tiles_x
  tile_total = th * tw
  lut_scale = np.float32(hist_size - 1) / np.float32(tile_total)
  clip = 0
  if clip_limit > 0.0:
    clip = max(int(clip_limit * tile_total / hist_size), 1)
  lut = np.zeros((tiles_y, tiles_x, hist_size), dtype=np.uint8)
  for ty in range(tiles_y):
    for tx in range(tiles_x):
      tile = ext[ty * th:(ty + 1) * th, tx * tw:(tx + 1) * tw]
      hist = np.bincount(tile.ravel(), minlength=hist_size).astype(np.int64)
      if clip > 0:
        over = hist > clip
        clipped = int((hist[over] - clip).sum())
        hist[over] = clip
        batch = clipped // hist_size
        residual = clipped - batch * hist_size
        hist += batch
        if residual != 0:
          step = max(hist_size // residual, 1)
          i = 0
          while i < hist_size and residual > 0:
            hist[i] += 1
            residual -= 1
            i += step
      cdf = np.cumsum(hist).astype(np.float32) * lut_scale
      lut[ty, tx] = np.clip(np.rint(cdf), 0, 255).astype(np.uint8)  # cvRound: nearest, ties to even
  # bilinear interpolation between tile centers
  xs = np.arange(w, dtype=np.float32) / np.float32(tw) - 0.5
  tx1 = np.floor(xs).astype(int)
  tx2 = tx1 + 1
  xa = (xs - tx1).astype(np.float32)
  xa1 = 1.0 - xa
  tx1 = np.clip(tx1, 0, tiles_x - 1)
  tx2 = np.clip(tx2, 0, tiles_x - 1)
  ys = np.arange(h, dtype=np.float32) / np.float32(th) - 0.5
  ty1 = np.floor(ys).astype(int)
  ty2 = ty1 + 1
  ya = (ys - ty1).astype(np.float32)
  ya1 = 1.0 - ya
  ty1 = np.clip(ty1, 0, tiles_y - 1)
  ty2 = np.clip(ty2, 0, tiles_y - 1)
  v = img.astype(int)
  l11 = lut[ty1[:, None], tx1[None, :], v].astype(np.float32)
  l12 = lut[ty1[:, None], tx2[None, :], v].astype(np.float32)
  l21 = lut[ty2[:, None], tx1[None, :], v].astype(np.float32)
  l22 = lut[ty2[:, None], tx2[None, :], v].astype(np.float32)
  res = (l11 * xa1[None, :] + l12 * xa[None, :]) * ya1[:, None] + (l21 * xa1[None, :] + l22 * xa[None, :]) * ya[:, None]
  return np.clip(np.rint(res), 0, 255).astype(np.uint8)


# Reference cabin camera dimensions on comma 3X
REF_WIDTH = 1928
REF_HEIGHT = 1208

# Canonical central-face patch size
PATCH_SIZE = 64
# Upper band covers rows [0, 28) (eyebrows, eyes, upper nose bridge)
UPPER_END_ROW = 28
# Lower band covers rows [26, 64) (nose tip/wings, philtrum, mouth, lower cheeks)
LOWER_START_ROW = 28

# Minimum quality gates for driverStateV2 face metadata
MIN_FACE_PROB = 0.70
MAX_ORIENTATION_STD = 0.25
MAX_HEAD_YAW_RAD = 0.48
MAX_HEAD_PITCH_RAD = 0.42

# Adaptive band weights
CLEAR_UPPER_WEIGHT = 0.45
CLEAR_LOWER_WEIGHT = 0.55
OCCLUDED_UPPER_WEIGHT = 0.08
OCCLUDED_LOWER_WEIGHT = 0.92

# Dual-occlusion (sunglasses + mask/scarf) detection.
# Eye band counts as occluded at/above this eye_occlusion value.
EYE_BAND_OCCLUDED_MIN = 0.55
# Lower band (nose/mouth) counts as covered when the fraction of strong-edge
# pixels in the raw lower band falls below this (a mask/scarf is mostly flat).
LOWER_BAND_EDGE_MAG = 40.0
LOWER_BAND_FLAT_EDGE_FRAC = 0.05   # at/below -> fully flat (occlusion 1.0)
LOWER_BAND_CLEAR_EDGE_FRAC = 0.14  # at/above -> textured lower face (occlusion 0.0)
LOWER_BAND_OCCLUDED_MIN = 0.50


@dataclass(frozen=True)
class UnusableFace:
  """Explicit 'no clean reading' result (never a descriptor, never stored)."""
  reason: str = "dual_occluded"
  eye_occlusion: float = 0.0
  lower_occlusion: float = 0.0


def is_usable_descriptor(reading: Any) -> TypeGuard[FaceDescriptor]:
  """True only for a real FaceDescriptor (not None, not an UnusableFace)."""
  return isinstance(reading, FaceDescriptor)


@dataclass(frozen=True)
class FaceDescriptor:
  """Compact, illumination-normalized central-face descriptor."""
  upper: tuple[float, ...]
  lower: tuple[float, ...]
  eye_occlusion: float  # 0.0 (clear eyes) .. 1.0 (sunglasses / heavy eye occlusion)
  captured_at: float = 0.0

  def to_dict(self) -> dict[str, Any]:
    return {
      "upper": [round(float(x), 5) for x in self.upper],
      "lower": [round(float(x), 5) for x in self.lower],
      "eye_occlusion": round(float(self.eye_occlusion), 4),
      "captured_at": round(float(self.captured_at), 3),
    }

  @classmethod
  def from_dict(cls, data: dict[str, Any]) -> FaceDescriptor:
    return cls(
      upper=tuple(float(x) for x in data["upper"]),
      lower=tuple(float(x) for x in data["lower"]),
      eye_occlusion=float(data.get("eye_occlusion", 0.0)),
      captured_at=float(data.get("captured_at", 0.0)),
    )


def face_bbox_from_driver_state(
  driver_data: Any,
  frame_width: int,
  frame_height: int,
) -> tuple[int, int, int, int] | None:
  """Project driverStateV2 DriverData facePosition into a cabin-image bbox.

  Returns (x0, y0, x1, y1) in pixel coordinates, or None if the face is
  missing, turned away, or low confidence.
  """
  if driver_data is None:
    return None
  try:
    face_prob = float(driver_data.faceProb)
    if face_prob < MIN_FACE_PROB:
      return None
    ori_std = driver_data.faceOrientationStd
    if len(ori_std) >= 2 and max(float(ori_std[0]), float(ori_std[1])) > MAX_ORIENTATION_STD:
      return None
    ori = driver_data.faceOrientation
    if len(ori) >= 2:
      pitch, yaw = abs(float(ori[0])), abs(float(ori[1]))
      if pitch > MAX_HEAD_PITCH_RAD or yaw > MAX_HEAD_YAW_RAD:
        return None
    pos = driver_data.facePosition
    if len(pos) < 2:
      return None
    face_x, face_y = float(pos[0]), float(pos[1])
  except Exception:
    return None

  # Projection matches openpilot's cabin camera face overlay (1928x1208 reference)
  sx = float(frame_width) / float(REF_WIDTH)
  sy = float(frame_height) / float(REF_HEIGHT)
  cx = (1080.0 - 1714.0 * face_x) * sx
  cy = (-135.0 + (504.0 + abs(face_x) * 112.0) + (1205.0 - abs(face_x) * 724.0) * face_y) * sy
  half_w = 130.0 * sx
  half_h = 150.0 * sy

  x0 = int(round(max(0.0, cx - half_w)))
  y0 = int(round(max(0.0, cy - half_h)))
  x1 = int(round(min(float(frame_width), cx + half_w)))
  y1 = int(round(min(float(frame_height), cy + half_h)))
  if x1 - x0 < 32 or y1 - y0 < 32:
    return None
  return (x0, y0, x1, y1)


def extract_y_plane_from_nv12(buf: Any) -> np.ndarray | None:
  """Extract the 2D uint8 grayscale luminance (Y) plane from a VisionIpc NV12 buffer."""
  try:
    w = int(buf.width)
    h = int(buf.height)
    stride = int(getattr(buf, "stride", w)) or w
    if w <= 0 or h <= 0 or stride < w:
      return None
    data = np.frombuffer(buf.data, dtype=np.uint8)
    if data.size < h * stride:
      return None
    return data[: h * stride].reshape((h, stride))[:, :w].copy()
  except Exception:
    return None


def crop_central_face(
  gray: np.ndarray,
  face_bbox: tuple[int, int, int, int],
  out_size: int = PATCH_SIZE,
) -> np.ndarray | None:
  """Crop tightly to the central face (eyebrows, eyes, nose, mouth).

  Trims top 22% (hat/forehead/hair), bottom 10% (chin/collar), and 12% on
  each side (ears/hair/background) so hats and hairstyles do not alter the crop.
  """
  if gray is None or gray.ndim < 2:
    return None
  if gray.ndim == 3:
    gray = bgr_to_gray(gray)
  h_img, w_img = gray.shape[:2]
  x0, y0, x1, y1 = face_bbox
  bw = x1 - x0
  bh = y1 - y0
  if bw < 24 or bh < 24:
    return None

  cx0 = int(round(x0 + 0.12 * bw))
  cx1 = int(round(x1 - 0.12 * bw))
  cy0 = int(round(y0 + 0.22 * bh))
  cy1 = int(round(y1 - 0.10 * bh))

  cx0 = max(0, min(w_img - 1, cx0))
  cx1 = max(cx0 + 1, min(w_img, cx1))
  cy0 = max(0, min(h_img - 1, cy0))
  cy1 = max(cy0 + 1, min(h_img, cy1))

  crop = gray[cy0:cy1, cx0:cx1]
  if crop.shape[0] < 16 or crop.shape[1] < 16:
    return None
  return resize(crop, (out_size, out_size))


def _normalize_illumination(patch: np.ndarray) -> np.ndarray:
  """Illumination-normalize a uint8 grayscale patch for day/night IR invariance."""
  u8 = patch.astype(np.uint8, copy=False)
  eq = clahe(u8, clip_limit=2.0, tiles=(4, 4)).astype(np.float32)
  # Difference-of-Gaussians style local contrast normalization
  blur = gaussian_blur(eq, 5.0)
  highpass = eq - blur
  std = float(np.std(highpass))
  if std < 1e-4:
    return np.zeros_like(highpass, dtype=np.float32)
  return (highpass - float(np.mean(highpass))) / std


def estimate_eye_occlusion(
  central_patch: np.ndarray,
  sunglasses_prob: float = 0.0,
) -> float:
  """Estimate eye-band occlusion in [0.0, 1.0] from model probability + dark-band heuristic."""
  prob = float(np.clip(sunglasses_prob, 0.0, 1.0))
  if central_patch is None or central_patch.shape[0] < LOWER_START_ROW + 8:
    return prob

  # Compare raw luminance of the eye band (rows 6..24, cols 8..56) vs nose/cheek/mouth band
  eye_band = central_patch[6:24, 8:56].astype(np.float32)
  lower_band = central_patch[30:56, 8:56].astype(np.float32)
  lower_mean = max(float(np.mean(lower_band)), 1.0)
  eye_mean = float(np.mean(eye_band))

  # Dark sunglasses sharply reduce eye-band brightness relative to lower face
  # and create a high fraction of very dark pixels across both eye sockets.
  dark_ratio = (lower_mean - eye_mean) / lower_mean
  dark_frac = float(np.mean(eye_band < (0.48 * lower_mean)))
  heuristic = 0.0
  if dark_ratio > 0.25 and dark_frac > 0.30:
    heuristic = float(np.clip((dark_ratio - 0.20) * 1.6 + (dark_frac - 0.25) * 0.9, 0.0, 1.0))

  return float(np.clip(max(prob, heuristic), 0.0, 1.0))


def estimate_lower_occlusion(central_patch: np.ndarray) -> float:
  """Estimate nose/mouth-band occlusion in [0.0, 1.0] (mask, scarf, face covering).

  Uses raw (non-normalized) lower-band edge energy so a mostly flat covering
  reads as occluded, while a normal nose/mouth/lip structure reads as clear.
  """
  if central_patch is None or central_patch.ndim < 2 or central_patch.shape[0] < PATCH_SIZE - 4:
    return 0.0
  lower = central_patch[LOWER_START_ROW + 2:, 8:56].astype(np.float32)
  if lower.size < 16:
    return 0.0
  gx = sobel(lower, 1, 0)
  gy = sobel(lower, 0, 1)
  mag = np.sqrt(gx * gx + gy * gy)
  edge_frac = float(np.mean(mag > LOWER_BAND_EDGE_MAG))
  if edge_frac >= LOWER_BAND_CLEAR_EDGE_FRAC:
    return 0.0
  if edge_frac <= LOWER_BAND_FLAT_EDGE_FRAC:
    return 1.0
  span = LOWER_BAND_CLEAR_EDGE_FRAC - LOWER_BAND_FLAT_EDGE_FRAC
  return float(np.clip((LOWER_BAND_CLEAR_EDGE_FRAC - edge_frac) / span, 0.0, 1.0))


def is_dual_occluded(eye_occlusion: float, lower_occlusion: float) -> bool:
  """True when BOTH the eye band and the nose/mouth band are covered."""
  return (
    float(eye_occlusion) >= EYE_BAND_OCCLUDED_MIN
    and float(lower_occlusion) >= LOWER_BAND_OCCLUDED_MIN
  )


def _band_descriptor(norm_band: np.ndarray, grid_cols: int = 4, grid_rows: int = 2) -> np.ndarray:
  """Compute an L2-normalized local gradient + structural descriptor for one face band."""
  h, w = norm_band.shape
  gx = sobel(norm_band, 1, 0)
  gy = sobel(norm_band, 0, 1)
  mag = np.sqrt(gx * gx + gy * gy + 1e-8)
  # Unsigned orientation in [0, pi) -> 8 bins
  ang = np.mod(np.arctan2(gy, gx), np.pi)
  bin_idx = np.clip((ang / np.pi * 8.0).astype(np.int32), 0, 7)

  feats: list[np.ndarray] = []

  # 1. Local 8-bin oriented gradient histograms over (grid_rows x grid_cols) cells
  cell_h = max(1, h // grid_rows)
  cell_w = max(1, w // grid_cols)
  for r in range(grid_rows):
    r0 = r * cell_h
    r1 = h if r == grid_rows - 1 else (r + 1) * cell_h
    for c in range(grid_cols):
      c0 = c * cell_w
      c1 = w if c == grid_cols - 1 else (c + 1) * cell_w
      b_cell = bin_idx[r0:r1, c0:c1].ravel()
      m_cell = mag[r0:r1, c0:c1].ravel()
      hist = np.bincount(b_cell, weights=m_cell, minlength=8).astype(np.float32)
      hist -= float(np.mean(hist))
      hn = float(np.linalg.norm(hist))
      if hn > 1e-6:
        hist /= hn
      feats.append(hist)

  # 2. Downsampled illumination-normalized intensity structure (captures nose/mouth/brow shapes)
  small = resize(norm_band, (8, 4)).ravel().astype(np.float32)
  small -= float(np.mean(small))
  sn = float(np.linalg.norm(small))
  if sn > 1e-6:
    small /= sn
  feats.append(small * 1.35)

  # 3. Downsampled edge-magnitude structure (geometry of eyes/nose/mouth contours)
  small_mag = resize(mag, (8, 4)).ravel().astype(np.float32)
  small_mag -= float(np.mean(small_mag))
  mn = float(np.linalg.norm(small_mag))
  if mn > 1e-6:
    small_mag /= mn
  feats.append(small_mag * 0.90)

  vec = np.concatenate(feats).astype(np.float32)
  norm = float(np.linalg.norm(vec))
  if norm > 1e-6:
    vec /= norm
  return vec


def extract_face_reading(
  gray: np.ndarray,
  face_bbox: tuple[int, int, int, int],
  sunglasses_prob: float = 0.0,
  now: float = 0.0,
) -> FaceDescriptor | UnusableFace | None:
  """Extract a central-face reading from a grayscale cabin camera frame.

  Returns a FaceDescriptor when the face is usable, an UnusableFace when the
  eyes AND the nose/mouth are both covered (sunglasses + mask/scarf) so the
  reading must not be matched or stored, or None if the crop failed.
  """
  central = crop_central_face(gray, face_bbox, out_size=PATCH_SIZE)
  if central is None:
    return None

  eye_occ = estimate_eye_occlusion(central, sunglasses_prob=sunglasses_prob)
  lower_occ = estimate_lower_occlusion(central)
  if is_dual_occluded(eye_occ, lower_occ):
    return UnusableFace(reason="dual_occluded", eye_occlusion=eye_occ, lower_occlusion=lower_occ)

  # Normalize upper and lower bands independently so sunglasses in the eye band
  # never distort nose/mouth illumination statistics or bleed across the boundary.
  upper_band = _normalize_illumination(central[:UPPER_END_ROW, :])
  lower_band = _normalize_illumination(central[LOWER_START_ROW:, :])

  upper_vec = _band_descriptor(upper_band, grid_cols=4, grid_rows=2)
  lower_vec = _band_descriptor(lower_band, grid_cols=4, grid_rows=3)

  return FaceDescriptor(
    upper=tuple(float(x) for x in upper_vec),
    lower=tuple(float(x) for x in lower_vec),
    eye_occlusion=eye_occ,
    captured_at=float(now),
  )


def extract_descriptor(
  gray: np.ndarray,
  face_bbox: tuple[int, int, int, int],
  sunglasses_prob: float = 0.0,
  now: float = 0.0,
) -> FaceDescriptor | None:
  """Extract a central-face FaceDescriptor, or None if unusable/dual-occluded."""
  reading = extract_face_reading(gray, face_bbox, sunglasses_prob=sunglasses_prob, now=now)
  return reading if isinstance(reading, FaceDescriptor) else None


def adaptive_band_weights(eye_occlusion: float) -> tuple[float, float]:
  """Return (upper_weight, lower_weight) given eye occlusion in [0.0, 1.0].

  Clear eyes -> balanced (0.45 upper, 0.55 lower).
  Sunglasses / eye occlusion -> down-weights upper band to 0.08 and relies
  primarily on lower face (nose, philtrum, mouth) at 0.92.
  """
  occ = float(np.clip(eye_occlusion, 0.0, 1.0))
  if occ <= 0.25:
    return (CLEAR_UPPER_WEIGHT, CLEAR_LOWER_WEIGHT)
  if occ >= 0.55:
    return (OCCLUDED_UPPER_WEIGHT, OCCLUDED_LOWER_WEIGHT)
  t = (occ - 0.25) / (0.55 - 0.25)
  w_u = CLEAR_UPPER_WEIGHT + t * (OCCLUDED_UPPER_WEIGHT - CLEAR_UPPER_WEIGHT)
  w_l = 1.0 - w_u
  return (w_u, w_l)


def _cosine(a: tuple[float, ...], b: tuple[float, ...]) -> float:
  if len(a) != len(b) or not a:
    return 0.0
  va = np.asarray(a, dtype=np.float32)
  vb = np.asarray(b, dtype=np.float32)
  na = float(np.linalg.norm(va))
  nb = float(np.linalg.norm(vb))
  if na < 1e-6 or nb < 1e-6:
    return 0.0
  return float(np.dot(va, vb) / (na * nb))


def compare_descriptors(a: FaceDescriptor, b: FaceDescriptor) -> float:
  """Compute adaptive similarity score in [-1.0, 1.0] between two FaceDescriptors."""
  occ = max(float(a.eye_occlusion), float(b.eye_occlusion))
  w_u, w_l = adaptive_band_weights(occ)
  sim_u = _cosine(a.upper, b.upper)
  sim_l = _cosine(a.lower, b.lower)
  return float(w_u * sim_u + w_l * sim_l)
