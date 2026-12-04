"""Path region and head picking for the on-demand stop verification.

Ported from nap-dev's redlightpathd/pathregion.py (the only piece of that
experiment this needs; its map gate, 1 Hz daemon and message are not brought
over). One change: path_from_lists extends the model trajectory straight past
its end (see there), because the 10 s trajectory stops short of the signal
whenever the car is slowing. Pure numpy, no cereal, no Params.

modelV2.position is the planned path in the calibrated device frame:
x forward, y right, z down, metres from the camera. A signal head hangs about
HEAD_HEIGHT_M above the road. For a lit red lamp at pixel (u, v) the camera
ray is intersected with the horizontal plane that height above the road
under the path. That gives a distance ahead and a lateral position. The lamp
is "in our path" when that lateral position is within the lane half width of
the planned path at that distance:

  half width = LANE_HALF_M + min(SLACK_MAX_M, SLACK_PER_M * distance)

A head over the lane next to ours sits about one lane width (3.5 m) from the
path and falls outside. The slack covers the head height spread (4.3 to
6.9 m moves a far lamp's distance by about 20 percent) and model path error.
The same region is also published as pixel boxes (path_region_boxes) so a
drive can be checked against the camera frame.

pick_head finds dead ahead heads on a mast arm over our lane. lights.py widens
the reach for pole mounted corner heads.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

HEAD_HEIGHT_M = 5.3         # lens centre above the road, typical 4.6 to 6.4 m
LANE_HALF_M = 1.9           # half a 3.7 m lane plus a little
SLACK_PER_M = 0.012
SLACK_MAX_M = 1.0
MIN_DIST_M = 12.0           # closer than this the head is above the frame
MAX_DIST_M = 160.0
LENS_M = 0.30               # 12 in lens; 8 in lenses read ~35 percent far
SIZE_RATIO_OK = (0.5, 2.0)  # estimate from height over estimate from size
REGION_STEP_M = 4.0
# Pixel camera: width -> (height, focal px). 3X / four road camera.
CAMERAS = {1928: (1208, 2648.0), 1344: (760, 1141.5)}


@dataclass(frozen=True)
class Camera:
  width: int
  height: int
  focal: float

  @property
  def cx(self) -> float:
    return self.width / 2.0

  @property
  def cy(self) -> float:
    return self.height / 2.0


def camera_for_width(width: int) -> Camera | None:
  if width in CAMERAS:
    h, f = CAMERAS[width]
    return Camera(width, h, f)
  # Same optics scaled to another size of the 1928 sensor.
  if 300 <= width <= 4000:
    s = width / 1928.0
    return Camera(width, int(round(1208 * s)), 2648.0 * s)
  return None


def view_from_calib(roll: float, pitch: float, yaw: float) -> np.ndarray:
  """3x3 rotation, calibrated device frame (x fwd, y right, z down) to camera view frame."""
  from openpilot.common.transformations.camera import get_view_frame_from_calib_frame
  return np.asarray(get_view_frame_from_calib_frame(roll, pitch, yaw, 0.0))[:, :3]


@dataclass(frozen=True)
class Path:
  x: np.ndarray   # increasing distance ahead, m
  y: np.ndarray   # lateral, m, + right
  z: np.ndarray   # down, m

  def at(self, d: float) -> tuple[float, float]:
    """(lateral, z) of the path at distance d, clamped to the ends."""
    return float(np.interp(d, self.x, self.y)), float(np.interp(d, self.x, self.z))


def path_from_lists(x, y, z, cam_height: float = 1.22) -> Path | None:
  """A usable path or None.

  modelV2.position is a 10 s trajectory, not a road shape: slowing for a stop it
  ends near the stop point, stopped it is a few cm long. The signal stands past
  that end, so the path is cut at its first non-increasing point and extended
  straight along its last heading to MAX_DIST_M. Too short to give a heading
  (under 5 m, e.g. stopped) means straight ahead.
  """
  try:
    xl, yl = list(x), list(y)
    zl = list(z) if z is not None else []
    xs = np.asarray(xl, dtype=np.float64)
    ys = np.asarray(yl, dtype=np.float64)
    zs = np.asarray(zl, dtype=np.float64) if len(zl) == len(xl) else np.full(len(xl), cam_height)
  except (TypeError, ValueError):
    return None
  if xs.ndim != 1 or len(xs) < 4 or len(ys) != len(xs):
    return None
  ok = np.isfinite(xs) & np.isfinite(ys) & np.isfinite(zs)
  if not ok.all():
    return None
  # A model z of 0 means "no height output"; keep it sane.
  zs = np.where(np.abs(zs) < 0.3, cam_height, zs)
  bad = np.nonzero(np.diff(xs) <= 0.0)[0]
  n = int(bad[0]) + 1 if len(bad) else len(xs)
  xs, ys, zs = xs[:n], ys[:n], zs[:n]
  if n < 2 or xs[-1] < 5.0:
    return straight_path(cam_height)
  return extend_path(xs, ys, zs)


def straight_path(cam_height: float = 1.22) -> Path:
  xs = np.linspace(0.0, MAX_DIST_M, 41)
  return Path(xs, np.zeros_like(xs), np.full_like(xs, cam_height))


def extend_path(xs, ys, zs) -> Path:
  """Continue the path straight along its last ~5 m heading out to MAX_DIST_M."""
  if xs[-1] >= MAX_DIST_M:
    return Path(xs, ys, zs)
  k = int(np.searchsorted(xs, xs[-1] - 5.0))
  k = min(k, len(xs) - 2)
  slope = float((ys[-1] - ys[k]) / max(1e-3, xs[-1] - xs[k]))
  ext = np.arange(xs[-1] + REGION_STEP_M, MAX_DIST_M + REGION_STEP_M, REGION_STEP_M)
  return Path(np.concatenate([xs, ext]), np.concatenate([ys, ys[-1] + slope * (ext - xs[-1])]),
              np.concatenate([zs, np.full(len(ext), zs[-1])]))


def project(cam: Camera, view: np.ndarray, p_calib) -> tuple[float, float] | None:
  """Pixel of a calib-frame point, or None when behind the camera."""
  v = view @ np.asarray(p_calib, dtype=np.float64)
  if v[2] <= 0.5:
    return None
  return cam.cx + cam.focal * v[0] / v[2], cam.cy + cam.focal * v[1] / v[2]


def path_region_boxes(path: Path, cam: Camera, view: np.ndarray, head_height_m: float = HEAD_HEIGHT_M,
                      step_m: float = REGION_STEP_M) -> list[tuple[float, float, float, float, float]]:
  """(distance m, u centre, v centre, half width px, half height px) along the path."""
  out = []
  d = MIN_DIST_M
  top = min(MAX_DIST_M, float(path.x[-1]))
  while d <= top:
    y, z = path.at(d)
    got = project(cam, view, (d, y, z - head_height_m))
    if got is not None:
      u, v = got
      half_m = LANE_HALF_M + min(SLACK_MAX_M, SLACK_PER_M * d)
      out.append((d, u, v, cam.focal * half_m / d, cam.focal * 1.3 / d))
    d += step_m
  return out


def region_columns(boxes, margin_px: float = 40.0) -> tuple[float, float] | None:
  """Pixel column span that covers the path region, or None for an empty one."""
  if not boxes:
    return None
  lo = min(b[1] - b[3] for b in boxes) - margin_px
  hi = max(b[1] + b[3] for b in boxes) + margin_px
  return lo, hi


@dataclass(frozen=True)
class Hit:
  lamp: object
  dist_m: float        # estimate from the lamp height over the horizon
  path_m: float        # path distance the lamp matched at (same value, kept for the log)
  lateral_m: float     # lamp lateral minus path lateral, + right
  half_m: float        # region half width at that distance
  size_dist_m: float   # estimate from the lamp size
  size_ratio: float    # dist_m / size_dist_m
  score: float         # 0 centre of the path .. 1 edge of the region


def locate_lamp(lamp, path: Path, cam: Camera, view: np.ndarray,
                head_height_m: float = HEAD_HEIGHT_M) -> Hit | None:
  """Where a lamp sits relative to the path, or None when it is not a head ahead of us."""
  try:
    ray = view.T @ np.array([(lamp.x - cam.cx) / cam.focal, (lamp.y - cam.cy) / cam.focal, 1.0])
  except Exception:
    return None
  a, b, c = float(ray[0]), float(ray[1]), float(ray[2])
  # Above the horizon only: calib z is down, so a lamp above sees c < 0.
  if c >= -1e-3 or a <= 0.0:
    return None
  # The plane under the lamp head: z = road z - head height. Road z depends on
  # distance, so iterate twice from the camera height.
  z_road = float(path.z[0])
  t = (z_road - head_height_m) / c
  for _ in range(2):
    d = t * a
    _, z_road = path.at(d)
    t = (z_road - head_height_m) / c
  d, y = t * a, t * b
  if not (MIN_DIST_M <= d <= min(MAX_DIST_M, float(path.x[-1]))):
    return None
  y_path, _ = path.at(d)
  half = LANE_HALF_M + min(SLACK_MAX_M, SLACK_PER_M * d)
  lat = y - y_path
  size = max(1.0, float(lamp.size))
  d_size = cam.focal * LENS_M / size
  return Hit(lamp, d, d, lat, half, d_size, d / d_size, min(1.0, abs(lat) / half))


def in_path(hit: Hit | None) -> bool:
  return hit is not None and abs(hit.lateral_m) <= hit.half_m


def pick_head(lamps, path: Path, cam: Camera, view: np.ndarray, head_height_m: float = HEAD_HEIGHT_M):
  """(picked Hit or None, number of heads inside the region).

  Among the reds in our path region the pick is the one closest to the path
  centre; the nearer one wins a tie. A lamp that is not above the horizon,
  or sits outside the region (adjacent or turn lane head), is ignored.
  """
  found = []
  for lamp in lamps:
    hit = locate_lamp(lamp, path, cam, view, head_height_m)
    if in_path(hit):
      found.append(hit)
  if not found:
    return None, 0
  found.sort(key=lambda h: (round(h.score, 2), h.dist_m))
  return found[0], len(found)


def confidence(hit: Hit, streak: int) -> float:
  """0..1 heuristic, not a probability. Lamp quality, path centring, size agreement, persistence."""
  lamp = hit.lamp
  chroma = max(0.0, min(1.0, (float(getattr(lamp, "chroma", 0.0)) - 48.0) / 50.0))
  peak = float(getattr(lamp, "peak", -1))
  bright = 0.5 if peak < 0 else max(0.0, min(1.0, (peak - 100.0) / 100.0))
  core = 1.0 if getattr(lamp, "core", 0) > 0 else 0.0
  lo, hi = SIZE_RATIO_OK
  size_ok = 1.0 if lo <= hit.size_ratio <= hi else 0.0
  base = 0.25 * chroma + 0.15 * bright + 0.10 * core + 0.25 * (1.0 - hit.score) + 0.25 * size_ok
  persist = 0.6 if streak <= 1 else (0.85 if streak == 2 else 1.0)
  out = base * persist
  return round(max(0.0, min(1.0, out)), 3) if math.isfinite(out) else 0.0
