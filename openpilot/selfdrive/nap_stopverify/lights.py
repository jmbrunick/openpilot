"""Lit signal lamps in the planned path: red, yellow (amber) and green.

Red and green come from the stoplightd lamp finder and its lamp sanity
filter (calibrated on this car's road camera). Amber is new here: the red
mask deliberately rejects it (amber has a much lower U), so it gets its own
mask with the same cells / blobs / sanity rules:

  amber  V - 128 >= AMBER_MIN_V, 128 - U >= AMBER_MIN_U and
         AMBER_HUE_LO * (128 - U) <= V - 128 < RED_HUE_K * (128 - U)
         (between pure yellow, which has almost no V, and red)

Signal amber on an LED head is roughly RGB (255, 140..180, 0): V-128 about
+60..+85, U-128 about -75..-100. Yellow paint and warning signs sit at the
same hue, so an amber lamp must also be compact, have a blown-out core,
agree in size with its distance estimate and sit over the path at head
height. Pure numpy, no cereal.
"""
from __future__ import annotations

import dataclasses
import math

import numpy as np

from openpilot.selfdrive.nap_stopverify import pathregion as PR

RED = "red"
GREEN = "green"
YELLOW = "yellow"

AMBER_MIN_V = 35
AMBER_MIN_U = 40
AMBER_HUE_LO = 0.45
AMBER_MAX_ASPECT = 1.5
AMBER_MIN_CHROMA = 40.0     # mean |V-128| of the colored px (amber's V is lower than red's)
AMBER_MIN_PEAK = 120
AMBER_SIZE_RATIO = (0.5, 2.0)
ROW_MARGIN_PX = 40.0
ROI_MIN_DIST_M = 22.0       # nearer 5.5 m heads sit above the narrow camera's top edge
ROI_HEAD_HALF_H_M = 1.4
LATERAL_MAX_M = 7.0         # lane + a corner pole (measured: tools/nap/stop_verify_replay.py)


def amber_mask(y: np.ndarray, u: np.ndarray, v: np.ndarray) -> np.ndarray:
  """Amber lamp pixels on the half-res grid. u, v are signed (minus 128)."""
  from openpilot.selfdrive.stoplightd.detect import COLOR_MIN_Y, RED_HUE_K
  lit = y >= COLOR_MIN_Y
  nu = -u.astype(np.int16)
  return lit & (v >= AMBER_MIN_V) & (nu >= AMBER_MIN_U) & (v >= AMBER_HUE_LO * nu) & (v < RED_HUE_K * nu)


def find_ambers(y_half, u, v, roi_top: float, roi_bottom: float):
  """Amber lamp blobs (stoplightd Lamp records, color 'yellow') in the ROI rows."""
  from openpilot.selfdrive.stoplightd import detect as D
  rows = y_half.shape[0]
  r0 = max(0, int(rows * roi_top))
  r1 = min(rows, int(rows * roi_bottom))
  if r1 - r0 < D.CELL:
    return []
  yy = y_half[r0:r1]
  uu = u[r0:r1].astype(np.int16) - 128
  vv = v[r0:r1].astype(np.int16) - 128
  return D._blobs(YELLOW, amber_mask(yy, uu, vv), yy, vv, r0)


def amber_ok(lamp, scale: float, height: float) -> bool:
  """The red lamp sanity rules (size, height in frame, core) with amber's own chroma / peak / shape."""
  from openpilot.selfdrive.stoplightd.tracker import lamp_ok
  if lamp.chroma < AMBER_MIN_CHROMA or lamp.core <= 0:
    return False
  if 0 <= getattr(lamp, "peak", -1) < AMBER_MIN_PEAK:
    return False
  if max(lamp.w, lamp.h) / max(1.0, min(lamp.w, lamp.h)) > AMBER_MAX_ASPECT:
    return False
  # Size / position / height-in-frame checks are colour blind in lamp_ok; give it a red twin
  # with a passing chroma so only those run.
  twin = dataclasses.replace(lamp, color=RED, chroma=max(float(lamp.chroma), 120.0), peak=255)
  return bool(lamp_ok(twin, scale, height))


@dataclasses.dataclass(frozen=True)
class FrameLights:
  color: str            # RED / YELLOW / GREEN / "" (the head nearest our path; red > yellow > green on a tie)
  hit: object | None    # pathregion.Hit of that head
  n_red: int
  n_yellow: int
  n_green: int


def region_boxes(path: PR.Path, cam: PR.Camera, view, half_m: float):
  """pathregion.path_region_boxes with a wider lateral half width (corner-pole heads), trimmed to on-frame boxes."""
  out = []
  d = max(PR.MIN_DIST_M, ROI_MIN_DIST_M)
  top = min(PR.MAX_DIST_M, float(path.x[-1]))
  while d <= top:
    y, z = path.at(d)
    got = PR.project(cam, view, (d, y, z - PR.HEAD_HEIGHT_M))
    if got is not None:
      hw, vh = cam.focal * half_m / d, cam.focal * ROI_HEAD_HALF_H_M / d
      if got[1] + vh >= 0.0 and got[1] - vh < cam.height:
        out.append((d, got[0], got[1], hw, vh))
    d += PR.REGION_STEP_M
  return out


def pick(lamps, path, cam, view, lateral_max_m: float):
  """(nearest-to-path Hit within lateral_max_m, count) among lamps above the horizon ahead."""
  found = []
  for lamp in lamps:
    hit = PR.locate_lamp(lamp, path, cam, view)
    if hit is not None and abs(hit.lateral_m) <= max(hit.half_m, lateral_max_m):
      found.append(hit)
  if not found:
    return None, 0
  found.sort(key=lambda h: (round(abs(h.lateral_m), 1), h.dist_m))
  return found[0], len(found)


def scan(y_half, u, v, cam: PR.Camera, path: PR.Path, view, lateral_max_m: float | None = None) -> FrameLights:
  """Signal heads over / beside the planned path in one frame. Only the region's columns are read.

  A head counts when it sits above the horizon 12..160 m ahead within lateral_max_m of the planned path
  (default: the lane plus a corner pole; rural Minnesota signals are often pole mounted, not on a mast
  arm over the lane). The head nearest the path decides the colour.
  """
  from openpilot.selfdrive.stoplightd.detect import find_lamps
  from openpilot.selfdrive.stoplightd.tracker import REF_WIDTH, lamp_filter
  if lateral_max_m is None:
    lateral_max_m = LATERAL_MAX_M
  empty = FrameLights("", None, 0, 0, 0)
  boxes = region_boxes(path, cam, view, max(lateral_max_m, PR.LANE_HALF_M + PR.SLACK_MAX_M))
  cols = PR.region_columns(boxes)
  if cols is None:
    return empty
  rows_half = y_half.shape[0]
  full_h = rows_half * 2
  top = max(0.0, min(b[2] - b[4] for b in boxes) - ROW_MARGIN_PX)
  bottom = min(float(full_h), max(b[2] + b[4] for b in boxes) + ROW_MARGIN_PX)
  if bottom - top < 32.0:
    return empty
  width_half = y_half.shape[1]
  c0 = max(0, int(cols[0] / 2.0) // 4 * 4)
  c1 = min(width_half, int(math.ceil(cols[1] / 2.0 / 4.0)) * 4)
  if c1 - c0 < 16:
    return empty
  sub = (y_half[:, c0:c1], u[:, c0:c1], v[:, c0:c1])
  roi = {"roi_top": top / full_h, "roi_bottom": bottom / full_h}
  lamps = find_lamps(*sub, **roi) + find_ambers(*sub, **roi)
  shifted = [dataclasses.replace(lp, x=lp.x + c0 * 2.0) for lp in lamps]
  scale = cam.width / REF_WIDTH
  reds, greens = lamp_filter([lp for lp in shifted if lp.color in (RED, GREEN)], scale, float(full_h))
  ambers = [lp for lp in shifted if lp.color == YELLOW and amber_ok(lp, scale, float(full_h))]

  best = None
  counts = {}
  for rank, (color, group) in enumerate(((RED, reds), (YELLOW, ambers), (GREEN, greens))):
    hit, n = pick(group, path, cam, view, lateral_max_m)
    if hit is not None and color == YELLOW:
      lo, hi = AMBER_SIZE_RATIO
      if not (lo <= hit.size_ratio <= hi):
        hit, n = None, 0
    counts[color] = n
    if hit is not None:
      key = (round(abs(hit.lateral_m), 0), rank)
      if best is None or key < best[0]:
        best = (key, color, hit)
  if best is None:
    return FrameLights("", None, counts[RED], counts[YELLOW], counts[GREEN])
  return FrameLights(best[1], best[2], counts[RED], counts[YELLOW], counts[GREEN])
