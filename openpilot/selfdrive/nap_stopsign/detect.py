"""Red-octagon stop sign finder for the on-demand stop check (stopverifyd).

No model and no weights: a colour mask, a shape test and a place test on the
road camera's half-res planes, run only while the planner has a stop-verify
request up (a few seconds per stop). Pure numpy, no cereal, no Params.

1. Colour. Red paint (not a lamp): V - 128 >= RED_MIN_V, U - 128 <= RED_MAX_U
   and V >= RED_HUE_K * -(U - 128), which leaves orange cones / barrels out.
   A washed-out frame has its chroma scaled up first (chroma_gain).
   Only the image band where a sign 1..4.5 m above the road, in our path or
   off to the right, 6..MAX_DIST_M ahead, can project is read.
2. Shape. A blob of 2x2 cells, roughly square (ASPECT), whose row-filled area
   (letters filled in) covers an octagon-like share of its box (FILL) and
   whose four cut corners are mostly not red (rectangles: red car panels,
   WRONG WAY, red business signs). A DO NOT ENTER (white square behind a red
   circle with a solid white bar across the middle) fails the white-bar test.
   A YIELD (triangle) fails the fill test. guard() then drops lamps, glow,
   haze and the yellow STOP AHEAD diamond from the blob's surroundings.
3. Place. Distance from the size (a 30 in R1-1), then the sign centre's height
   above the road and its lateral offset from the planned path: 1..4.5 m up
   (brake lights and red cars sit lower), from LEFT_MAX_M left of the path to
   RIGHT_MAX_M right of it (signs for the cross road on the left don't count).
4. Time. StopSignTracker confirms after CONFIRM_HITS hits in the last
   CONFIRM_OF scans.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

RED_MIN_V = 22
RED_SHADOW_MIN_V = 7        # backlit/shadowed red paint: V-128 scales with Y (~0.15..0.22 * Y)
RED_SHADOW_V_PER_Y = 0.14
RED_MAX_U = 12
RED_HUE_K = 1.5
CHROMA_SPREAD_REF = 60.0    # U + V 1..99 percentile spread of a normal daytime frame
GAIN_MAX = 3.0
GAIN_MIN_Y = 45             # frame median luma below this (night) keeps unit gain
CELL = 2                    # half-res px per cell side
CELL_MIN_PX = 2             # red px of 4 to turn a cell on
MIN_SIDE_PX = 8             # half-res: 16 full-res px, a 30 in sign at about 125 m
MAX_SIDE_PX = 160
MAX_RED_CELLS = 6000        # a red wall / truck filling the view: give up on the frame
ASPECT = (0.72, 1.4)
FILL = (0.68, 0.94)         # octagon 0.83, circle 0.79, square 1.0, triangle 0.5
CORNER_RED_MAX = 0.35
WHITE_MIN_Y = 140
WHITE_MAX_C = 22
BAR_WHITE_MAX = 0.8         # DO NOT ENTER: the middle band is white nearly all the way across
RING_YELLOW_MAX = 0.3       # guard() thresholds
RING_V_MAX = 16
LAMP_BRIGHT = 0.01          # share of Y >= 200 px: lamps / LEDs; no face in the Dec or old clips had any ...
SUNLIT_RING_Y = 110         # ... except that a sunlit face (bright surround, strong red) can blow out its letters
SUNLIT_RED_V = 45
LIT_K = 0.9
DULL_K = 0.4                # red_v below this share of red_y is a dull red-brown (brick, unlit rail-crossing lamp head)
SHADOW_MAX_Y = 60.0         # backlit/shadowed sign face against a brighter surround
SHADOW_DULL_K = 0.14
EDGE_HOLE_MAX = 0.4         # non-red share of the top + bottom bands: a face is solid red there
LEGEND_MARGIN = 0.1         # middle-band non-red share must beat the top and bottom bands by this
SIGN_M = 0.76               # R1-1 30 in (36 in on multilane roads reads ~20 percent near)
HEIGHT_M = (1.0, 4.5)
LEFT_MAX_M = 2.5
RIGHT_MAX_M = 12.0
MIN_DIST_M = 6.0
MAX_DIST_M = 90.0
CONFIRM_HITS = 3
CONFIRM_OF = 4


@dataclass(frozen=True)
class Sign:
  x: float          # full-res px centre
  y: float
  side: float       # full-res px
  dist_m: float
  lateral_m: float  # + right of the path
  height_m: float   # centre above the road
  fill: float
  score: float      # 0..1 shape quality
  feat: dict | None = None
  why: str = ""     # debug: the guard that rejected it ("" accepted)


def chroma_gain(u: np.ndarray, v: np.ndarray, y: np.ndarray | None = None) -> float:
  """Scale for washed-out frames. Some drives (overcast, a camera running low saturation) put a
  stop sign's red at V - 128 of 10..15 where a normal frame reads 40..60. The frame's own chroma
  spread (1st..99th percentile of U and V, sampled every 8th px) sets the gain, 1..GAIN_MAX."""
  if y is not None and float(np.median(y[::8, ::8])) < GAIN_MIN_Y:
    return 1.0   # night: low chroma is the dark, not a washed-out camera; a gain would paint lamps red
  us = u[::8, ::8].astype(np.int16)
  vs = v[::8, ::8].astype(np.int16)
  spread = float(np.percentile(us, 99) - np.percentile(us, 1) + np.percentile(vs, 99) - np.percentile(vs, 1))
  return float(min(GAIN_MAX, max(1.0, CHROMA_SPREAD_REF / max(spread, 1.0))))


def signed(u: np.ndarray, v: np.ndarray, gain: float = 1.0) -> tuple[np.ndarray, np.ndarray]:
  uu = u.astype(np.int16) - 128
  vv = v.astype(np.int16) - 128
  if gain != 1.0:
    uu = (uu * gain).astype(np.int16)
    vv = (vv * gain).astype(np.int16)
  return uu, vv


def red_mask(y, uu, vv) -> np.ndarray:
  """Red paint on signed (minus 128, gain applied) chroma.

  In limited-range YUV, V - 128 scales with luma Y, so a backlit/shadowed daytime sign
  against a bright sky (where global chroma_gain stays near 1) can read V - 128 of 7..12
  at Y ~ 50. Use a luma-proportional V floor below RED_MIN_V for shadowed pixels."""
  v_min = np.minimum(RED_MIN_V, np.maximum(RED_SHADOW_MIN_V, (y.astype(np.int16) * int(RED_SHADOW_V_PER_Y * 100)) // 100))
  return (vv >= v_min) & (uu <= RED_MAX_U) & (vv * 2 >= RED_HUE_K * 2 * (-uu)) & (y >= 25)


def _cells(mask: np.ndarray) -> np.ndarray:
  h, w = mask.shape
  hc, wc = h // CELL, w // CELL
  return mask[:hc * CELL, :wc * CELL].reshape(hc, CELL, wc, CELL).sum(axis=(1, 3), dtype=np.int16)


def _boxes(on: np.ndarray) -> list[tuple[int, int, int, int]]:
  """Bounding boxes (r0, r1, c0, c1) of 8-connected cell components, by row-run merging."""
  h, _w = on.shape
  parent: list[int] = []

  def find(a):
    while parent[a] != a:
      parent[a] = parent[parent[a]]
      a = parent[a]
    return a

  runs = []      # (row, c0, c1, label)
  prev: list[tuple[int, int, int]] = []
  for r in range(h):
    row = on[r]
    if not row.any():
      prev = []
      continue
    d = np.diff(np.concatenate(([0], row.astype(np.int8), [0])))
    starts, ends = np.nonzero(d == 1)[0], np.nonzero(d == -1)[0]
    cur = []
    for s, e in zip(starts.tolist(), ends.tolist(), strict=True):
      lab = len(parent)
      parent.append(lab)
      for ps, pe, pl in prev:
        if ps <= e and pe >= s - 0:   # 8-connected: touching diagonally counts
          ra, rb = find(lab), find(pl)
          if ra != rb:
            parent[ra] = rb
      cur.append((s, e, lab))
      runs.append((r, s, e, lab))
    prev = cur
  boxes: dict[int, list[int]] = {}
  for r, s, e, lab in runs:
    k = find(lab)
    b = boxes.get(k)
    if b is None:
      boxes[k] = [r, r + 1, s, e]
    else:
      b[0], b[1], b[2], b[3] = min(b[0], r), max(b[1], r + 1), min(b[2], s), max(b[3], e)
  return [(b[0], b[1], b[2], b[3]) for b in boxes.values()]


def shape_score(sub: np.ndarray, y_sub: np.ndarray, u_sub: np.ndarray, v_sub: np.ndarray) -> tuple[float, float] | None:
  """(fill, score) when the red blob in sub (its own tight box) looks like a stop sign, else None.
  u_sub, v_sub: signed chroma (see signed())."""
  h, w = sub.shape
  if min(h, w) < MIN_SIDE_PX or max(h, w) > MAX_SIDE_PX:
    return None
  if not (ASPECT[0] <= w / h <= ASPECT[1]):
    return None
  rows = sub.any(axis=1)
  if rows.sum() < 0.9 * h:
    return None
  first = np.argmax(sub, axis=1)
  last = w - 1 - np.argmax(sub[:, ::-1], axis=1)
  cols = np.arange(w)
  filled = rows[:, None] & (cols[None, :] >= first[:, None]) & (cols[None, :] <= last[:, None])
  fill = float(filled.mean())
  if not (FILL[0] <= fill <= FILL[1]):
    return None
  # Cut corners: right triangles with legs k = 0.25 of the side.
  ky, kx = max(1, int(round(0.25 * h))), max(1, int(round(0.25 * w)))
  yy, xx = np.mgrid[0:h, 0:w]
  corner = ((yy / ky + xx / kx) < 1.0) | ((yy / ky + (w - 1 - xx) / kx) < 1.0) | \
           (((h - 1 - yy) / ky + xx / kx) < 1.0) | (((h - 1 - yy) / ky + (w - 1 - xx) / kx) < 1.0)
  if corner.any() and float(sub[corner].mean()) > CORNER_RED_MAX:
    return None
  # Body red share: the white legend is a minority of the face.
  inner = filled & ~corner
  red_share = float(sub[inner].mean()) if inner.any() else 0.0
  if red_share < 0.45:
    return None
  # DO NOT ENTER: a white bar through the middle 20 percent of rows over the middle 70 percent of columns.
  r0, r1 = int(0.42 * h), max(int(0.42 * h) + 1, int(round(0.58 * h)))
  c0, c1 = int(0.15 * w), max(int(0.15 * w) + 1, int(round(0.85 * w)))
  yb = y_sub[r0:r1, c0:c1].astype(np.int16)
  ub = u_sub[r0:r1, c0:c1]
  vb = v_sub[r0:r1, c0:c1]
  white = (yb >= WHITE_MIN_Y) & (np.abs(ub) <= WHITE_MAX_C) & (np.abs(vb) <= WHITE_MAX_C)
  white_cols = float(white.mean(axis=0).__ge__(0.6).mean()) if white.size else 0.0
  if white_cols > BAR_WHITE_MAX:
    return None
  octo = 1.0 - min(1.0, abs(fill - 0.83) / 0.12)
  score = max(0.0, min(1.0, 0.5 * octo + 0.5 * (1.0 - float(sub[corner].mean()) / CORNER_RED_MAX if corner.any() else 0.5)))
  return fill, score


def features(mask, ys, us_, vs_, ty0, ty1, tx0, tx1) -> dict:
  """Context around a shape-passing blob: lamp glow, surround colour, haze."""
  h, w = ty1 - ty0, tx1 - tx0
  sub = mask[ty0:ty1, tx0:tx1]
  Y = ys[ty0:ty1, tx0:tx1].astype(np.int16)
  V = vs_[ty0:ty1, tx0:tx1]
  ry = Y[sub]
  rv = V[sub]
  g = max(2, int(round(0.3 * max(h, w))))
  R0, R1 = max(0, ty0 - g), min(mask.shape[0], ty1 + g)
  C0, C1 = max(0, tx0 - g), min(mask.shape[1], tx1 + g)
  ring = np.ones((R1 - R0, C1 - C0), bool)
  ring[ty0 - R0:ty1 - R0, tx0 - C0:tx1 - C0] = False
  rY = ys[R0:R1, C0:C1].astype(np.int16)[ring]
  rU = us_[R0:R1, C0:C1][ring]
  rV = vs_[R0:R1, C0:C1][ring]
  rM = mask[R0:R1, C0:C1][ring]
  yellow = (rU <= -25) & (rV >= -5) & (rY >= 70)
  # Legend band: STOP's letters leave a non-red band across the middle; above and below it the face is solid red.
  inner = np.zeros_like(sub)
  inner[:, int(0.15 * w):max(int(0.15 * w) + 1, int(0.85 * w))] = True

  def holes(a, b):
    rows = slice(int(a * h), max(int(a * h) + 1, int(b * h)))
    m = inner[rows]
    return float(1.0 - sub[rows][m].mean()) if m.any() else 0.0
  return {
    "hole_top": holes(0.12, 0.32), "hole_mid": holes(0.36, 0.64), "hole_bot": holes(0.68, 0.88),
    "red_y": float(np.median(ry)), "red_v": float(np.median(rv)), "red_y90": float(np.percentile(ry, 90)),
    "bright": float((Y >= 200).mean()), "ring_red": float(rM.mean()) if rM.size else 0.0,
    "ring_yellow": float(yellow.mean()) if yellow.size else 0.0,
    "ring_y": float(np.median(rY)) if rY.size else 0.0, "hole": float(1.0 - sub.mean()),
    "ring_v": float(np.median(rV)) if rV.size else 0.0,
  }


def guard(f: dict) -> str:
  """Why a shape-passing blob is not a stop sign face ("" when it may be one).

  Tuned on the Dec 1-2 drives (tools/nap/stop_sign_replay.py --debug):
  - a yellow surround is the W3-1 STOP AHEAD diamond, not the stop itself;
  - a reddish surround is glow or haze (a lamp's bloom at night, sunrise sky,
    tail-light smear): a painted face has a neutral surround;
  - blown-out pixels mean a lamp or LED, unless the face is sunlit (bright surround, strong red);
  - red chroma that outruns its luma is emitted light (tail / brake lamp);
  - red chroma far below its luma is a dull red-brown (brick, rail lamp head);
  - no white legend band across the middle (STOP), with the face solid red above
    and below it, is a red panel / truck / brick / lit night object. This also
    drops some frames of LED-ringed stop signs whose legend reads dark.
  """
  if f["ring_yellow"] > RING_YELLOW_MAX:
    return "yellow_surround"
  if f["ring_v"] >= RING_V_MAX:
    return "red_surround"
  if f["bright"] > LAMP_BRIGHT and not (f["ring_y"] >= SUNLIT_RING_Y and f["red_v"] >= SUNLIT_RED_V):
    return "lamp_glow"
  if f["red_v"] > LIT_K * f["red_y"]:
    return "lit"
  dull_k = SHADOW_DULL_K if (f["red_y"] <= SHADOW_MAX_Y and f["ring_y"] >= f["red_y"]) else DULL_K
  if f["red_v"] < dull_k * f["red_y"]:
    return "dull"
  if f["hole_mid"] < max(f["hole_top"], f["hole_bot"]) + LEGEND_MARGIN or f["hole_top"] + f["hole_bot"] > EDGE_HOLE_MAX:
    return "no_legend"
  return ""


def place(cx: float, cy: float, side_px: float, cam, view: np.ndarray, path) -> tuple[float, float, float] | None:
  """(distance, lateral from the path, height above the road) of a sign centre, or None."""
  d = cam.focal * SIGN_M / max(1.0, side_px)
  if not (MIN_DIST_M <= d <= MAX_DIST_M):
    return None
  ray = view.T @ np.array([(cx - cam.cx) / cam.focal, (cy - cam.cy) / cam.focal, 1.0])
  if ray[0] <= 0.1:
    return None
  p = ray * (d / float(np.linalg.norm(ray)))
  fwd = float(p[0])
  y_path, z_road = path.at(fwd)
  return fwd, float(p[1]) - y_path, z_road - float(p[2])


BAND_DISTS = (12.0, 16.0, 22.0, 32.0, 45.0, MAX_DIST_M)
BAND_HEIGHT_M = (HEIGHT_M[0], 3.6)


def band(cam, view: np.ndarray, path) -> tuple[int, int, int, int] | None:
  """Full-res (row0, row1, col0, col1) where a sign in the allowed place can project."""
  from openpilot.selfdrive.nap_stopverify import pathregion as PR
  us, vs = [], []
  for d in BAND_DISTS:
    y_p, z_p = path.at(d)
    for lat in (-LEFT_MAX_M, RIGHT_MAX_M):
      for hgt in BAND_HEIGHT_M:
        px = PR.project(cam, view, (d, y_p + lat, z_p - hgt))
        if px is not None:
          us.append(px[0])
          vs.append(px[1])
  if not us:
    return None
  pad = cam.focal * SIGN_M / 18.0 / 2.0
  r0 = int(max(0, min(vs) - pad))
  r1 = int(min(cam.height, max(vs) + pad))
  c0 = int(max(0, min(us) - pad))
  c1 = int(min(cam.width, max(us) + pad))
  if r1 - r0 < 16 or c1 - c0 < 16:
    return None
  return r0, r1, c0, c1


def find_stop_signs(y_half: np.ndarray, u: np.ndarray, v: np.ndarray, cam, view: np.ndarray, path,
                    debug: bool = False) -> list[Sign]:
  """Stop signs in our path or on the right, nearest first. Planes share the half-res grid."""
  b = band(cam, view, path)
  if b is None:
    return []
  r0, r1, c0, c1 = (x // (2 * CELL) * CELL for x in b)
  r1 = min(r1 + CELL, y_half.shape[0])
  c1 = min(c1 + CELL, y_half.shape[1])
  gain = chroma_gain(u, v, y_half)
  ys = y_half[r0:r1, c0:c1]
  us_, vs_ = signed(u[r0:r1, c0:c1], v[r0:r1, c0:c1], gain)
  mask = red_mask(ys, us_, vs_)
  on = _cells(mask) >= CELL_MIN_PX
  if int(on.sum()) > MAX_RED_CELLS or not on.any():
    return []
  out = []
  for br0, br1, bc0, bc1 in _boxes(on):
    if (br1 - br0) * CELL < MIN_SIDE_PX or (bc1 - bc0) * CELL < MIN_SIDE_PX:
      continue
    py0, py1, px0, px1 = br0 * CELL, br1 * CELL, bc0 * CELL, bc1 * CELL
    sub = mask[py0:py1, px0:px1]
    sy, sx = np.nonzero(sub)
    if len(sy) < 20:
      continue
    ty0, ty1, tx0, tx1 = py0 + sy.min(), py0 + sy.max() + 1, px0 + sx.min(), px0 + sx.max() + 1
    got = shape_score(mask[ty0:ty1, tx0:tx1], ys[ty0:ty1, tx0:tx1], us_[ty0:ty1, tx0:tx1], vs_[ty0:ty1, tx0:tx1])
    if got is None:
      continue
    fill, score = got
    feat = features(mask, ys, us_, vs_, ty0, ty1, tx0, tx1)
    why = guard(feat)
    if why and not debug:
      continue
    side = float(max(ty1 - ty0, tx1 - tx0)) * 2.0
    cx = (c0 + (tx0 + tx1) / 2.0) * 2.0
    cy = (r0 + (ty0 + ty1) / 2.0) * 2.0
    pl = place(cx, cy, side, cam, view, path)
    if pl is None:
      continue
    d, lat, hgt = pl
    if not (HEIGHT_M[0] <= hgt <= HEIGHT_M[1]) or not (-LEFT_MAX_M <= lat <= RIGHT_MAX_M):
      continue
    out.append(Sign(cx, cy, side, d, lat, hgt, fill, score, feat if debug else None, why))
  out.sort(key=lambda s: s.dist_m)
  return out


class StopSignTracker:
  """Confirms a sign seen in CONFIRM_HITS of the last CONFIRM_OF scans. reset() per request."""

  def __init__(self):
    self.reset()

  def reset(self) -> None:
    self.hist: list[Sign | None] = []
    self.confirmed = False

  def update(self, signs: list[Sign]) -> tuple[bool, float, float]:
    """(confirmed, distance m or -1, confidence 0..1) after this scan."""
    self.hist = (self.hist + [signs[0] if signs else None])[-CONFIRM_OF:]
    hits = [s for s in self.hist if s is not None]
    if len(hits) >= CONFIRM_HITS:
      self.confirmed = True
    if not hits:
      return self.confirmed, -1.0, 0.0
    last = hits[-1]
    conf = min(1.0, len(hits) / CONFIRM_OF) * (0.5 + 0.5 * last.score)
    return self.confirmed, float(last.dist_m) if math.isfinite(last.dist_m) else -1.0, conf
