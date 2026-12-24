"""Capped local log of speed-limit signs the camera did not confirm.

Default off (`NAPSignMissedLog` = "0"). While off, nothing is encoded and
nothing is written. While on, speedsignd keeps a single in-memory candidate:
the strongest proposer box at or above PROPOSER_CONF that has not been
confirmed by a camera read, inside a 12 s window. One padded full-resolution
crop is held (encoded JPEG, not a frame buffer).

When liveMapDataNAP's posted limit changes (both sides > 0 and different) and
no camera read was confirmed in that same window, the crop is written under
`/data/media/0/nap/missed_signs/` with one JSONL row. The directory is capped
at MAX_CROPS files and MAX_BYTES, evicting the oldest JPEGs before the write.
A map change writes at most one crop; the candidate is then dropped.

Writes are skipped while engaged during a disk stall, the same guard as the
speed-sign JSONL. Encoding and the directory walk happen on the speedsignd
poll thread, never inside the proposer / reader, and only after a real map
change. modeld is not subscribed to and is not waited on.
"""
from __future__ import annotations

import json
import math
import os
from dataclasses import dataclass

import numpy as np

PARAM_KEY = "NAPSignMissedLog"
DIRNAME = "missed_signs"
JSONL_NAME = "missed_signs.jsonl"
WINDOW_S = 12.0
PAD_FRAC = 0.50
JPEG_QUALITY = 85
MAX_CROPS = 80
MAX_BYTES = 8 * 1024 * 1024
# liveMapDataNAP.speedLimit is m/s. Same factor mapd uses for posted mph.
MPH_TO_MS = 0.44704

RECORD_KEYS = (
  "t", "lat", "lon", "bearing", "old_map_mph", "new_map_mph",
  "proposer_score", "bbox", "luma", "v_ego", "crop_file",
)


def missed_signs_dir() -> str:
  override = os.environ.get("NAP_SIGN_MISSED_DIR")
  if override:
    return override
  from openpilot.selfdrive.speedsignd.paths import nap_data_dir
  return os.path.join(nap_data_dir(), DIRNAME)


def posted_mph(md) -> int:
  """Posted mph from a liveMapDataNAP message. 0 when missing or not valid."""
  if md is None:
    return 0
  try:
    if not bool(getattr(md, "speedLimitValid", False)):
      return 0
    ms = float(getattr(md, "speedLimit", 0.0) or 0.0)
  except (TypeError, ValueError):
    return 0
  if not math.isfinite(ms) or ms <= 0.0:
    return 0
  return int(round(ms / MPH_TO_MS))


def padded_rect(box, frame_w: int, frame_h: int, pad_frac: float = PAD_FRAC):
  """Even-aligned frame rect, padded by `pad_frac` of the box's long side."""
  try:
    x, y, w, h = (float(v) for v in box[:4])
  except (TypeError, ValueError):
    return None
  if w < 2.0 or h < 2.0 or frame_w < 2 or frame_h < 2:
    return None
  pad = max(w, h) * float(pad_frac)
  x0 = max(0.0, x - pad)
  y0 = max(0.0, y - pad)
  x1 = min(float(frame_w), x + w + pad)
  y1 = min(float(frame_h), y + h + pad)
  xi = int(math.floor(x0))
  yi = int(math.floor(y0))
  xi -= xi % 2
  yi -= yi % 2
  x2 = int(math.ceil(x1))
  y2 = int(math.ceil(y1))
  if x2 % 2:
    x2 += 1
  if y2 % 2:
    y2 += 1
  fw = int(frame_w) - int(frame_w) % 2
  fh = int(frame_h) - int(frame_h) % 2
  x2 = min(fw, max(xi + 2, x2))
  y2 = min(fh, max(yi + 2, y2))
  ww = x2 - xi
  hh = y2 - yi
  ww -= ww % 2
  hh -= hh % 2
  if ww < 2 or hh < 2:
    return None
  return xi, yi, ww, hh


def _clamp_even(rect, bounds):
  """Intersection of two even rects, still even and inside `bounds`."""
  x, y, w, h = rect
  bx, by, bw, bh = (int(v) for v in bounds)
  x0 = max(int(x), bx)
  y0 = max(int(y), by)
  x1 = min(int(x) + int(w), bx + bw)
  y1 = min(int(y) + int(h), by + bh)
  if x0 % 2:
    x0 += 1
  if y0 % 2:
    y0 += 1
  if x1 % 2:
    x1 -= 1
  if y1 % 2:
    y1 -= 1
  if x1 - x0 < 2 or y1 - y0 < 2:
    return None
  return x0, y0, x1 - x0, y1 - y0


def crop_rgb(bank, box, pad_frac: float = PAD_FRAC):
  """(rgb uint8 HxWx3, luma mean) from a full-res NV12 bank, or (None, 0).

  The bank is a native-resolution copy of the scanned strip, not the
  downscaled proposer input. The rect is the proposer box padded ~50%.
  """
  from openpilot.selfdrive.speedsignd.nv12 import _rgb_from_resized_nv12, subcrop_nv12
  if bank is None:
    return None, 0.0
  rect = padded_rect(box, int(bank.frame_w), int(bank.frame_h), pad_frac)
  if rect is None:
    return None, 0.0
  rect = _clamp_even(rect, bank.crop)
  if rect is None:
    return None, 0.0
  sub = subcrop_nv12(bank, rect)
  if sub is None or sub.y is None or sub.y.size == 0:
    return None, 0.0
  luma = float(sub.y.mean())
  rgb = _rgb_from_resized_nv12(sub.y, sub.uv)
  return rgb, luma


def snapshot_weak(bank, props, *, keep_score, t_mono: float, t_wall: float,
                  lat, lon, bearing, gps_ok: bool, v_ego, min_score: float | None = None):
  """Best proposer box at/above PROPOSER_CONF, or None.

  `keep_score` is the candidate already held. A weaker box returns None so
  the caller does not copy a crop it will throw away. No disk I/O.
  """
  if min_score is None:
    from openpilot.selfdrive.speedsignd.two_stage import PROPOSER_CONF
    min_score = PROPOSER_CONF
  if bank is None or not props:
    return None
  best = max(props, key=lambda p: float(p[4]))
  score = float(best[4])
  if score < float(min_score):
    return None
  if keep_score is not None and score <= float(keep_score):
    return None
  rgb, luma = crop_rgb(bank, best[:4])
  if rgb is None:
    return None
  return {
    "t_mono": float(t_mono),
    "t": float(t_wall),
    "score": score,
    "bbox": [float(best[0]), float(best[1]), float(best[2]), float(best[3])],
    "luma": luma,
    "rgb": rgb,
    "lat": None if not gps_ok or lat is None else float(lat),
    "lon": None if not gps_ok or lon is None else float(lon),
    "bearing": None if not gps_ok or bearing is None else float(bearing),
    "v_ego": None if v_ego is None else float(v_ego),
  }


def encode_jpeg(rgb: np.ndarray, quality: int = JPEG_QUALITY) -> bytes | None:
  """RGB uint8 -> JPEG bytes. None when cv2 is missing or the encode fails."""
  try:
    import cv2
    ok, enc = cv2.imencode(".jpg", np.ascontiguousarray(rgb[:, :, ::-1]), [int(cv2.IMWRITE_JPEG_QUALITY), int(quality)])
    if not ok:
      return None
    return bytes(enc)
  except Exception:
    return None


def _list_files(directory: str) -> list[tuple[float, str, int]]:
  out: list[tuple[float, str, int]] = []
  try:
    with os.scandir(directory) as it:
      for ent in it:
        if not ent.is_file(follow_symlinks=False):
          continue
        try:
          st = ent.stat()
        except OSError:
          continue
        out.append((float(st.st_mtime), ent.path, int(st.st_size)))
  except FileNotFoundError:
    return []
  return out


def _trim_jsonl(path: str, budget: int) -> None:
  """Keep the newest lines that fit in `budget` bytes."""
  try:
    with open(path, encoding="utf-8") as f:
      lines = f.readlines()
  except OSError:
    return
  while lines and sum(len(line.encode("utf-8")) for line in lines) > budget:
    lines.pop(0)
  tmp = path + ".tmp"
  with open(tmp, "w", encoding="utf-8") as f:
    f.writelines(lines)
  os.replace(tmp, path)


def evict_for_incoming(directory: str, incoming: int, *, max_crops: int = MAX_CROPS,
                       max_bytes: int = MAX_BYTES) -> bool:
  """Make room for `incoming` bytes without passing the crop or byte cap.

  Oldest `*.jpg` files go first. If the JSONL alone still would not fit, its
  oldest lines are dropped. Returns False when `incoming` itself is over the
  byte cap (nothing is deleted in that case).
  """
  if incoming < 0 or incoming > max_bytes:
    return False
  os.makedirs(directory, exist_ok=True)
  guard = 0
  while guard < 10000:
    guard += 1
    files = _list_files(directory)
    for _m, path, _s in files:
      if path.endswith(".tmp"):
        try:
          os.remove(path)
        except OSError:
          pass
    files = _list_files(directory)
    jpgs = sorted((m, p, s) for m, p, s in files if p.endswith(".jpg"))
    total = sum(s for _m, _p, s in files)
    if len(jpgs) < max_crops and total + incoming <= max_bytes:
      return True
    if jpgs:
      try:
        os.remove(jpgs[0][1])
      except OSError:
        return False
      continue
    jsonls = [p for _m, p, _s in files if p.endswith(".jsonl")]
    if not jsonls:
      return total + incoming <= max_bytes
    _trim_jsonl(jsonls[0], max(0, max_bytes - incoming))
    files = _list_files(directory)
    total = sum(s for _m, _p, s in files)
    return total + incoming <= max_bytes
  return False


@dataclass
class _Cand:
  t_mono: float
  t_wall: float
  score: float
  bbox: tuple
  luma: float
  jpg: bytes
  lat: float | None
  lon: float | None
  bearing: float | None
  v_ego: float | None


class MissedLogger:
  """One rolling weak candidate, and the capped on-disk ring."""

  def __init__(self, root: str | None = None, *, enabled: bool = False,
               window_s: float = WINDOW_S, max_crops: int = MAX_CROPS,
               max_bytes: int = MAX_BYTES, min_score: float | None = None):
    self.root = root
    self.enabled = bool(enabled)
    self.window_s = float(window_s)
    self.max_crops = int(max_crops)
    self.max_bytes = int(max_bytes)
    if min_score is None:
      from openpilot.selfdrive.speedsignd.two_stage import PROPOSER_CONF
      min_score = PROPOSER_CONF
    self.min_score = float(min_score)
    self._cand: _Cand | None = None
    self._confirmed_t: float | None = None
    self._map_mph: int | None = None
    self._seq = 0

  def set_enabled(self, on: bool) -> None:
    self.enabled = bool(on)
    if not self.enabled:
      self._cand = None

  def keep_score(self, now: float) -> float | None:
    """Score of the live candidate, or None when there is nothing to beat."""
    if not self.enabled:
      return None
    self._drop_expired(now)
    if self._cand is None:
      return None
    return float(self._cand.score)

  def consider(self, snap: dict | None, *, now: float) -> None:
    """Keep `snap` when it is the strongest fresh weak candidate. No disk I/O."""
    if not self.enabled or not snap:
      return
    try:
      score = float(snap["score"])
      t_mono = float(snap.get("t_mono", now))
    except (KeyError, TypeError, ValueError):
      return
    if score < self.min_score or float(now) - t_mono > self.window_s:
      return
    self._drop_expired(now)
    if self._cand is not None and score <= self._cand.score:
      return
    rgb = snap.get("rgb")
    if rgb is None:
      return
    jpg = encode_jpeg(rgb, JPEG_QUALITY)
    if not jpg:
      return
    bbox = snap.get("bbox") or (0, 0, 0, 0)
    self._cand = _Cand(
      t_mono=t_mono,
      t_wall=float(snap.get("t", t_mono)),
      score=score,
      bbox=tuple(float(v) for v in bbox),
      luma=float(snap.get("luma") or 0.0),
      jpg=jpg,
      lat=snap.get("lat"),
      lon=snap.get("lon"),
      bearing=snap.get("bearing"),
      v_ego=snap.get("v_ego"),
    )

  def note_confirmed(self, now: float) -> None:
    """A camera read just confirmed an mph. That is not a missed sign."""
    self._confirmed_t = float(now)
    self._cand = None

  def observe_mph(self, mph: int, now: float, *, controlling: bool = False,
                  disk_stalled: bool = False) -> bool:
    """Apply one posted-limit sample. True when a crop was written.

    Invalid / non-positive samples do not move the baseline, so a one-message
    gap cannot invent a change or swallow the next real one. The first
    positive sample only sets the baseline.
    """
    try:
      mph = int(mph)
    except (TypeError, ValueError):
      return False
    if mph <= 0:
      return False
    prev = self._map_mph
    if prev is None:
      self._map_mph = mph
      return False
    if mph == prev:
      return False
    # Consumed either way: a stalled or disabled change must not retry at 20 Hz.
    self._map_mph = mph
    if not self.enabled or (bool(controlling) and bool(disk_stalled)):
      return False
    if self._recently_confirmed(now) or not self._candidate_fresh(now):
      return False
    old = int(prev)
    try:
      wrote = self._emit(old, mph)
    except Exception:
      return False
    if wrote:
      self._cand = None
    return wrote

  def _dir(self) -> str:
    if self.root:
      return self.root
    return missed_signs_dir()

  def _drop_expired(self, now: float) -> None:
    if self._cand is not None and float(now) - self._cand.t_mono > self.window_s:
      self._cand = None

  def _candidate_fresh(self, now: float) -> bool:
    self._drop_expired(now)
    return self._cand is not None

  def _recently_confirmed(self, now: float) -> bool:
    if self._confirmed_t is None:
      return False
    return float(now) - float(self._confirmed_t) <= self.window_s

  def _emit(self, old_mph: int, new_mph: int) -> bool:
    cand = self._cand
    if cand is None or old_mph <= 0 or new_mph <= 0 or old_mph == new_mph:
      return False
    self._seq += 1
    name = f"missed_{int(round(float(cand.t_wall) * 1000.0))}_{self._seq:04d}.jpg"
    row = {
      "t": cand.t_wall,
      "lat": cand.lat,
      "lon": cand.lon,
      "bearing": cand.bearing,
      "old_map_mph": int(old_mph),
      "new_map_mph": int(new_mph),
      "proposer_score": cand.score,
      "bbox": [cand.bbox[0], cand.bbox[1], cand.bbox[2], cand.bbox[3]],
      "luma": cand.luma,
      "v_ego": cand.v_ego,
      "crop_file": name,
    }
    line = json.dumps({k: row[k] for k in RECORD_KEYS}, separators=(",", ":"), ensure_ascii=True) + "\n"
    incoming = len(cand.jpg) + len(line.encode("utf-8"))
    directory = self._dir()
    if not evict_for_incoming(directory, incoming, max_crops=self.max_crops, max_bytes=self.max_bytes):
      return False
    dest = os.path.join(directory, name)
    tmp = dest + ".tmp"
    with open(tmp, "wb") as f:
      f.write(cand.jpg)
    os.replace(tmp, dest)
    with open(os.path.join(directory, JSONL_NAME), "a", encoding="utf-8") as f:
      f.write(line)
      f.flush()
    return True
