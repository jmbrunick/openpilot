"""NAP speed-sign digit reader (shadow / log-only, default off).

A small CRNN+CTC model reads the two digits on the top YOLO hit of a sharp read and is compared
with the YOLO class mph. It never changes the HUD plate, the prompt, or a confirm on its own:
it only adds fields to the logs and to the open prompt so the tiered auto-confirm (PR #445) can
later require digit agreement.

speedsignd calls, and nothing else:
  rd.set_enabled(bool)                    from the existing ~1 s param poll (NAPSignDigitReader)
  rd.read_top(nv12_or_y, signs)           inside process_frame, on the raw YOLO hits of a read
  rd.take_last()                          same worker thread, right after the read -> diag["digit"]
  rd.on_prompt(proposal, tid)             when a burst raises a prompt

Fields (same names everywhere: detection JSONL, prompts.jsonl row, Proposal attributes):
  digit_mph    int | None   2-digit posted limit read by the CRNN (10..85 step 5), else None
  digit_conf   float        CTC greedy path probability (0..1)
  digit_agree  bool | None  True: digit read valid, conf >= DIGIT_TAU and equal to the YOLO mph.
                            False: valid + confident and different. None: no confident valid read.
  fusion       str          agree | veto | abstain | off | no_model
  digit_ms     float        reader wall time for this read (also on the `speedsignd timing` line)

Weights: /data/media/0/nap/digit_crnn.onnx (override NAP_DIGIT_ONNX). Like speed_sign.onnx it is
not stored in git (ev-alpha adds no LFS objects). Missing file / onnxruntime -> fusion=no_model,
digit_mph None, never raises. CPU, onnxruntime, one thread, runs on the speedsignd reader thread
(SCHED_IDLE / nice 19, core 2) so the existing 1 Hz pacing, 25% duty budget and skip-on-overrun
already include its time.

Offline gate (leak-free, cleaned labels 2026-12-13): day agree@0.5 = 0 wrong frames on held-out
test+hold+val; night agree@0.5 ~5% wrong; school plates are not rejected by the digit reader,
so the school-panel check must stay.
"""
from __future__ import annotations

import json
import os
import time

import numpy as np

PARAM = "NAPSignDigitReader"
ONNX_FILENAME = "digit_crnn.onnx"
ONNX_ENV = "NAP_DIGIT_ONNX"
PROMPTS_LOG = "/data/media/0/nap/speedsign_feedback/prompts.jsonl"   # same file as PR #445
LOG_MAX_BYTES = 8 * 1024 * 1024
IH, IW = 64, 48
MARGIN = 0.08
VOCAB = "0123456789"
BLANK = 10
POSTED = frozenset(range(10, 90, 5))   # 2-digit posted limits; a lone 5 is a dropped digit
DIGIT_TAU = 0.5
FIELDS = ("digit_mph", "digit_conf", "digit_agree", "fusion")
TRACK_KEEP = 32


def default_onnx_path() -> str:
  override = os.environ.get(ONNX_ENV)
  if override:
    return override
  base = "/data/media/0/nap" if os.path.isdir("/data/media/0") else os.path.join(os.path.expanduser("~"), ".comma", "media", "0", "nap")
  return os.path.join(base, ONNX_FILENAME)


def crop_plate(gray: np.ndarray, box) -> np.ndarray | None:
  """Box (x, y, w, h) in `gray` pixels -> IH x IW uint8, 8% margin, border replicate (training crop)."""
  if gray is None or getattr(gray, "ndim", 0) != 2 or gray.size == 0:
    return None
  x, y, w, h = (float(v) for v in box)
  if w < 2 or h < 2:
    return None
  x0, y0 = x - MARGIN * w, y - MARGIN * h
  sx, sy = (w * (1 + 2 * MARGIN)) / IW, (h * (1 + 2 * MARGIN)) / IH
  try:
    import cv2
  except ImportError:
    # Pure-NumPy bilinear fallback when cv2 is absent (e.g. minimal CI test venv).
    h_in, w_in = gray.shape
    xs = np.clip(np.arange(IW, dtype=np.float32) * sx + (x0 + 0.5 * sx - 0.5), 0.0, w_in - 1.0)
    ys = np.clip(np.arange(IH, dtype=np.float32) * sy + (y0 + 0.5 * sy - 0.5), 0.0, h_in - 1.0)
    x0i = np.floor(xs).astype(np.intp)
    y0i = np.floor(ys).astype(np.intp)
    x1i = np.minimum(x0i + 1, w_in - 1)
    y1i = np.minimum(y0i + 1, h_in - 1)
    wx = (xs - x0i)[None, :]
    wy = (ys - y0i)[:, None]
    g = gray.astype(np.float32)
    out = (g[y0i[:, None], x0i[None, :]] * (1.0 - wx) * (1.0 - wy)
           + g[y0i[:, None], x1i[None, :]] * wx * (1.0 - wy)
           + g[y1i[:, None], x0i[None, :]] * (1.0 - wx) * wy
           + g[y1i[:, None], x1i[None, :]] * wx * wy)
    return np.rint(out).clip(0, 255).astype(np.uint8)
  m = np.array([[sx, 0, x0 + 0.5 * sx - 0.5], [0, sy, y0 + 0.5 * sy - 0.5]], np.float32)
  interp = cv2.INTER_AREA if sx > 1 else cv2.INTER_LINEAR
  return cv2.warpAffine(np.ascontiguousarray(gray), m, (IW, IH), flags=interp | cv2.WARP_INVERSE_MAP,
                        borderMode=cv2.BORDER_REPLICATE)


def preprocess(crop: np.ndarray) -> np.ndarray:
  f = crop.astype(np.float32)
  f = (f - f.mean()) / (f.std() + 8.0)
  return f[None, None]


def log_softmax(x: np.ndarray) -> np.ndarray:
  x = np.asarray(x, np.float64)
  m = x.max(-1, keepdims=True)
  return x - m - np.log(np.exp(x - m).sum(-1, keepdims=True))


def ctc_decode(logits: np.ndarray) -> tuple[str, float]:
  """T x 11 logits -> (digits, conf). Greedy CTC; conf = product of per-step max probability."""
  lp = log_softmax(np.asarray(logits).reshape(-1, len(VOCAB) + 1))
  k = lp.argmax(1)
  out, prev = [], -1
  for c in k:
    if c != BLANK and c != prev:
      out.append(VOCAB[c])
    prev = c
  return "".join(out), float(np.exp(lp.max(1).sum()))


def valid_limit(s: str) -> int | None:
  if len(s) != 2 or not s.isdigit():
    return None
  v = int(s)
  return v if v in POSTED and v % 5 == 0 else None


def fuse(yolo_mph, digit_mph, digit_conf: float, tau: float = DIGIT_TAU) -> tuple[bool | None, str]:
  """agree@tau: accept only when the confident valid digit read equals the YOLO mph."""
  if digit_mph is None or float(digit_conf) < tau or not yolo_mph:
    return None, "abstain"
  return (True, "agree") if int(digit_mph) == int(yolo_mph) else (False, "veto")


def empty_fields(fusion: str) -> dict:
  return {"digit_mph": None, "digit_conf": 0.0, "digit_agree": None, "fusion": fusion, "digit_ms": 0.0}


class DigitReader:
  def __init__(self, path: str | None = None, log_path: str | None = None) -> None:
    self.path = path or default_onnx_path()
    self.log_path = log_path or PROMPTS_LOG
    self.enabled = False
    self.session = None
    self._inp = ""
    self.error = ""
    self._tried_load = False
    self._last: dict | None = None
    self.tracks: dict = {}

  @property
  def ok(self) -> bool:
    return self.session is not None

  def set_enabled(self, on: bool) -> None:
    self.enabled = bool(on)
    if self.enabled and self.session is None and not self._tried_load:
      self.load()

  def load(self) -> bool:
    self._tried_load = True
    if not self.path or not os.path.isfile(self.path):
      self.error = "missing"
      return False
    try:
      import onnxruntime as ort
      so = ort.SessionOptions()
      so.intra_op_num_threads = 1
      so.inter_op_num_threads = 1
      sess = ort.InferenceSession(self.path, so, providers=["CPUExecutionProvider"])
      self.session, self._inp, self.error = sess, sess.get_inputs()[0].name, ""
      return True
    except Exception as e:
      self.session = None
      self.error = f"{type(e).__name__}: {e}"[:120]
      return False

  def read_box(self, gray, box) -> tuple[int | None, float, str]:
    crop = crop_plate(gray, box)
    if crop is None or self.session is None:
      return None, 0.0, ""
    logits = np.asarray(self.session.run(None, {self._inp: preprocess(crop)})[0])[0]
    s, conf = ctc_decode(logits)
    return valid_limit(s), conf, s

  def read_top(self, frame, signs) -> dict | None:
    """Read the top YOLO hit. `frame` is the read's Nv12DetectCrop (bbox in frame coords) or a gray
    array (bbox in its own pixels). Returns the fields, or None when disabled. Never raises."""
    if not self.enabled:
      self._last = None
      return None
    hits = [s for s in (signs or []) if int(getattr(s, "mph", 0) or 0) > 0]
    if not hits:
      self._last = None
      return None
    if self.session is None:
      self._last = empty_fields("no_model")
      return self._last
    t0 = time.monotonic()
    try:
      top = max(hits, key=lambda s: float(s.conf))
      gray = getattr(frame, "y", frame)
      x, y, w, h = (float(v) for v in top.bbox)
      crop_xy = getattr(frame, "crop", None)
      if crop_xy is not None:
        x -= float(crop_xy[0])
        y -= float(crop_xy[1])
      mph, conf, _raw = self.read_box(gray, (x, y, w, h))
      agree, fusion = fuse(int(top.mph), mph, conf)
      out = {"digit_mph": mph, "digit_conf": round(float(conf), 3), "digit_agree": agree, "fusion": fusion,
             "digit_ms": round((time.monotonic() - t0) * 1000.0, 1)}
    except Exception as e:
      self.error = f"{type(e).__name__}: {e}"[:120]
      out = empty_fields("abstain")
    self._last = out
    return out

  def take_last(self) -> dict | None:
    out, self._last = self._last, None
    return out

  # ---- per-track summary for the prompt (PR #445 coordination)
  def on_read(self, tid, fields: dict | None) -> None:
    if tid is None or not fields:
      return
    self.tracks.setdefault(tid, []).append(dict(fields))
    if len(self.tracks) > TRACK_KEEP:
      self.tracks.pop(next(iter(self.tracks)))

  def prompt_fields(self, tid, mph: int) -> dict:
    """Summary of this track's digit reads for the prompted mph."""
    reads = self.tracks.get(tid) or []
    if not self.enabled:
      return {**{k: v for k, v in empty_fields("off").items() if k in FIELDS}, "digit_reads": 0}
    if not reads:
      return {**{k: v for k, v in empty_fields("no_model" if self.session is None else "abstain").items() if k in FIELDS},
              "digit_reads": 0}
    agree = [r for r in reads if r.get("digit_mph") == int(mph) and float(r.get("digit_conf") or 0) >= DIGIT_TAU]
    veto = [r for r in reads if r.get("digit_agree") is False]
    best = max(agree or reads, key=lambda r: float(r.get("digit_conf") or 0.0))
    if agree and not veto:
      a, f = True, "agree"
    elif veto and not agree:
      a, f = False, "veto"
    else:
      a, f = None, "abstain" if not veto else "conflict"
    return {"digit_mph": best.get("digit_mph"), "digit_conf": float(best.get("digit_conf") or 0.0),
            "digit_agree": a, "fusion": f, "digit_reads": len(agree)}

  def on_prompt(self, proposal, tid) -> dict | None:
    """Attach the digit fields to the open Proposal (attributes) and log one prompts.jsonl row.
    Shadow only: the proposal's mph / conf / confirm path are untouched."""
    if proposal is None or not self.enabled:
      return None
    f = self.prompt_fields(tid, int(proposal.mph))
    for k, v in f.items():
      try:
        setattr(proposal, k, v)
      except Exception:
        pass
    row = {"t": round(time.time(), 1), "kind": "digit_shadow", "seq": int(proposal.seq),  # noqa: TID251  wall-clock row
           "mph": int(proposal.mph), "conf": round(float(proposal.conf), 4), **f}
    self._log(row)
    return f

  def _log(self, row: dict) -> None:
    try:
      os.makedirs(os.path.dirname(self.log_path), exist_ok=True)
      if os.path.exists(self.log_path) and os.path.getsize(self.log_path) > LOG_MAX_BYTES:
        return
      with open(self.log_path, "a") as fh:
        fh.write(json.dumps(row, separators=(",", ":")) + "\n")
    except OSError:
      pass


def jsonl_fields(fields: dict | None) -> dict:
  """The four detection-JSONL keys (no digit_ms: timing goes on the `speedsignd timing` line)."""
  if not fields:
    return {}
  return {k: fields.get(k) for k in FIELDS}
