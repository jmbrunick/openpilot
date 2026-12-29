"""Flashing-red beacon detector (upper / lower flashing red = treat as a stop sign).

Input is a time series of per-frame lamp observations from the existing lamp
finder (stoplightd.detect.find_lamps): lit red lamps and whether any green or
yellow lamp is lit. Pure Python, no cereal.

Why per lamp: on an overhead beacon with an upper and a lower red head the two
heads alternate, so SOME red is lit almost all the time. Each single head,
however, goes red -> dark -> red. Lamps are tracked by image position (nearest
match, with the track's own motion carried forward) and each track records
whether it was lit in every scanned frame.

A track is a flashing red when, inside the recent window:
  * it shows lit -> dark -> lit (Justin's rule), i.e. at least two lit runs
    separated by a dark run;
  * every dark run lasted at least MIN_OFF_S: a solid red the finder loses for
    a frame or two makes only short gaps;
  * the blink rhythm is steady: the lit-to-lit period is inside
    PERIOD_MIN_S..PERIOD_MAX_S (about 35-85 flashes per minute; beacons run
    50-60) and successive periods agree within PERIOD_TOL;
  * no green or yellow lamp was seen in the window (a red that turns green, or
    a normal signal cycling, is not a beacon).
One off/on cycle (red, no red, red) is enough; a second cycle is recorded as
extra confirmation but not required.
"""
from __future__ import annotations

import itertools
import math
from dataclasses import dataclass, field

WINDOW_S = 8.0            # history kept per track
MIN_OFF_S = 0.25          # a dark run shorter than this is a dropout, not a blink
MIN_ON_S = 0.12           # a lit run shorter than this is noise
PERIOD_MIN_S = 0.70       # ~85 flashes / min
PERIOD_MAX_S = 1.70       # ~35 flashes / min
PERIOD_TOL = 0.35         # successive periods must agree within this fraction
HOLD_S = 6.0              # confirmed flashing stays latched this long after the last confirming frame
MAX_MISSED_S = 2.5        # drop a track unseen (even dark) this long
MATCH_FRAC = 0.014        # match radius as a fraction of frame width (full-res px)
MATCH_MIN_PX = 6.0


@dataclass
class LampObs:
  x: float
  y: float
  size: float = 0.0


@dataclass
class _Track:
  x: float
  y: float
  vx: float = 0.0
  vy: float = 0.0
  last_t: float = 0.0
  last_lit_t: float = -1e9
  hist: list = field(default_factory=list)   # (t, lit)
  flashing_t: float = -1e9
  cycles: int = 0
  period: float = 0.0
  size: float = 0.0
  lit_x: float = 0.0
  lit_y: float = 0.0


def _denoise(hist):
  """Bridge dropouts: a dark gap shorter than MIN_OFF_S between lit samples is not a blink,
  and a lit blip shorter than MIN_ON_S inside a dark stretch is noise."""
  h = [list(x) for x in hist]
  for want, min_s in ((False, MIN_OFF_S), (True, MIN_ON_S)):
    k = 0
    while k < len(h):
      if h[k][1] == want:
        j = k
        while j < len(h) and h[j][1] == want:
          j += 1
        if 0 < k and j < len(h):
          dur = h[j][0] - h[k][0]
          if dur < min_s:
            for q in range(k, j):
              h[q][1] = not want
        k = j
      else:
        k += 1
  return [(a, b) for a, b in h]


def _runs(hist):
  """Collapse (t, lit) samples into runs [(lit, t_start, t_end)]."""
  runs = []
  for t, lit in hist:
    if runs and runs[-1][0] == lit:
      runs[-1][2] = t
    else:
      runs.append([lit, t, t])
  return runs


class FlashingRedDetector:
  def __init__(self, frame_width: float = 1928.0):
    self.frame_width = float(frame_width)
    self.tracks: list[_Track] = []
    self.other_color_t = -1e9     # last time a green or yellow lamp was seen
    self.confirmed = False
    self.confirmed_t = -1e9
    self.cycles = 0
    self.period = 0.0
    self.last_x = -1.0
    self.last_y = -1.0
    self.last_size = 0.0
    self.frames = 0

  def reset(self) -> None:
    self.tracks.clear()
    self.confirmed = False
    self.cycles = 0

  def _radius(self) -> float:
    return max(MATCH_MIN_PX, MATCH_FRAC * self.frame_width)

  def update(self, t: float, reds, other_color: bool = False, dt_hint: float = 0.05) -> bool:
    """One scanned frame. reds: iterable of LampObs (lit red lamps). Returns confirmed."""
    self.frames += 1
    if other_color:
      self.other_color_t = t
    reds = [r if isinstance(r, LampObs) else LampObs(float(r[0]), float(r[1])) for r in reds]
    rad = self._radius()
    unmatched = list(range(len(reds)))
    matched_tracks = set()
    # Predict and match greedily by distance.
    pairs = []
    for ti, tr in enumerate(self.tracks):
      dt = max(0.0, t - tr.last_t)
      px, py = tr.x + tr.vx * dt, tr.y + tr.vy * dt
      for ri in range(len(reds)):
        d = math.hypot(reds[ri].x - px, reds[ri].y - py)
        if d <= rad:
          pairs.append((d, ti, ri))
    pairs.sort()
    for _, ti, ri in pairs:
      if ti in matched_tracks or ri not in unmatched:
        continue
      tr = self.tracks[ti]
      dt = t - tr.last_t
      if dt > 1e-3:
        nvx, nvy = (reds[ri].x - tr.x) / dt, (reds[ri].y - tr.y) / dt
        tr.vx, tr.vy = 0.5 * tr.vx + 0.5 * nvx, 0.5 * tr.vy + 0.5 * nvy
      tr.x, tr.y, tr.last_t, tr.last_lit_t = reds[ri].x, reds[ri].y, t, t
      tr.lit_x, tr.lit_y, tr.size = reds[ri].x, reds[ri].y, reds[ri].size
      tr.hist.append((t, True))
      matched_tracks.add(ti)
      unmatched.remove(ri)
    for ti, tr in enumerate(self.tracks):
      if ti not in matched_tracks:
        dt = max(0.0, t - tr.last_t)
        tr.x += tr.vx * dt
        tr.y += tr.vy * dt
        tr.last_t = t
        tr.hist.append((t, False))
    for ri in unmatched:
      tr = _Track(reds[ri].x, reds[ri].y, last_t=t, last_lit_t=t,
                  size=reds[ri].size, lit_x=reds[ri].x, lit_y=reds[ri].y)
      tr.hist.append((t, True))
      self.tracks.append(tr)

    # Forget tracks that have been dark for longer than the window.
    self.tracks = [tr for tr in self.tracks if t - tr.last_lit_t <= MAX_MISSED_S + WINDOW_S / 2.0]
    for tr in self.tracks:
      tr.hist = [(ts, lit) for ts, lit in tr.hist if t - ts <= WINDOW_S]
      self._judge(tr, t)

    live = [tr for tr in self.tracks if t - tr.flashing_t <= HOLD_S]
    if live and t - self.other_color_t > WINDOW_S:
      best = max(live, key=lambda tr: tr.flashing_t)
      self.confirmed = True
      self.confirmed_t = max(tr.flashing_t for tr in live)
      self.cycles = max(tr.cycles for tr in live)
      self.period = best.period
      self.last_x, self.last_y = best.x, best.y
      self.last_size = best.size
      self.lit_x, self.lit_y = best.lit_x, best.lit_y
    elif self.confirmed and (t - self.confirmed_t > HOLD_S or t - self.other_color_t <= WINDOW_S):
      self.confirmed = False
    return self.confirmed

  def _judge(self, tr: _Track, t: float) -> None:
    hist = _denoise(tr.hist)
    runs = _runs(hist)
    # Drop leading/trailing partial runs' effect by measuring durations between run starts.
    # Lit runs that are complete (followed by a dark run) and long enough.
    lit_starts = []
    offs = []
    for k, (lit, t0, t1) in enumerate(runs):
      if lit:
        complete = k + 1 < len(runs)
        dur = (runs[k + 1][1] - t0) if complete else (t1 - t0)
        if dur >= MIN_ON_S or not complete:
          lit_starts.append(t0)
      else:
        if k + 1 < len(runs):  # complete dark run
          offs.append(runs[k + 1][1] - t0)
        else:
          offs.append(None)  # ongoing dark run
    if len(lit_starts) < 2:
      return
    complete_offs = [o for o in offs if o is not None]
    if not complete_offs or min(complete_offs) < MIN_OFF_S:
      return
    periods = [b - a for a, b in itertools.pairwise(lit_starts)]
    good = [p for p in periods if PERIOD_MIN_S <= p <= PERIOD_MAX_S]
    if len(good) != len(periods):
      return
    for a, b in itertools.pairwise(periods):
      if abs(a - b) > PERIOD_TOL * max(a, b):
        return
    if t - self.other_color_t <= WINDOW_S:
      return
    tr.flashing_t = t
    tr.cycles = len(periods)
    tr.period = sum(periods) / len(periods)


class FlashingYellowDetector(FlashingRedDetector):
  """Same per-lamp on / off / on beacon logic as red; a flashing yellow is ignored."""

  def _judge(self, tr: _Track, t: float) -> None:
    runs = _runs(_denoise(tr.hist))
    if runs and t - runs[-1][1] > PERIOD_MAX_S:
      # Stayed on (or off) longer than any beacon phase: no longer a flashing yellow.
      tr.flashing_t = -1e9
      tr.hist = [(ts, lit) for ts, lit in tr.hist if ts >= runs[-1][1]]
      return
    # Do not keep refreshing the verdict from an old blink after the lamp stopped changing.
    super()._judge(tr, t)

  def update(self, t: float, reds, other_color: bool = False, dt_hint: float = 0.05) -> bool:
    super().update(t, reds, other_color, dt_hint)
    # Only lamps that are still blinking count. Dark phases of a beacon are at most ~1.7 s.
    active = []
    for tr in self.tracks:
      runs = _runs(_denoise(tr.hist))
      if tr.flashing_t == t and runs and t - runs[-1][1] <= PERIOD_MAX_S:
        active.append(tr)
    self.confirmed = bool(active)
    if active:
      best = max(active, key=lambda tr: tr.flashing_t)
      self.last_x, self.last_y = best.x, best.y
    return self.confirmed
