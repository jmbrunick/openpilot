"""Replay the Dec 5 2026 route 0000004e qlog fixture through LaneCenterCorrect.

The fixture is open-loop (the real car had NO correction), so the plant is
approximated: the offset the module sees is the logged offset minus the
correction already applied, passed through a 3 s first-order lag (the model's
lane-keeping loop shifts its equilibrium by about dk / 2.4e-4 per metre).
Run:  python3 -m openpilot.selfdrive.nap.lane_center_correct.replay
"""
import gzip
import json
import os
import time

from openpilot.selfdrive.nap.lane_center_correct.correct import LaneCenterCorrect

FIXTURE = os.path.join(os.path.dirname(__file__), "tests", "data", "route4e_1810_1835.json.gz")
TRIM = -1.5e-4          # global trim was pegged at its cap the whole drive
PLANT_TAU_S = 3.0


def load():
  return json.load(gzip.open(FIXTURE, "rt"))["rows"]


def hms(t):
  return time.strftime("%H:%M:%S", time.localtime(t))


def run(rows, plant=True, enabled=True):
  """Returns list of (t, state, c_m, k, o_logged, o_seen)."""
  lc = LaneCenterCorrect()
  lc.enabled = enabled
  out = []
  lag_c = 0.0
  prev_t = None
  for t, off, width, prob, k, v, lat, pressed, blink, alc, _ly, _ry in rows:
    dt = 0.5 if prev_t is None else min(max(t - prev_t, 0.05), 1.0)
    prev_t = t
    seen = off - (lag_c if plant else 0.0)
    geom = (seen, width, prob)
    model_k = k + TRIM
    lane_change = bool(alc or blink)
    blocked = lane_change or bool(pressed)
    lc.update(geom, model_k, v, bool(lat), blocked, lane_change, dt)
    lag_c += (lc.c_m - lag_c) * min(dt / PLANT_TAU_S, 1.0)
    out.append((t, lc.state, lc.c_m, lc.k, off, seen))
  return out


def window(out, a, b):
  ts = [o for o in out if a <= hms(o[0]) <= b]
  return ts


def summarize(out, label, a, b):
  w = window(out, a, b)
  if not w:
    print(label, "no data")
    return None
  ks = [abs(o[3]) for o in w]
  cs = [abs(o[2]) for o in w]
  eng = sum(1 for o in w if o[3] != 0.0)
  pct = 100 * eng / len(w)
  head = f"{label:34s} {a}-{b}  samples={len(w):4d} active={eng:4d} ({pct:3.0f}%)"
  print(head, f"max|c|={max(cs):.3f} m  max|k|={max(ks):.2e}  end c={w[-1][2]:+.3f} m")
  return w


if __name__ == "__main__":
  rows = load()
  out = run(rows)
  print("states:", sorted({o[1] for o in out}))
  summarize(out, "middle lane, centered", "18:12:56", "18:14:20")
  summarize(out, "middle lane, centered", "18:15:00", "18:18:00")
  summarize(out, "middle lane (offset 0.1-0.3)", "18:18:30", "18:30:35")
  summarize(out, "LEFT lane window a", "18:30:55", "18:31:40")
  summarize(out, "LEFT lane window b", "18:32:05", "18:32:44")
  summarize(out, "after right LC (middle)", "18:33:00", "18:35:30")
  print("lane-change samples (alc/blinker) with k != 0:",
        sum(1 for r, o in zip(rows, out, strict=True) if (r[9] or r[8]) and o[3] != 0.0), "of",
        sum(1 for r in rows if (r[9] or r[8])))
  print("first sample with k!=0:", [(hms(o[0]), round(o[2], 3)) for o in out if o[3] != 0.0][:1])
