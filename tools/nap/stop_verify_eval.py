#!/usr/bin/env python3
# ruff: noqa: E701, E702
"""Score stop_verify_replay.py timelines the way nap_model_speed decides an episode.

From the moment the model's stop intent fires (event "t"), over the 10 s
verify window: red needs 2 consecutive in-path frames, yellow 3 and more than
3.5 s to the line, both a needed decel <= 2.5 m/s^2 (line = head - 15 m,
3 m short, 0.8 s ramp lag). Two green frames reject; nothing seen times out.
The map stop-line path is scored separately by model_speed_replay.py.

Usage: stop_verify_eval.py events.json timelines.json [more timelines...] --out eval.json
"""
import argparse
import json
ap = argparse.ArgumentParser()
ap.add_argument("events")
ap.add_argument("timelines", nargs="+")
ap.add_argument("--out", required=True)
args = ap.parse_args()
ev = {e['id']: e for e in json.load(open(args.events))}
TL = {}
for f in args.timelines:
  TL.update(json.load(open(f)))
NEED = {3: 2, 2: 3, 1: 2}
def a_need(d, v):
  den = d - 3 - 0.8 * v
  return 99 if den <= 0 else v * v / (2 * den)
def verdict(recs, t0, var):
  streak = {1: 0, 2: 0, 3: 0}
  first = None; green = False
  for r in recs:
    if r['t'] < t0 - 0.05: continue
    if r['t'] > t0 + 10: break
    x = r[var]; c = x['light']
    for k in streak: streak[k] = streak[k] + 1 if c == k else 0
    v = max(r['v'] or 0, 0.5)
    if c and first is None: first = (round(r['t'] - t0, 1), c, x['dist'])
    if c in (2, 3) and streak[c] >= NEED[c]:
      d = x['dist'] - 15
      if c == 2 and d / v <= 3.5: return ('late_yellow', r['t'] - t0, x['dist'], d / v, first)
      if a_need(d, v) <= 2.5: return ('verified_' + ('red' if c == 3 else 'yellow'), r['t'] - t0, x['dist'], d / v, first)
    if c == 1 and streak[1] >= 2: green = True
  return ('green' if green else 'timeout', None, None, None, first)
out = {}
for var in ('0', '4', '7'):
  rows = []
  for k, e in sorted(ev.items()):
    if k not in TL or e['kind'] != 'intent': continue
    recs = TL[k]['recs']
    if not recs: rows.append((k, 'no_frames')); continue
    vd = verdict(recs, e['t'], var)
    rows.append((k, e['lab'], e.get('set26'), e.get('stopped'), e.get('min_v_after_mph'), vd))
  out[var] = rows
json.dump(out, open(args.out, 'w'), indent=1)
for r in out['7']: print(r)
print()
for var in ('0','4','7'):
  s = {}
  for r in out[var]:
    if len(r) < 6: continue
    s.setdefault((r[1], bool(r[3])), []).append(r[5][0])
  print(var, {f"{a}/{'stopped' if b else 'nostop'}": {x: v.count(x) for x in set(v)} for (a, b), v in sorted(s.items())})
