"""Rebuild selfdrive/nap_stopmap/data/stops_<st>.bin from OSM state extracts.

Dev tool, not run on the car (needs pyosmium). One record per approach each
highway=stop applies to, resolved against the road it sits on so that a stop on a
cross street never counts for the road crossing it:

- direction=forward / backward: the approach along / against the way's node order;
- a stop node on the junction itself: stop=all or direction=both -> every approach;
  otherwise the approaches on the lowest-class roads at the junction (all if equal);
- an untagged stop before a junction: the approach toward the nearer junction
  (within 40 m), else both;
- oneway roads drop the wrong-way approach.

The stop line is the node, or 8 m back along the approach when the node is the junction.

  /usr/bin/python3 scripts/nap/build_stop_seed.py mn:minnesota.osm.pbf sd:south-dakota.osm.pbf ...

OpenStreetMap data is ODbL: (c) OpenStreetMap contributors.
"""
import importlib.util
import math
import os
import sys

_HERE = os.path.dirname(os.path.abspath(__file__))
_SEED = os.path.join(_HERE, "..", "..", "openpilot", "selfdrive", "nap_stopmap", "seed.py")
_spec = importlib.util.spec_from_file_location("nap_stop_seed", _SEED)
assert _spec is not None and _spec.loader is not None
S = importlib.util.module_from_spec(_spec)
sys.modules["nap_stop_seed"] = S
_spec.loader.exec_module(S)

DRIVABLE = ("motorway", "trunk", "primary", "secondary", "tertiary", "unclassified", "residential",
            "motorway_link", "trunk_link", "primary_link", "secondary_link", "tertiary_link",
            "living_street", "service", "road")
RANK = {"motorway": 0, "trunk": 1, "primary": 2, "secondary": 3, "tertiary": 4, "unclassified": 5, "residential": 5,
        "living_street": 6, "service": 7, "road": 5}
JUNCTION_WALK_M = 40.0
LINE_BACK_M = 8.0
MAX_FILE_BYTES = 110_000     # the repo's file size check is 120 KB


def rank(hw: str) -> int:
  return RANK.get(hw.replace("_link", ""), 5)


def dist_m(a, b) -> float:
  la = math.radians((a[0] + b[0]) / 2)
  return math.hypot((b[0] - a[0]) * 111320.0, (b[1] - a[1]) * 111320.0 * math.cos(la))


def bearing(a, b) -> float:
  la = math.radians((a[0] + b[0]) / 2)
  return math.degrees(math.atan2((b[1] - a[1]) * math.cos(la), b[0] - a[0])) % 360.0


def back_along(pts, i, step, m):
  """Point m metres from pts[i] walking by step (+1 / -1), and the bearing driving toward pts[i]."""
  left, k, cur = m, i, pts[i]
  while 0 <= k + step < len(pts):
    nxt = pts[k + step]
    d = dist_m(cur, nxt)
    if d >= left and d > 0:
      f = left / d
      return (cur[0] + (nxt[0] - cur[0]) * f, cur[1] + (nxt[1] - cur[1]) * f)
    left -= d
    cur, k = nxt, k + step
  return cur


def approach_bearing(pts, i, step):
  """Bearing of a car arriving at pts[i] from the step side (step=-1: from lower indices)."""
  far = back_along(pts, i, step, 15.0)
  if dist_m(far, pts[i]) < 1.0:
    return None
  return bearing(far, pts[i])


def build(path: str) -> list:
  import osmium
  import osmium.filter as F

  stops = {}
  for n in osmium.FileProcessor(path, osmium.osm.NODE).with_filter(F.TagFilter(("highway", "stop"))):
    if n.location.valid():
      stops[n.id] = ((n.location.lat, n.location.lon), dict(n.tags))
  ways = []
  need = set()
  for w in osmium.FileProcessor(path, osmium.osm.WAY).with_filter(F.KeyFilter("highway")):
    hw = w.tags.get("highway", "")
    if hw not in DRIVABLE:
      continue
    refs = [r.ref for r in w.nodes]
    if any(r in stops for r in refs):
      ways.append((refs, hw, w.tags.get("oneway", "no")))
      need.update(refs)
  use = dict.fromkeys(need, 0)
  for w in osmium.FileProcessor(path, osmium.osm.WAY).with_filter(F.KeyFilter("highway")):
    if w.tags.get("highway", "") not in DRIVABLE:
      continue
    refs = [r.ref for r in w.nodes]
    for k, r in enumerate(refs):
      if r in use:
        use[r] += 2 if 0 < k < len(refs) - 1 else 1   # interior refs join two segments
  loc = {}
  for n in osmium.FileProcessor(path, osmium.osm.NODE).with_filter(F.IdFilter(need)):
    if n.location.valid():
      loc[n.id] = (n.location.lat, n.location.lon)

  def junction(r) -> bool:
    return use.get(r, 0) >= 3

  by_stop = {}
  for refs, hw, oneway in ways:
    if not all(r in loc for r in refs):
      continue
    pts = [loc[r] for r in refs]
    for i, r in enumerate(refs):
      if r in stops:
        by_stop.setdefault(r, []).append((refs, pts, i, hw, oneway))

  out = []
  for sid, entries in by_stop.items():
    pos, tags = stops[sid]
    dirn = tags.get("direction", "").lower()
    all_way = tags.get("stop", "") == "all" or "all" in tags.get("note", "").lower()
    flags_base = S.FLAG_ALL_WAY if all_way else 0
    cands = []   # (pts, i, step, hw, directed)
    if dirn in ("forward", "backward"):
      for _refs, pts, i, hw, _oneway in entries:
        cands.append((pts, i, -1 if dirn == "forward" else +1, hw, True))
    elif junction(sid):
      min_rank = min(rank(e[3]) for e in entries)
      for _refs, pts, i, hw, _oneway in entries:
        if not (all_way or dirn == "both" or rank(hw) == min_rank or len({rank(e[3]) for e in entries}) == 1):
          continue
        for step in (-1, +1):
          cands.append((pts, i, step, hw, False))
    else:
      for refs, pts, i, hw, _oneway in entries:
        best = None
        for step in (-1, +1):
          walked, k = 0.0, i
          while 0 <= k - step < len(refs) and walked <= JUNCTION_WALK_M:
            walked += dist_m(pts[k], pts[k - step])
            k -= step
            if junction(refs[k]):
              if best is None or walked < best[0]:
                best = (walked, step)
              break
        steps = (best[1],) if best is not None else (-1, +1)
        for step in steps:
          cands.append((pts, i, step, hw, best is not None))
    for pts, i, step, _hw, directed in cands:
      oneway = next((e[4] for e in entries if e[1] is pts), "no")
      if oneway in ("yes", "1", "true") and step == +1:
        continue   # arriving against the way's order on a oneway
      if oneway == "-1" and step == -1:
        continue
      brg = approach_bearing(pts, i, step)
      if brg is None:
        continue
      flags = flags_base | (S.FLAG_DIRECTED if directed else 0)
      line = pts[i]
      if junction(sid):
        line = back_along(pts, i, step, LINE_BACK_M)
        flags |= S.FLAG_JUNCTION
      out.append(S.Approach(line[0], line[1], brg, flags))
  return out


def main(args: list[str]) -> int:
  if not args:
    print(__doc__)
    return 2
  for a in args:
    st, path = a.split(":", 1)
    apps = sorted(build(path), key=lambda x: (x.lat, x.lon))
    parts = 1
    while len(S.encode(apps[:len(apps) // parts + 1])) > MAX_FILE_BYTES:
      parts += 1
    n = len(apps) // parts + 1
    for k in range(parts):
      blob = S.encode(apps[k * n:(k + 1) * n])
      dst = os.path.join(S.DATA_DIR, f"stops_{st}.bin" if parts == 1 else f"stops_{st}{k + 1}.bin")
      with open(dst, "wb") as f:
        f.write(blob)
      print(f"{st}: {len(apps[k * n:(k + 1) * n])} approaches, {len(blob)} bytes -> {dst}", flush=True)
  return 0


if __name__ == "__main__":
  raise SystemExit(main(sys.argv[1:]))
