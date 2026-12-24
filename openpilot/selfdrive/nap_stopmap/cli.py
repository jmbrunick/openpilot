#!/usr/bin/env python3
"""Stop-sign map CLI.

  python -m openpilot.selfdrive.nap_stopmap.cli status         seed / learned counts, file paths
  python -m openpilot.selfdrive.nap_stopmap.cli learned        list learned stops (* active camera, else candidate)
  python -m openpilot.selfdrive.nap_stopmap.cli clear-learned  delete every learned stop (seed untouched)
"""
from __future__ import annotations

import sys

from openpilot.selfdrive.nap_stopmap.seed import load_seed, seed_files
from openpilot.selfdrive.nap_stopmap.store import LEARNED_PATH, SRC_CAM, LearnedStore

KIND = {SRC_CAM: "camera", 3: "intent"}


def main(argv: list[str], path: str = LEARNED_PATH) -> int:
  cmd = argv[0] if argv else "status"
  store = LearnedStore(path)
  if cmd == "status":
    print(f"seed: {len(load_seed())} approaches from {len(seed_files())} files (OSM highway=stop, (c) OpenStreetMap contributors)")
    act = sum(1 for s in store.items if s.active)
    cand = len(store.items) - act
    print(f"learned: {len(store.items)} ({act} active, {cand} candidate{'s' if cand != 1 else ''}) in {path}")
    return 0
  if cmd == "learned":
    for s in sorted(store.items, key=lambda x: -x.last_t):
      role = "active" if s.active else "candidate"
      mark = "*" if s.active else " "
      print(f"{mark} {role:9s} {KIND.get(s.kind, s.kind):6s} {s.lat:.6f},{s.lon:.6f} brg {s.bearing:5.1f} " +
            f"hits {s.hits} drives {len(set(s.drives))}")
    if not store.items:
      print("no learned stops")
    return 0
  if cmd == "clear-learned":
    n = store.clear()
    if not store.save():
      print("could not write", path)
      return 1
    print(f"cleared {n} learned stops (restart stopmapd or wait for the next drive)")
    return 0
  print(__doc__)
  return 2


if __name__ == "__main__":
  raise SystemExit(main(sys.argv[1:]))
