#!/usr/bin/env python3
"""Print redLightPathNAP live (1 Hz). Read only; run it over SSH while driving.

  cd /data/openpilot && python3 selfdrive/debug/redlightpath_watch.py

Add --hits to print only ticks with a red head in the path.
"""
import sys

import cereal.messaging as messaging


def main() -> None:
  hits_only = "--hits" in sys.argv[1:]
  sm = messaging.SubMaster(["redLightPathNAP"])
  while True:
    sm.update(1000)
    if not sm.updated["redLightPathNAP"]:
      continue
    m = sm["redLightPathNAP"]
    if hits_only and not m.redInPath:
      continue
    parts = [
      f"gate={str(m.gate):<19} v={m.speed * 2.23694:5.1f}mph max={m.maxSpeed * 2.23694:3.0f}",
      f"map={str(m.mapState):<11} sig={m.mapSignalM:6.0f}m/{m.mapRangeM:4.0f}m",
      f"red={int(m.redInPath)} conf={m.confidence:.2f} streak={m.streak} dist={m.distM:5.0f}m",
      f"path={m.pathM:5.0f}m lat={m.lateralM:+.1f}m heads={m.headsInPath}/{m.redTotal}",
      f"scan={m.scanMs:4.1f}ms {m.frameReason} {m.reason}",
    ]
    print(" ".join(parts))


if __name__ == "__main__":
  main()
