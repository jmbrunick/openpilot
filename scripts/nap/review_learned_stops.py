#!/usr/bin/env python3
"""Off-road CLI to review, approve, or remove learned stop signs and traffic signals."""
from __future__ import annotations

import argparse

from openpilot.selfdrive.ev.learn_stops import (
  approve_entry,
  format_review_table,
  list_review_items,
  remove_entry,
)
from openpilot.selfdrive.ev.map_personal import PersonalMapStore


def main(argv: list[str] | None = None) -> int:
  p = argparse.ArgumentParser(description="Review learned stop signs and traffic signals in map_user.sqlite.")
  p.add_argument("--db", help="Path to map_user.sqlite (defaults to /data/media/0/ev/map_user.sqlite)")
  p.add_argument("--status", choices=("pending", "active"), help="Filter by status")
  p.add_argument("--approve", type=int, metavar="ID", help="Approve a pending entry (sets active)")
  p.add_argument("--remove", type=int, metavar="ID", help="Remove an entry and record a tombstone")
  args = p.parse_args(argv)

  store = PersonalMapStore(args.db)
  try:
    if args.approve is not None:
      ok = approve_entry(store, args.approve)
      print(f"Approved #{args.approve}" if ok else f"Entry #{args.approve} not found")
      return 0 if ok else 1
    if args.remove is not None:
      ok = remove_entry(store, args.remove)
      print(f"Removed #{args.remove} (tombstone recorded)" if ok else f"Entry #{args.remove} not found")
      return 0 if ok else 1
    items = list_review_items(store, status=args.status)
    print(format_review_table(items))
    return 0
  finally:
    store.close()


if __name__ == "__main__":
  raise SystemExit(main())
