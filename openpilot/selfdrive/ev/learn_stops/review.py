"""Off-road review list for learned stop signs and traffic signals.

Shows road name, location, direction, status, hits, score, and thumbnail path.
Entries are only approved or removed on explicit user action, and removals are
recorded as tombstones in map_user.sqlite so they never return on restore.
"""
from __future__ import annotations

from dataclasses import dataclass

from openpilot.selfdrive.ev.learn_stops.geometry import compass_dir
from openpilot.selfdrive.ev.map_bundle import KIND_SIGNAL, KIND_STOP
from openpilot.selfdrive.ev.map_personal import PersonalMapStore


@dataclass(frozen=True)
class ReviewItem:
  id: int
  kind_label: str       # "stop_sign" | "stoplight"
  status: str           # "pending" | "active"
  road_name: str
  lat: float
  lon: float
  direction: str        # e.g. "N (0 deg)"
  hits: int
  drives: int
  score: float
  thumb_path: str


def list_review_items(store: PersonalMapStore, *, status: str | None = None) -> list[ReviewItem]:
  rows = store.list_learned_controls(status=status)
  out: list[ReviewItem] = []
  for r in rows:
    klabel = "stop_sign" if r.kind == KIND_STOP else ("stoplight" if r.kind == KIND_SIGNAL else f"kind_{r.kind}")
    out.append(ReviewItem(
      id=r.id,
      kind_label=klabel,
      status=r.status,
      road_name=r.road_name or "(unknown road)",
      lat=round(r.lat, 6),
      lon=round(r.lon, 6),
      direction=f"{compass_dir(r.heading)} ({int(round(r.heading))} deg)",
      hits=r.hits,
      drives=len(r.drives),
      score=round(r.score, 2),
      thumb_path=r.thumb_path,
    ))
  return out


def format_review_table(items: list[ReviewItem]) -> str:
  if not items:
    return "No learned stops or stoplights to review."
  lines = ["ID | Status  | Kind      | Road                  | Location              | Dir          | Hits | Score | Thumb"]
  lines.append("-" * 115)
  for it in items:
    lines.append(
      f"{it.id:2d} | {it.status:7s} | {it.kind_label:9s} | {it.road_name[:21]:21s} | " +
      f"{it.lat:9.5f}, {it.lon:10.5f} | {it.direction:12s} | {it.hits:4d} | {it.score:5.2f} | {it.thumb_path or '-'}"
    )
  return "\n".join(lines)


def approve_entry(store: PersonalMapStore, control_id: int) -> bool:
  return store.approve_learned_control(control_id)


def remove_entry(store: PersonalMapStore, control_id: int, *, reason: str = "user_review") -> bool:
  """Remove a learned entry and record a tombstone so restores never bring it back."""
  return store.delete_learned_control(control_id, reason=reason)
