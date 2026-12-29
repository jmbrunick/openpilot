#!/usr/bin/env python3
"""Managed onroad daemon polling Tesla Fleet API drive_state -> NavDestination.

Opens zero msgq sockets so it has no impact on test_msgq_reader_budget.py.
"""
from __future__ import annotations

import os
import time
from pathlib import Path
from typing import Any

from openpilot.selfdrive.ev.tesla_nav.client import (
  ActiveRoute,
  fetch_drive_state,
  haversine_m,
  parse_active_route,
)
from openpilot.selfdrive.ev.tesla_nav.config import (
  CONFIG_PATH,
  STATUS_PATH,
  is_configured,
  load_config,
  load_status,
  save_status,
)

DEST_CHANGE_MIN_M = 50.0
EMPTY_POLLS_TO_CLEAR = 2
MIN_BACKOFF_S = 30.0
MAX_BACKOFF_S = 300.0


class TeslaNavPoller:
  """Stateful poller bridging Tesla active_route_* fields to NavDestination."""

  def __init__(
    self,
    params: Any = None,
    *,
    config_path: Path | str | None = None,
    status_path: Path | str | None = None,
    session: Any = None,
    clock=time.time,  # noqa: TID251
  ) -> None:
    if params is None:
      from openpilot.common.params import Params
      params = Params()
    self.params = params
    self.config_path = Path(config_path) if config_path is not None else CONFIG_PATH
    self.status_path = Path(status_path) if status_path is not None else STATUS_PATH
    self.session = session
    self.clock = clock

    self._last_route: ActiveRoute | None = None
    self._empty_streak = 0
    self._backoff_s = 0.0
    self._api_calls = int(load_status(self.status_path).get("api_calls") or 0)
    self._last_success_ts = 0.0

  def _route_changed(self, route: ActiveRoute) -> bool:
    if self._last_route is None:
      return True
    if route.destination != self._last_route.destination:
      return True
    return haversine_m(
      route.latitude, route.longitude,
      self._last_route.latitude, self._last_route.longitude,
    ) > DEST_CHANGE_MIN_M

  def _next_backoff(self, poll_interval_s: float, retry_after_s: float | None = None) -> float:
    if retry_after_s is not None and retry_after_s > 0:
      return min(600.0, max(float(poll_interval_s), float(retry_after_s)))
    if self._backoff_s <= 0.0:
      return max(MIN_BACKOFF_S, float(poll_interval_s))
    return min(MAX_BACKOFF_S, self._backoff_s * 2.0)

  def _write_status(self, **fields: Any) -> dict[str, Any]:
    status = {
      "state": fields.get("state", "idle"),
      "destination": fields.get("destination", ""),
      "latitude": fields.get("latitude"),
      "longitude": fields.get("longitude"),
      "miles_to_arrival": fields.get("miles_to_arrival"),
      "minutes_to_arrival": fields.get("minutes_to_arrival"),
      "last_poll_ts": fields.get("last_poll_ts", float(self.clock())),
      "last_success_ts": self._last_success_ts,
      "api_calls": self._api_calls,
      "last_error": fields.get("last_error", ""),
      "backoff_s": round(self._backoff_s, 1),
    }
    try:
      return save_status(status, self.status_path)
    except OSError:
      return status

  def poll_once(self, *, force: bool = False) -> tuple[dict[str, Any], float]:
    """Run one poll cycle. Returns (status_dict, sleep_seconds_until_next)."""
    now = float(self.clock())
    cfg = load_config(self.config_path)
    interval = float(cfg["poll_interval_s"])

    if not force and not self.params.get_bool("EVTeslaNavEnabled"):
      self._backoff_s = 0.0
      st = self._write_status(state="disabled", last_poll_ts=now)
      return st, interval

    if not is_configured(cfg):
      self._backoff_s = 0.0
      st = self._write_status(state="unconfigured", last_poll_ts=now)
      return st, interval

    res, cfg = fetch_drive_state(
      cfg,
      session=self.session,
      now=now,
      config_path=self.config_path,
    )
    self._api_calls += res.api_calls

    if not res.ok:
      self._backoff_s = self._next_backoff(interval, res.retry_after_s)
      state = "offline" if res.status_code == 408 else ("rate_limited" if res.status_code == 429 else "error")
      st = self._write_status(
        state=state,
        destination=self._last_route.destination if self._last_route else "",
        latitude=self._last_route.latitude if self._last_route else None,
        longitude=self._last_route.longitude if self._last_route else None,
        miles_to_arrival=self._last_route.miles_to_arrival if self._last_route else None,
        minutes_to_arrival=self._last_route.minutes_to_arrival if self._last_route else None,
        last_poll_ts=now,
        last_error=res.error,
      )
      return st, self._backoff_s

    self._backoff_s = 0.0
    self._last_success_ts = now
    route = parse_active_route(res.drive_state)

    if route is not None:
      self._empty_streak = 0
      if self._route_changed(route):
        self.params.put("NavDestination", route.to_nav_destination())
        self._last_route = route
      st = self._write_status(
        state="active",
        destination=route.destination or f"{route.latitude:.5f}, {route.longitude:.5f}",
        latitude=route.latitude,
        longitude=route.longitude,
        miles_to_arrival=route.miles_to_arrival,
        minutes_to_arrival=route.minutes_to_arrival,
        last_poll_ts=now,
      )
      return st, interval

    self._empty_streak += 1
    if self._empty_streak >= EMPTY_POLLS_TO_CLEAR and self._last_route is not None:
      self.params.remove("NavDestination")
      self._last_route = None

    st = self._write_status(
      state="no_route",
      destination=self._last_route.destination if self._last_route else "",
      latitude=self._last_route.latitude if self._last_route else None,
      longitude=self._last_route.longitude if self._last_route else None,
      last_poll_ts=now,
    )
    return st, interval


def _config_mtime(path: Path) -> float:
  try:
    return os.path.getmtime(path)
  except OSError:
    return 0.0


def main() -> None:
  poller = TeslaNavPoller()
  last_mtime = _config_mtime(poller.config_path)
  while True:
    try:
      _, wait_s = poller.poll_once()
    except Exception:
      from openpilot.common.swaglog import cloudlog
      cloudlog.exception("tesla_navd.poll_failed")
      wait_s = MIN_BACKOFF_S

    deadline = time.monotonic() + max(1.0, float(wait_s))
    while time.monotonic() < deadline:
      time.sleep(min(1.0, max(0.1, deadline - time.monotonic())))
      mtime = _config_mtime(poller.config_path)
      if mtime != last_mtime:
        last_mtime = mtime
        break


if __name__ == "__main__":
  main()
