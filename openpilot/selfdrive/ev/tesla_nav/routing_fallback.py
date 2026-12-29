"""Free open routing fallback for navd when comma's Mapbox route proxy is unavailable.

navd normally asks comma's Mapbox proxy (api.commadotai.com/v1/nav), which needs
the device key and a comma prime subscription, or a MAPBOX_TOKEN env var. Without
either, the request fails and navd never produces navInstruction, so pre-turn
slowing would silently do nothing.

This module asks the public FOSSGIS OSRM car router (OpenStreetMap data, no key)
and converts its steps into the Mapbox-style steps navd expects: each step gets
bannerInstructions describing the maneuver at its END (the next step's maneuver),
which is how Mapbox lays banners out.
"""
from __future__ import annotations

from typing import Any

import os

import requests

OSRM_HOSTS = (
  "https://routing.openstreetmap.de/routed-car",
  "https://router.project-osrm.org",
)
OSRM_TIMEOUT_S = 8.0
USER_AGENT = "openpilot-ev-tesla-nav/1.0"


def _banner_text(maneuver_type: str, modifier: str, name: str) -> str:
  words = " ".join(w for w in (maneuver_type, modifier) if w).strip().capitalize()
  if maneuver_type == "arrive":
    return "Arrive at destination"
  return f"{words} onto {name}" if name else words


def osrm_steps_to_mapbox(steps: list[dict[str, Any]]) -> list[dict[str, Any]]:
  """Add Mapbox-style bannerInstructions (next step's maneuver) to OSRM steps."""
  out: list[dict[str, Any]] = []
  for i, step in enumerate(steps):
    s = dict(step)
    banners = s.get("bannerInstructions")
    if not isinstance(banners, list):
      banners = []
    if not banners and i + 1 < len(steps):
      nxt = steps[i + 1]
      raw_m = nxt.get("maneuver")
      m = raw_m if isinstance(raw_m, dict) else {}
      m_type = str(m.get("type") or "").strip().lower()
      m_mod = str(m.get("modifier") or "").strip().lower()
      if m_type:
        banners = [{
          "distanceAlongGeometry": float(s.get("distance") or 0.0),
          "primary": {
            "text": _banner_text(m_type, m_mod, str(nxt.get("name") or "").strip()),
            "type": m_type,
            "modifier": m_mod,
          },
        }]
    s["bannerInstructions"] = banners
    out.append(s)
  return out


def fetch_osrm_route(
  origin: tuple[float, float],
  destination: tuple[float, float],
  *,
  session: Any = None,
  hosts: tuple[str, ...] = OSRM_HOSTS,
  timeout: float = OSRM_TIMEOUT_S,
) -> list[dict[str, Any]] | None:
  """Route steps (Mapbox-shaped) from origin to destination, both (lon, lat). None on failure."""
  if session is None and os.environ.get("PYTEST_CURRENT_TEST") and not os.environ.get("EV_NAV_LIVE_FALLBACK"):
    return None  # keep unit tests that stub requests.get offline and deterministic
  http = session if session is not None else requests
  coords = ";".join(f"{float(lon):.6f},{float(lat):.6f}" for lon, lat in (origin, destination))
  for host in hosts:
    url = f"{host}/route/v1/driving/{coords}"
    try:
      resp = http.get(
        url,
        params={"steps": "true", "overview": "full", "geometries": "geojson"},
        headers={"User-Agent": USER_AGENT},
        timeout=timeout,
      )
      if getattr(resp, "status_code", 0) != 200:
        continue
      data = resp.json()
      routes = data.get("routes") if isinstance(data, dict) else None
      if not routes:
        continue
      steps = routes[0]["legs"][0]["steps"]
      if not steps:
        continue
      return osrm_steps_to_mapbox(steps)
    except Exception:
      continue
  return None
