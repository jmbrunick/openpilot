"""Tesla Fleet API OAuth2 refresh and drive_state active-route client."""
from __future__ import annotations

from dataclasses import dataclass
import math
import time
from pathlib import Path
from typing import Any

import requests

from openpilot.selfdrive.ev.tesla_nav.config import (
  TOKEN_URL,
  fleet_api_host,
  is_configured,
  save_config,
)

TOKEN_REFRESH_MARGIN_S = 300.0  # refresh 5 minutes before expiry
DEFAULT_TIMEOUT_S = 10.0
VEHICLE_DATA_ENDPOINTS = "location_data;drive_state"


@dataclass(frozen=True)
class ActiveRoute:
  latitude: float
  longitude: float
  destination: str = ""
  miles_to_arrival: float | None = None
  minutes_to_arrival: float | None = None

  def to_nav_destination(self) -> dict[str, Any]:
    """Build the NavDestination JSON dict consumed by openpilot navd."""
    payload: dict[str, Any] = {
      "latitude": float(self.latitude),
      "longitude": float(self.longitude),
    }
    if self.destination:
      payload["place_name"] = self.destination
    return payload


@dataclass(frozen=True)
class DriveStateResult:
  ok: bool
  drive_state: dict[str, Any] | None = None
  status_code: int = 0
  error: str = ""
  retry_after_s: float | None = None
  api_calls: int = 0


def haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
  """Great-circle distance between two WGS84 coordinates in meters."""
  r = 6371000.0
  phi1 = math.radians(lat1)
  phi2 = math.radians(lat2)
  dphi = math.radians(lat2 - lat1)
  dlam = math.radians(lon2 - lon1)
  a = math.sin(dphi / 2.0) ** 2 + math.cos(phi1) * math.cos(phi2) * math.sin(dlam / 2.0) ** 2
  return 2.0 * r * math.atan2(math.sqrt(a), math.sqrt(max(0.0, 1.0 - a)))


def _finite_float(val: Any) -> float | None:
  if val is None or isinstance(val, bool):
    return None
  try:
    f = float(val)
  except (TypeError, ValueError):
    return None
  return f if math.isfinite(f) else None


def merge_drive_state(response_obj: dict[str, Any]) -> dict[str, Any] | None:
  """drive_state block, filled in with any active_route_* fields Tesla put in location_data."""
  drive_state = response_obj.get("drive_state")
  location = response_obj.get("location_data")
  if not isinstance(drive_state, dict):
    if isinstance(location, dict) and any(k.startswith("active_route_") for k in location):
      return dict(location)
    return None
  if isinstance(location, dict):
    merged = dict(drive_state)
    for key, value in location.items():
      if key.startswith("active_route_") and merged.get(key) in (None, ""):
        merged[key] = value
    return merged
  return drive_state


def parse_active_route(drive_state: dict[str, Any] | None) -> ActiveRoute | None:
  """Extract a valid ActiveRoute from Tesla vehicle_data response.drive_state."""
  if not isinstance(drive_state, dict):
    return None
  lat = _finite_float(drive_state.get("active_route_latitude"))
  lon = _finite_float(drive_state.get("active_route_longitude"))
  if lat is None or lon is None:
    return None
  if not (-90.0 <= lat <= 90.0 and -180.0 <= lon <= 180.0):
    return None
  if abs(lat) < 1e-6 and abs(lon) < 1e-6:
    return None
  dest = str(drive_state.get("active_route_destination") or "").strip()
  miles = _finite_float(drive_state.get("active_route_miles_to_arrival"))
  minutes = _finite_float(drive_state.get("active_route_minutes_to_arrival"))
  return ActiveRoute(
    latitude=lat,
    longitude=lon,
    destination=dest,
    miles_to_arrival=miles,
    minutes_to_arrival=minutes,
  )


def needs_token_refresh(cfg: dict[str, Any], now: float | None = None) -> bool:
  t = time.time() if now is None else float(now)  # noqa: TID251
  if not cfg.get("access_token"):
    return True
  expires_at = _finite_float(cfg.get("token_expires_at")) or 0.0
  return t >= (expires_at - TOKEN_REFRESH_MARGIN_S)


def refresh_access_token(
  cfg: dict[str, Any],
  *,
  session: Any = None,
  now: float | None = None,
  config_path: Path | str | None = None,
  timeout: float = DEFAULT_TIMEOUT_S,
  force: bool = False,
) -> tuple[bool, dict[str, Any], str]:
  """Refresh OAuth2 access_token using refresh_token and persist atomically."""
  t = time.time() if now is None else float(now)  # noqa: TID251
  if not force and not needs_token_refresh(cfg, now=t):
    return True, cfg, ""
  if not cfg.get("client_id") or not cfg.get("refresh_token"):
    return False, cfg, "Missing client_id or refresh_token"

  http = session if session is not None else requests
  body: dict[str, str] = {
    "grant_type": "refresh_token",
    "client_id": str(cfg["client_id"]),
    "refresh_token": str(cfg["refresh_token"]),
  }
  if cfg.get("client_secret"):
    body["client_secret"] = str(cfg["client_secret"])

  try:
    resp = http.post(TOKEN_URL, data=body, timeout=timeout)
  except requests.RequestException as exc:
    return False, cfg, f"Token refresh network error: {exc.__class__.__name__}"

  if resp.status_code != 200:
    return False, cfg, f"Token refresh failed (HTTP {resp.status_code})"

  try:
    data = resp.json()
  except ValueError:
    return False, cfg, "Token refresh returned invalid JSON"

  access_token = str(data.get("access_token") or "").strip()
  if not access_token:
    return False, cfg, "Token refresh response missing access_token"

  expires_in = _finite_float(data.get("expires_in"))
  if expires_in is None or expires_in <= 0:
    expires_in = 3600.0

  updated = dict(cfg)
  updated["access_token"] = access_token
  updated["token_expires_at"] = t + expires_in
  new_refresh = str(data.get("refresh_token") or "").strip()
  if new_refresh:
    updated["refresh_token"] = new_refresh

  if config_path is not None:
    updated = save_config(updated, config_path)
  return True, updated, ""


def _parse_retry_after(headers: Any) -> float | None:
  if not headers:
    return None
  raw = headers.get("Retry-After") or headers.get("retry-after")
  val = _finite_float(raw)
  if val is not None and val > 0:
    return min(600.0, val)
  return None


def fetch_drive_state(
  cfg: dict[str, Any],
  *,
  session: Any = None,
  now: float | None = None,
  config_path: Path | str | None = None,
  timeout: float = DEFAULT_TIMEOUT_S,
) -> tuple[DriveStateResult, dict[str, Any]]:
  """Poll GET /api/1/vehicles/{vin}/vehicle_data?endpoints=location_data;drive_state.

  Never calls /wake_up; handles 401 with a single automatic token refresh retry.
  """
  if not is_configured(cfg):
    return DriveStateResult(ok=False, error="Not configured"), cfg

  calls = 0
  if needs_token_refresh(cfg, now=now):
    ok, cfg, err = refresh_access_token(
      cfg, session=session, now=now, config_path=config_path, timeout=timeout,
    )
    if not ok:
      return DriveStateResult(ok=False, status_code=401, error=err, api_calls=calls), cfg

  http = session if session is not None else requests
  host = fleet_api_host(cfg.get("region"))
  url = f"{host}/api/1/vehicles/{cfg['vin']}/vehicle_data"

  for attempt in range(2):
    headers = {"Authorization": f"Bearer {cfg['access_token']}"}
    calls += 1
    try:
      # Firmware 2023.38+ only returns location (and the active_route_* fields live
      # with it) when location_data is requested; drive_state alone can come back
      # without any route. Ask for both.
      resp = http.get(url, params={"endpoints": VEHICLE_DATA_ENDPOINTS}, headers=headers, timeout=timeout)
    except requests.RequestException as exc:
      return DriveStateResult(
        ok=False,
        error=f"Network error: {exc.__class__.__name__}",
        api_calls=calls,
      ), cfg

    if resp.status_code == 200:
      try:
        payload = resp.json()
      except ValueError:
        return DriveStateResult(ok=False, status_code=200, error="Invalid JSON from Fleet API", api_calls=calls), cfg
      response_obj = payload.get("response") if isinstance(payload, dict) else None
      drive_state = merge_drive_state(response_obj) if isinstance(response_obj, dict) else None
      if not isinstance(drive_state, dict):
        return DriveStateResult(ok=False, status_code=200, error="Missing drive_state in response", api_calls=calls), cfg
      return DriveStateResult(ok=True, drive_state=drive_state, status_code=200, api_calls=calls), cfg

    if resp.status_code == 401 and attempt == 0:
      ok, cfg, err = refresh_access_token(
        cfg, session=session, now=now, config_path=config_path, timeout=timeout, force=True,
      )
      if not ok:
        return DriveStateResult(ok=False, status_code=401, error=err, api_calls=calls), cfg
      continue

    if resp.status_code == 408:
      return DriveStateResult(ok=False, status_code=408, error="Vehicle offline or asleep (HTTP 408)", api_calls=calls), cfg

    if resp.status_code == 429:
      return DriveStateResult(
        ok=False,
        status_code=429,
        error="Rate limited by Tesla Fleet API (HTTP 429)",
        retry_after_s=_parse_retry_after(getattr(resp, "headers", None)),
        api_calls=calls,
      ), cfg

    return DriveStateResult(
      ok=False,
      status_code=resp.status_code,
      error=f"Fleet API error (HTTP {resp.status_code})",
      api_calls=calls,
    ), cfg

  return DriveStateResult(ok=False, status_code=401, error="Unauthorized (HTTP 401)", api_calls=calls), cfg


AUTHORIZE_URL = "https://fleet-auth.prd.vn.cloud.tesla.com/oauth2/v3/authorize"
OAUTH_SCOPES = "openid offline_access vehicle_device_data vehicle_location"


def build_authorize_url(client_id: str, redirect_uri: str, *, state: str = "evnav") -> str:
  """Build the Tesla Fleet API OAuth2 authorization URL."""
  from urllib.parse import urlencode
  cid = str(client_id or "").strip()
  ruri = str(redirect_uri or "").strip()
  if not cid or not ruri:
    return ""
  query = urlencode({
    "response_type": "code",
    "client_id": cid,
    "redirect_uri": ruri,
    "scope": OAUTH_SCOPES,
    "state": state,
  })
  return f"{AUTHORIZE_URL}?{query}"


def extract_auth_code(raw_input: str) -> str:
  """Extract the OAuth2 authorization code from a full callback URL or a bare code."""
  from urllib.parse import parse_qs, urlparse
  text = str(raw_input or "").strip()
  if not text:
    return ""
  if "://" in text or "code=" in text:
    parsed = urlparse(text)
    qs = parse_qs(parsed.query)
    if qs.get("code"):
      return str(qs["code"][0]).strip()
    if not parsed.query and "code=" in text:
      qs2 = parse_qs(text.lstrip("?"))
      if qs2.get("code"):
        return str(qs2["code"][0]).strip()
  return text


def exchange_auth_code(
  cfg: dict[str, Any],
  raw_code_or_url: str,
  *,
  redirect_uri: str | None = None,
  session: Any = None,
  now: float | None = None,
  config_path: Path | str | None = None,
  timeout: float = DEFAULT_TIMEOUT_S,
) -> tuple[bool, dict[str, Any], str]:
  """Exchange a one-time Tesla OAuth2 authorization code for access + refresh tokens."""
  t = time.time() if now is None else float(now)  # noqa: TID251
  code = extract_auth_code(raw_code_or_url)
  if not code:
    return False, cfg, "Missing authorization code (paste the redirected URL or code= value)"
  cid = str(cfg.get("client_id") or "").strip()
  ruri = str(redirect_uri or cfg.get("redirect_uri") or "").strip()
  if not cid or not ruri:
    return False, cfg, "Save Client ID and Redirect URI first"

  http = session if session is not None else requests
  body: dict[str, str] = {
    "grant_type": "authorization_code",
    "client_id": cid,
    "code": code,
    "redirect_uri": ruri,
    "audience": fleet_api_host(cfg.get("region")),
  }
  if cfg.get("client_secret"):
    body["client_secret"] = str(cfg["client_secret"])

  try:
    resp = http.post(TOKEN_URL, data=body, timeout=timeout)
  except requests.RequestException as exc:
    return False, cfg, f"Code exchange network error: {exc.__class__.__name__}"

  if resp.status_code != 200:
    return False, cfg, f"Code exchange failed (HTTP {resp.status_code})"

  try:
    data = resp.json()
  except ValueError:
    return False, cfg, "Code exchange returned invalid JSON"

  access_token = str(data.get("access_token") or "").strip()
  refresh_token = str(data.get("refresh_token") or "").strip()
  if not access_token or not refresh_token:
    return False, cfg, "Code exchange response missing access_token or refresh_token"

  expires_in = _finite_float(data.get("expires_in"))
  if expires_in is None or expires_in <= 0:
    expires_in = 3600.0

  updated = dict(cfg)
  updated["redirect_uri"] = ruri
  updated["access_token"] = access_token
  updated["refresh_token"] = refresh_token
  updated["token_expires_at"] = t + expires_in
  if config_path is not None:
    updated = save_config(updated, config_path)
  return True, updated, ""


def list_vehicles(
  cfg: dict[str, Any],
  *,
  session: Any = None,
  timeout: float = DEFAULT_TIMEOUT_S,
) -> tuple[bool, list[dict[str, str]], str]:
  """Call GET /api/1/vehicles to auto-discover the owner's Tesla VIN(s)."""
  token = str(cfg.get("access_token") or "").strip()
  if not token:
    return False, [], "Missing access_token"
  http = session if session is not None else requests
  host = fleet_api_host(cfg.get("region"))
  url = f"{host}/api/1/vehicles"
  try:
    resp = http.get(url, headers={"Authorization": f"Bearer {token}"}, timeout=timeout)
  except requests.RequestException as exc:
    return False, [], f"Vehicle lookup network error: {exc.__class__.__name__}"

  if resp.status_code != 200:
    return False, [], f"Vehicle lookup failed (HTTP {resp.status_code})"

  try:
    payload = resp.json()
  except ValueError:
    return False, [], "Vehicle lookup returned invalid JSON"

  rows = payload.get("response") if isinstance(payload, dict) else None
  if not isinstance(rows, list):
    return False, [], "Vehicle lookup missing response list"

  vehicles: list[dict[str, str]] = []
  for item in rows:
    if not isinstance(item, dict):
      continue
    vin = str(item.get("vin") or "").strip().upper()
    if not vin:
      continue
    vehicles.append({
      "vin": vin,
      "display_name": str(item.get("display_name") or "").strip() or vin,
      "state": str(item.get("state") or "").strip(),
    })
  return True, vehicles, ""
