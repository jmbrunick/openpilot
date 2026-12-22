"""nap_dash /api/tesla_nav and /api/tesla_nav/exchange endpoints."""
from __future__ import annotations

from pathlib import Path
from typing import Any

from openpilot.selfdrive.ev.tesla_nav.client import (
  build_authorize_url,
  exchange_auth_code,
  list_vehicles,
)
from openpilot.selfdrive.ev.tesla_nav.config import (
  CONFIG_PATH,
  REGION_HOSTS,
  STATUS_PATH,
  clamp_poll_interval,
  load_config,
  load_status,
  mask_config,
  normalize_region,
  save_config,
)
from openpilot.selfdrive.ev.tesla_nav.tesla_navd import TeslaNavPoller

TOGGLE_KEYS = (
  "NavigationEnabled",
  "EVTeslaNavEnabled",
  "EVNavTurnSlowEnabled",
)


class TeslaNavError(ValueError):
  pass


def _read_toggles(params: Any) -> dict[str, bool]:
  if params is None:
    return {k: False for k in TOGGLE_KEYS}
  out: dict[str, bool] = {}
  for k in TOGGLE_KEYS:
    try:
      out[k] = bool(params.get_bool(k))
    except Exception:
      out[k] = False
  return out


def read_tesla_nav(
  params: Any = None,
  *,
  config_path: Path | str | None = None,
  status_path: Path | str | None = None,
) -> dict[str, Any]:
  """GET /api/tesla_nav snapshot — secrets are always masked."""
  cfg = load_config(config_path if config_path is not None else CONFIG_PATH)
  status = load_status(status_path if status_path is not None else STATUS_PATH)
  return {
    "config": mask_config(cfg),
    "authorize_url": build_authorize_url(cfg.get("client_id", ""), cfg.get("redirect_uri", "")),
    "toggles": _read_toggles(params),
    "status": status,
    "regions": list(REGION_HOSTS.keys()),
  }


def handle_tesla_nav(
  payload: Any,
  params: Any = None,
  *,
  config_path: Path | str | None = None,
  status_path: Path | str | None = None,
  session: Any = None,
) -> dict[str, Any]:
  """POST /api/tesla_nav handler for save, toggle, test, and clear_destination."""
  if not isinstance(payload, dict):
    raise TeslaNavError("expected JSON object")

  cfg_p = Path(config_path) if config_path is not None else CONFIG_PATH
  st_p = Path(status_path) if status_path is not None else STATUS_PATH
  action = str(payload.get("action") or "save").strip().lower()

  if action == "save":
    existing = load_config(cfg_p)
    updated = dict(existing)

    if "client_id" in payload:
      updated["client_id"] = str(payload.get("client_id") or "").strip()
    if "redirect_uri" in payload:
      updated["redirect_uri"] = str(payload.get("redirect_uri") or "").strip()
    if "vin" in payload:
      vin = str(payload.get("vin") or "").strip().upper()
      if vin and (len(vin) != 17 or not vin.isalnum()):
        raise TeslaNavError("VIN must be 17 alphanumeric characters")
      updated["vin"] = vin
    if "region" in payload:
      raw_region = str(payload.get("region") or "").strip().lower()
      if raw_region not in REGION_HOSTS:
        raise TeslaNavError(f"region must be one of {', '.join(REGION_HOSTS)}")
      updated["region"] = normalize_region(raw_region)
    if "poll_interval_s" in payload:
      updated["poll_interval_s"] = clamp_poll_interval(payload.get("poll_interval_s"))

    # Empty secret inputs keep the stored secret so editing VIN/region does not wipe tokens.
    new_secret = str(payload.get("client_secret") or "").strip()
    if new_secret:
      updated["client_secret"] = new_secret
    elif payload.get("clear_client_secret"):
      updated["client_secret"] = ""

    new_refresh = str(payload.get("refresh_token") or "").strip()
    if new_refresh:
      updated["refresh_token"] = new_refresh
      updated["access_token"] = ""
      updated["token_expires_at"] = 0.0
    elif payload.get("clear_refresh_token"):
      updated["refresh_token"] = ""
      updated["access_token"] = ""
      updated["token_expires_at"] = 0.0

    save_config(updated, cfg_p)
    return read_tesla_nav(params, config_path=cfg_p, status_path=st_p)

  if action == "toggle":
    key = str(payload.get("param") or "").strip()
    if key not in TOGGLE_KEYS:
      raise TeslaNavError(f"unknown toggle: {key}")
    if params is None:
      raise TeslaNavError("Params unavailable")
    params.put_bool(key, bool(payload.get("value")))
    return read_tesla_nav(params, config_path=cfg_p, status_path=st_p)

  if action == "test":
    poller = TeslaNavPoller(
      params=params,
      config_path=cfg_p,
      status_path=st_p,
      session=session,
    )
    poller.poll_once(force=True)
    return read_tesla_nav(params, config_path=cfg_p, status_path=st_p)

  if action == "clear_destination":
    if params is not None:
      params.remove("NavDestination")
    return read_tesla_nav(params, config_path=cfg_p, status_path=st_p)

  raise TeslaNavError(f"unknown action: {action}")


def handle_tesla_nav_exchange(
  payload: Any,
  params: Any = None,
  *,
  config_path: Path | str | None = None,
  status_path: Path | str | None = None,
  session: Any = None,
  now: float | None = None,
) -> dict[str, Any]:
  """POST /api/tesla_nav/exchange — exchange OAuth code and auto-discover Tesla VIN(s)."""
  if not isinstance(payload, dict):
    raise TeslaNavError("expected JSON object")

  cfg_p = Path(config_path) if config_path is not None else CONFIG_PATH
  st_p = Path(status_path) if status_path is not None else STATUS_PATH
  cfg = load_config(cfg_p)

  raw_code = str(payload.get("code") or payload.get("callback_url") or "").strip()
  redirect_uri = str(payload.get("redirect_uri") or cfg.get("redirect_uri") or "").strip()
  ok, cfg, err = exchange_auth_code(
    cfg,
    raw_code,
    redirect_uri=redirect_uri,
    session=session,
    now=now,
    config_path=cfg_p,
  )
  if not ok:
    raise TeslaNavError(err)

  veh_ok, vehicles, veh_err = list_vehicles(cfg, session=session)
  selected_vin = str(cfg.get("vin") or "")
  if veh_ok and len(vehicles) == 1:
    selected_vin = vehicles[0]["vin"]
    cfg = dict(cfg)
    cfg["vin"] = selected_vin
    save_config(cfg, cfg_p)

  snap = read_tesla_nav(params, config_path=cfg_p, status_path=st_p)
  snap["vehicles"] = vehicles if veh_ok else []
  snap["vehicle_lookup_error"] = "" if veh_ok else veh_err
  snap["auto_selected_vin"] = selected_vin if (veh_ok and len(vehicles) == 1) else ""
  return snap
