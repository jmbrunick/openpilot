"""Config and live status persistence for Tesla MCU2 Fleet API navigation sync.

Credentials and OAuth tokens are stored with 0600 permissions via atomic
write-and-replace and are never logged or returned unmasked by API helpers.
"""
from __future__ import annotations

import json
import os
import tempfile
from pathlib import Path
from typing import Any

CONFIG_PATH = Path("/data/media/0/ev/tesla_nav_config.json")
STATUS_PATH = Path("/data/media/0/ev/tesla_nav_status.json")

TOKEN_URL = "https://fleet-auth.prd.vn.cloud.tesla.com/oauth2/v3/token"

REGION_HOSTS: dict[str, str] = {
  "na": "https://fleet-api.prd.na.vn.cloud.tesla.com",
  "eu": "https://fleet-api.prd.eu.vn.cloud.tesla.com",
  "cn": "https://fleet-api.prd.cn.vn.cloud.tesla.cn",
}

POLL_INTERVAL_DEFAULT_S = 20
POLL_INTERVAL_MIN_S = 10
POLL_INTERVAL_MAX_S = 60

SECRET_KEYS = ("client_secret", "refresh_token", "access_token")


VIN_LENGTH = 17
_VIN_RE = None


def clean_vin(value: Any) -> str:
  """Return a valid 17-character uppercase VIN, or "" (empty / all zeros / malformed)."""
  global _VIN_RE
  if value is None:
    return ""
  if isinstance(value, (bytes, bytearray)):
    value = bytes(value).decode("ascii", errors="ignore")
  vin = str(value).strip().strip("\x00").upper()
  if len(vin) != VIN_LENGTH or vin == "0" * VIN_LENGTH:
    return ""
  if _VIN_RE is None:
    import re
    _VIN_RE = re.compile(r"[A-HJ-NPR-Z0-9]{17}")  # same rule as opendbc VIN_RE
  return vin if _VIN_RE.fullmatch(vin) else ""


def _car_params_vin(raw: Any) -> str:
  if raw is None:
    return ""
  if hasattr(raw, "carVin"):
    return clean_vin(raw.carVin)
  if not isinstance(raw, (bytes, bytearray)) or not raw:
    return ""
  data = bytes(raw)
  try:
    from opendbc.car.structs import car
    with car.CarParams.from_bytes(data) as cp:
      return clean_vin(cp.carVin)
  except Exception:
    pass
  try:
    import openpilot.cereal.messaging as messaging
    from opendbc.car.structs import car
    return clean_vin(messaging.log_from_bytes(data, car.CarParams).carVin)
  except Exception:
    return ""


def read_car_vin(params: Any) -> str:
  """This car's VIN as read from CAN by openpilot (CarParamsPersistent, then CarParams)."""
  if params is None:
    return ""
  for key in ("CarParamsPersistent", "CarParams"):
    try:
      raw = params.get(key)
    except Exception:
      continue
    vin = _car_params_vin(raw)
    if vin:
      return vin
  return ""


def clamp_poll_interval(value: Any) -> int:
  try:
    iv = int(round(float(value)))
  except (TypeError, ValueError):
    iv = POLL_INTERVAL_DEFAULT_S
  return max(POLL_INTERVAL_MIN_S, min(POLL_INTERVAL_MAX_S, iv))


def normalize_region(value: Any) -> str:
  r = str(value or "na").strip().lower()
  return r if r in REGION_HOSTS else "na"


def fleet_api_host(region: Any) -> str:
  return REGION_HOSTS[normalize_region(region)]


def default_config() -> dict[str, Any]:
  return {
    "client_id": "",
    "client_secret": "",
    "redirect_uri": "",
    "refresh_token": "",
    "access_token": "",
    "token_expires_at": 0.0,
    "vin": "",
    "region": "na",
    "poll_interval_s": POLL_INTERVAL_DEFAULT_S,
  }


def normalize_config(raw: dict[str, Any] | None) -> dict[str, Any]:
  cfg = default_config()
  if not isinstance(raw, dict):
    return cfg
  cfg["client_id"] = str(raw.get("client_id") or "").strip()
  cfg["client_secret"] = str(raw.get("client_secret") or "").strip()
  cfg["redirect_uri"] = str(raw.get("redirect_uri") or "").strip()
  cfg["refresh_token"] = str(raw.get("refresh_token") or "").strip()
  cfg["access_token"] = str(raw.get("access_token") or "").strip()
  try:
    cfg["token_expires_at"] = float(raw.get("token_expires_at") or 0.0)
  except (TypeError, ValueError):
    cfg["token_expires_at"] = 0.0
  cfg["vin"] = str(raw.get("vin") or "").strip().upper()
  cfg["region"] = normalize_region(raw.get("region"))
  cfg["poll_interval_s"] = clamp_poll_interval(raw.get("poll_interval_s", POLL_INTERVAL_DEFAULT_S))
  return cfg


def is_configured(cfg: dict[str, Any]) -> bool:
  return bool(cfg.get("client_id") and cfg.get("refresh_token") and cfg.get("vin"))


def _mask_secret(val: str) -> str:
  if not val:
    return ""
  if len(val) <= 4:
    return "••••"
  return f"••••{val[-4:]}"


def mask_config(cfg: dict[str, Any]) -> dict[str, Any]:
  """Return a UI-safe config snapshot with all secrets masked."""
  norm = normalize_config(cfg)
  return {
    "client_id": norm["client_id"],
    "redirect_uri": norm["redirect_uri"],
    "has_client_secret": bool(norm["client_secret"]),
    "client_secret_masked": _mask_secret(norm["client_secret"]),
    "has_refresh_token": bool(norm["refresh_token"]),
    "refresh_token_masked": _mask_secret(norm["refresh_token"]),
    "has_access_token": bool(norm["access_token"]),
    "token_expires_at": norm["token_expires_at"],
    "vin": norm["vin"],
    "region": norm["region"],
    "poll_interval_s": norm["poll_interval_s"],
    "configured": is_configured(norm),
  }


def _atomic_write_json(path: Path, data: dict[str, Any], mode: int = 0o600) -> None:
  path = Path(path)
  path.parent.mkdir(parents=True, exist_ok=True)
  fd, tmp_name = tempfile.mkstemp(prefix=f".{path.name}.", dir=str(path.parent))
  try:
    os.fchmod(fd, mode)
    with os.fdopen(fd, "w", encoding="utf-8") as f:
      json.dump(data, f, indent=2, sort_keys=True)
      f.flush()
      os.fsync(f.fileno())
    os.replace(tmp_name, path)
    os.chmod(path, mode)
  except Exception:
    try:
      os.unlink(tmp_name)
    except OSError:
      pass
    raise


def load_config(path: Path | str | None = None) -> dict[str, Any]:
  p = Path(path) if path is not None else CONFIG_PATH
  if not p.is_file():
    return default_config()
  try:
    raw = json.loads(p.read_text(encoding="utf-8"))
  except (OSError, ValueError):
    return default_config()
  return normalize_config(raw)


def save_config(cfg: dict[str, Any], path: Path | str | None = None) -> dict[str, Any]:
  p = Path(path) if path is not None else CONFIG_PATH
  norm = normalize_config(cfg)
  _atomic_write_json(p, norm, mode=0o600)
  return norm


def default_status() -> dict[str, Any]:
  return {
    "state": "idle",
    "destination": "",
    "latitude": None,
    "longitude": None,
    "miles_to_arrival": None,
    "minutes_to_arrival": None,
    "last_poll_ts": 0.0,
    "last_success_ts": 0.0,
    "api_calls": 0,
    "last_error": "",
    "backoff_s": 0.0,
  }


def load_status(path: Path | str | None = None) -> dict[str, Any]:
  p = Path(path) if path is not None else STATUS_PATH
  if not p.is_file():
    return default_status()
  try:
    raw = json.loads(p.read_text(encoding="utf-8"))
  except (OSError, ValueError):
    return default_status()
  out = default_status()
  if isinstance(raw, dict):
    out.update(raw)
  return out


def save_status(status: dict[str, Any], path: Path | str | None = None) -> dict[str, Any]:
  p = Path(path) if path is not None else STATUS_PATH
  out = default_status()
  out.update(status)
  _atomic_write_json(p, out, mode=0o644)
  return out
