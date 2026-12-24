"""Tesla Nav Sync onboarding state logic (no UI imports, unit-testable).

The "Tesla MCU2 Nav Sync" toggle drives setup; there is no separate setup button.
  * First offroad boot while unconfigured and never prompted: one Yes/No prompt.
    Either answer marks EVTeslaNavSetupPrompted so it never nags again.
  * Turning the toggle On later while unconfigured opens the QR setup screen.
  * Leaving setup unconfigured always leaves EVTeslaNavEnabled Off.
  * "I've Finished Setup" only turns the sync (and Navigation) On once
    is_configured() is true.
"""
from __future__ import annotations

import ipaddress
import os
import socket
import struct
from pathlib import Path
from typing import Any

from openpilot.selfdrive.ev.tesla_nav.config import CONFIG_PATH, is_configured, load_config

SYNC_PARAM = "EVTeslaNavEnabled"
PROMPTED_PARAM = "EVTeslaNavSetupPrompted"
NAV_PARAM = "NavigationEnabled"

HOTSPOT_IP = "100.99.9.1"
TAB_FRAGMENT = "#tesla-nav"
WIFI_IFACES = ("wlan0",)

FIRST_RUN_TITLE = "Set up Tesla Nav Sync?"
FIRST_RUN_TEXT = (
  "Set up Tesla Nav Sync?\n\n" +
  "It links your Tesla's navigation route so the car slows for turns and exits. " +
  "All data goes straight from Tesla to your comma."
)
QR_TITLE = "Set up Tesla Nav Sync"
QR_INSTRUCTIONS = (
  "Scan with your phone (on the comma's Wi-Fi or hotspot), or open the address " +
  "below. Sign in with Tesla on the Tesla Nav page, then tap I've Finished Setup."
)
NOT_FINISHED_HINT = "Not set up yet. Finish the steps on your phone first, then tap I've Finished Setup again."
FINISHED_TEXT = "Tesla Nav Sync is set up and turned on."


def backup_settings(params: Any) -> None:
  """Mirror the Tesla Nav toggles to /data/media/0/ev/settings_backup.json right away."""
  try:
    from openpilot.selfdrive.ev.settings_backup import save_ev_settings_backup
    save_ev_settings_backup(params)
  except Exception:
    pass


def configured(config_path: Path | str | None = None) -> bool:
  try:
    return is_configured(load_config(config_path if config_path is not None else CONFIG_PATH))
  except Exception:
    return False


def _get_bool(params: Any, key: str) -> bool:
  try:
    return bool(params.get_bool(key))
  except Exception:
    return False


def should_show_first_run_prompt(params: Any, *, started: bool, config_path: Path | str | None = None) -> bool:
  """One-time offroad prompt: unconfigured and never answered before."""
  if started:
    return False
  if _get_bool(params, PROMPTED_PARAM):
    return False
  return not configured(config_path)


def answer_first_run_prompt(params: Any, accepted: bool) -> bool:
  """Record the answer (never ask again). Returns True if the QR setup should open."""
  params.put_bool(PROMPTED_PARAM, True)
  backup_settings(params)
  if not accepted:
    params.put_bool(SYNC_PARAM, False)
    return False
  return True


def toggle_needs_setup(params: Any, requested_on: bool, *, config_path: Path | str | None = None) -> bool:
  """True when the user turned Tesla MCU2 Nav Sync On but setup is not done."""
  if not requested_on:
    return False
  # Turning it on by hand also counts as having seen setup, so the first-run
  # prompt will not appear afterwards.
  try:
    params.put_bool(PROMPTED_PARAM, True)
  except Exception:
    pass
  backup_settings(params)
  return not configured(config_path)


def cancel_setup(params: Any) -> None:
  params.put_bool(SYNC_PARAM, False)
  backup_settings(params)


def finish_setup(params: Any, *, config_path: Path | str | None = None) -> bool:
  """Re-check setup. On success turn sync + Navigation on and return True."""
  if not configured(config_path):
    return False
  params.put_bool(SYNC_PARAM, True)
  params.put_bool(NAV_PARAM, True)
  backup_settings(params)
  return True


def _iface_ipv4(iface: str) -> str:
  try:
    import fcntl
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
      packed = struct.pack("256s", iface.encode()[:15])
      return socket.inet_ntoa(fcntl.ioctl(sock.fileno(), 0x8915, packed)[20:24])  # SIOCGIFADDR
    finally:
      sock.close()
  except Exception:
    return ""


def _usable_ip(ip: str) -> bool:
  try:
    addr = ipaddress.IPv4Address(ip)
  except ValueError:
    return False
  return not (addr.is_loopback or addr.is_unspecified or addr.is_link_local)


DASH_PORTS = (80, 7070)
DASH_PORT_FILE = "/tmp/nap_dash_port"
# nap_dash runs as the non-root "comma" user on the comma 3X, so it normally
# cannot bind port 80 and falls back to 7070.
DASH_FALLBACK_PORT = 7070


def _recorded_dash_port(path: str | None = None) -> int | None:
  try:
    target = path or os.environ.get("NAP_DASH_PORT_FILE", DASH_PORT_FILE)
    port = int(Path(target).read_text().strip())
  except Exception:
    return None
  return port if 0 < port < 65536 else None


def _port_listening(port: int, host: str = "127.0.0.1", timeout: float = 0.2) -> bool:
  try:
    with socket.create_connection((host, int(port)), timeout=timeout):
      return True
  except OSError:
    return False


def detect_dash_port(port_file: str | None = None, probe=None) -> int:
  """Return the port nap_dash is actually serving on (80 or 7070).

  Prefers the port nap_dash recorded when it bound, confirmed by a quick local
  TCP probe; otherwise probes 80 then 7070. If nothing answers (nap_dash not
  running yet), uses the recorded port, else 7070.
  """
  probe = _port_listening if probe is None else probe
  recorded = _recorded_dash_port(port_file)
  candidates: list[int] = []
  for port in ([recorded] if recorded is not None else []) + list(DASH_PORTS):
    if port not in candidates:
      candidates.append(port)
  for port in candidates:
    try:
      if probe(port):
        return port
    except Exception:
      continue
  return recorded if recorded is not None else DASH_FALLBACK_PORT


def setup_url(wifi_ip: str | None = None, *, port: int | None = None) -> str:
  """nap_dash Tesla Nav tab URL: active Wi-Fi/hotspot IP, else 100.99.9.1."""
  ip = wifi_ip if wifi_ip is not None else next((a for a in (_iface_ipv4(i) for i in WIFI_IFACES) if a), "")
  if not _usable_ip(ip):
    ip = HOTSPOT_IP
  host = ip if not port or port == 80 else f"{ip}:{int(port)}"
  return f"http://{host}/{TAB_FRAGMENT}"
