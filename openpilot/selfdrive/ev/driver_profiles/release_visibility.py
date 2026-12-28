"""Settings -> EV visibility filter for per-driver Release Mode (tiny hook target for nap.py).

Reads two runtime params published by driver_profilesd:
  EVActiveDriverReleaseMode   "1" while the active driver has Release Mode on
  EVDriverProfileHiddenToggles comma-separated alpha-only param keys to hide
and hides/shows the matching Settings -> EV controls with set_visible().
When Release Mode is inactive every control is shown exactly as before.
"""
from __future__ import annotations

from typing import Any

# param key -> attribute path on the NAPLayout instance
CONTROL_ATTRS: dict[str, str] = {
  "EVNavTurnSlowEnabled": "_toggle_map.EVNavTurnSlowEnabled",
  "EVWiperSpeed": "_wiper_buttons",
  "EVWiperSensitivity": "_wiper_sens_buttons",
  "EVHighLowBeam": "_beam_buttons",
  "EVCoopBraking": "_speed_following_page._coop_braking",
  "EVUphillRollbackHold": "_speed_following_page._uphill_rollback_hold",
  "EVLatHandoffMode": "_steering_page._lat_handoff_mode",
}


def _decode(raw: Any) -> str:
  if raw is None:
    return ""
  if isinstance(raw, (bytes, bytearray)):
    return bytes(raw).decode("utf-8", errors="ignore")
  return str(raw)


def hidden_keys(params: Any) -> set[str]:
  try:
    if not params.get_bool("EVDriverProfilesEnabled") or not params.get_bool("EVActiveDriverReleaseMode"):
      return set()
    raw = _decode(params.get("EVDriverProfileHiddenToggles"))
  except Exception:
    return set()
  return {k.strip() for k in raw.split(",") if k.strip()}


def _resolve(layout: Any, path: str) -> Any:
  if path.startswith("_toggle_map."):
    return getattr(layout, "_toggle_map", {}).get(path.split(".", 1)[1])
  obj = layout
  for part in path.split("."):
    obj = getattr(obj, part, None)
    if obj is None:
      return None
  return obj


def apply_release_visibility(layout: Any) -> None:
  params = getattr(layout, "_params", None)
  if params is None:
    return
  hidden = hidden_keys(params)
  state = getattr(layout, "_ev_release_visibility_state", None)
  if state is None:
    state = {}
    layout._ev_release_visibility_state = state
  for key, path in CONTROL_ATTRS.items():
    want_visible = key not in hidden
    if state.get(key, True) == want_visible:
      continue  # no change (and never touch controls we did not hide)
    item = _resolve(layout, path)
    if item is None or not hasattr(item, "set_visible"):
      continue
    try:
      item.set_visible(want_visible)
      state[key] = want_visible
    except Exception:
      pass
