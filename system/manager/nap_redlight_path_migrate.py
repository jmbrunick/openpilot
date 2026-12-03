"""One-time flip of NAPRedLightPathExp to On (new nap-dev default)."""
from __future__ import annotations

PARAM = "NAPRedLightPathExp"
MARKER = "NAPRedLightPathExpDefaultOnMigrated"


def migrate_red_light_path_exp_default_on(params, *, block: bool = True) -> bool:
  """Turn the experiment On once, then leave later manual Off choices alone.

  Changing the key default to On is not enough on a device that already
  stored 0 from the old default. If the marker is missing, write On and
  set the marker. If the marker is already set, do not touch the toggle.
  Returns the resulting NAPRedLightPathExp value.
  """
  try:
    already = bool(params.get_bool(MARKER))
  except Exception:
    already = False
  if already:
    try:
      return bool(params.get_bool(PARAM))
    except Exception:
      return False
  try:
    params.put_bool(PARAM, True, block=block)
    params.put_bool(MARKER, True, block=block)
  except TypeError:
    params.put_bool(PARAM, True)
    params.put_bool(MARKER, True)
  return True
