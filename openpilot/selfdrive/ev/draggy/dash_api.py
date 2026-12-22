"""nap_dash Draggy tab API (selfdrive/nap_dash/server.py routes /api/draggy).

GET  /api/draggy                      -> live status, personal bests, run history
POST /api/draggy {"action": "arm"}     -> arm (also cancel / again / dismiss)
POST /api/draggy {"action": "delete", "id": "..."}
POST /api/draggy {"action": "clear"}

nap_dash opens no cereal sockets, so commands go to draghyd as small files in
/data/media/0/ev/draggy_cmd/ and status comes from draghyd's status file.
"""
from __future__ import annotations

from openpilot.selfdrive.ev.draggy import store

ACTIONS = ("arm", "cancel", "again", "dismiss", "delete", "clear")


class DraggyError(ValueError):
  pass


def _enabled(params) -> bool:
  try:
    if params is None or params.get("EVDraggyEnabled") is None:
      return True   # default On
    return bool(params.get_bool("EVDraggyEnabled"))
  except Exception:
    return True


def read_draggy(params=None, base: str | None = None) -> dict:
  runs = store.load_runs(base)
  st = store.read_status(base)
  alive = bool(st) and not st.get("stale", True)
  status = {
    "state": (st or {}).get("state", "idle") if alive else "idle",
    "message": (st or {}).get("message", "") if alive else "",
    "offer": bool((st or {}).get("offer")) if alive else False,
    "elapsed_s": (st or {}).get("elapsed_s", 0.0) if alive else 0.0,
    "speed_ms": (st or {}).get("speed_ms", 0.0) if alive else 0.0,
    "live": (st or {}).get("live") if alive else None,
    "result": (st or {}).get("result") if alive else None,
    "running": alive,
  }
  metric = False
  try:
    metric = bool(params.get_bool("IsMetric")) if params is not None else bool((st or {}).get("metric"))
  except Exception:
    metric = bool((st or {}).get("metric"))
  newest_first = list(reversed(runs))
  return {
    "enabled": _enabled(params),
    "metric": metric,
    "status": status,
    "bests": store.personal_bests(runs),
    "runs": newest_first,
    "count": len(runs),
  }


def handle_draggy(payload: dict, params=None, base: str | None = None) -> dict:
  action = str((payload or {}).get("action") or "").strip().lower()
  if action not in ACTIONS:
    raise DraggyError("unknown action")
  if action == "arm" and not _enabled(params):
    out = read_draggy(params, base)
    out["ok"] = False
    out["reason"] = "disabled"
    return out
  if action == "delete":
    run_id = (payload or {}).get("id")
    if not run_id:
      raise DraggyError("missing run id")
    store.send_command("delete", base, run_id=str(run_id), source="nap_dash")
    # draghyd applies deletes too; if it is not running (offroad) edit the file here.
    st = store.read_status(base)
    if not st or st.get("stale", True):
      store.delete_run(str(run_id), base)
  elif action == "clear":
    st = store.read_status(base)
    store.send_command("clear", base, source="nap_dash")
    if not st or st.get("stale", True):
      store.clear_runs(base)
  else:
    store.send_command(action, base, source="nap_dash")
  out = read_draggy(params, base)
  out["ok"] = True
  out["action"] = action
  return out
