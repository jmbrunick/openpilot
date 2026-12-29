"""Flashing yellow: cancel only stops and slowdowns caused by the model or a yellow light."""

from __future__ import annotations


def verify_flashing_yellow(b, x, a_need: float, node_ok: bool) -> bool:
  """Update verification. True when the flashing-yellow rule handled this step."""
  from openpilot.selfdrive.controls.lib import nap_model_speed as n

  fresh = int(x.ans_req) == b.v_req and float(x.ans_age) <= n.ANSWER_STALE_S
  rejected_yellow = b.v_state == n.VERIFY_REJECTED and b.v_why == "flashing_yellow"
  if not x.flashing_yellow and not rejected_yellow:
    return False

  protected = (b.v_state == n.VERIFY_LIGHT and b.v_why != "yellow") or b.v_state == n.VERIFY_SIGN or (b.v_state == n.VERIFY_MAP and b.v_kind == n.NODE_STOP)
  if protected:
    return False

  light = int(x.ans_light)
  if fresh and light == n.LIGHT_RED:
    b.v_state, b.v_why = (n.VERIFY_LIGHT, "red") if a_need <= n.A_VERIFY_MAX else (n.VERIFY_REJECTED, "late_red")
  elif fresh and bool(x.ans_stop_sign) and light != n.LIGHT_GREEN:
    b.v_state, b.v_why = (n.VERIFY_SIGN, "stop_sign") if a_need <= n.A_VERIFY_MAX else (n.VERIFY_REJECTED, "late_sign")
  elif node_ok and x.node_kind == n.NODE_STOP and b.cons_t >= n.CONSIST_S:
    b.v_state, b.v_why, b.v_kind = n.VERIFY_MAP, "map", x.node_kind
  elif not x.flashing_yellow and fresh and light == n.LIGHT_YELLOW:
    # The flashing indication ended; a later yellow is handled by the normal solid-yellow rule.
    b.v_state, b.v_why = n.VERIFY_PENDING, "pending"
    return False
  elif x.flashing_yellow or rejected_yellow:
    b.v_state, b.v_why, b.v_kind = n.VERIFY_REJECTED, "flashing_yellow", None
    clear_stop(b)
  return True


def clear_stop(b) -> None:
  b.stopping = False
  b.stopped = False
  b.stop_kind = None
  b.unconfirmed_t = 0.0


def ignore_yellow(b, x) -> bool:
  from openpilot.selfdrive.controls.lib import nap_model_speed as n

  if b.v_state == n.VERIFY_REJECTED and b.v_why == "flashing_yellow":
    return True
  return bool(x.flashing_yellow) and b.v_state not in n.VERIFIED
