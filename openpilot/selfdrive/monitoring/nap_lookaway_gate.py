"""NAP 2 mph look-away gate. Fixed rule, no param or toggle.

While distracted or looking away, pause those alerts at standstill or
strictly below 2 mph (including creeping at a light, when Tesla
CS.standstill is false). This replaces comma's current ~10 km/h
(_ALERT_MIN_SPEED) exemption for look-away / distraction alerts only,
which is how nap-alpha extended the old standstill pause.

Sleep detection keeps comma's own ~6 mph / 10 km/h low-speed gate in
_update_states. Vision Check is unchanged.

One hook: lookaway_exemption() in DriverMonitoring._update_events, in
place of `lowspeed and _reaching_alert_1`.
"""
from __future__ import annotations

from openpilot.common.constants import CV

LOOKAWAY_GATE_MPH = 2.0
LOOKAWAY_GATE_MS = LOOKAWAY_GATE_MPH * CV.MPH_TO_MS


def lookaway_alerts_paused(standstill, car_speed) -> bool:
  """True when looking-away / distraction alerts must not fire.

  Stock used to pause at CS.standstill before the green prompt. Creeping
  below 2 mph is not standstill on Pre-AP, so OR that in. Strictly below
  2 mph; 2.0 mph itself is above the gate. Standstill still pauses at any
  reported vEgo. Uses magnitude so a slight backward drift also pauses.
  """
  return bool(standstill or abs(float(car_speed)) < LOOKAWAY_GATE_MS)


class LookawayGate:
  """Always on in production. Tests may bind enabled=False to use stock lowspeed."""

  def __init__(self, enabled=True):
    self.enabled = bool(enabled)

  def exemption(self, dm, lowspeed, reaching_alert_1) -> bool:
    if not self.enabled:
      # Stock tests: keep comma's lowspeed flag so they stay meaningful.
      return bool(lowspeed) and bool(reaching_alert_1)
    standstill = bool(getattr(dm, "standstill", False))
    speed = getattr(dm, "car_speed", 0.0)
    return lookaway_alerts_paused(standstill, speed) and bool(reaching_alert_1)


def bind_lookaway_gate(dm, enabled=True) -> LookawayGate:
  gate = LookawayGate(enabled=enabled)
  dm._nap_lookaway_gate = gate
  return gate


def lookaway_exemption(dm, lowspeed, reaching_alert_1) -> bool:
  """The single hook into comma's _update_events."""
  gate = getattr(dm, "_nap_lookaway_gate", None)
  if gate is None:
    gate = LookawayGate(enabled=True)
    dm._nap_lookaway_gate = gate
  return gate.exemption(dm, lowspeed, reaching_alert_1)
