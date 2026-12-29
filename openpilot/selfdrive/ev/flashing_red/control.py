"""Planner side: a confirmed flashing red is driven like a stop sign.

One call from the longitudinal planner. Returns the accel command, only ever
lowered (min), plus whether the car should be held at the stop. Uses the
stop-sign regen profile (nap_model_speed.regen_stop_target) toward an estimated
line. The line distance comes from the caller's estimate when it has one, else
it is dead-reckoned from the first confirmation.
"""
from __future__ import annotations

import math

from openpilot.selfdrive.controls.lib.nap_model_speed import (
  A_HANDOFF, regen_stop_target,
)

DEFAULT_LINE_M = 45.0     # if nothing better is known at confirmation
HOLD_BELOW_MS = 0.5


class FlashingRedStop:
  def __init__(self) -> None:
    self.active = False
    self.d_line = math.inf
    self.held = False

  def reset(self) -> None:
    self.active = False
    self.d_line = math.inf
    self.held = False

  def step(self, dt: float, v_ego: float, a_cmd: float, flashing: bool, departed: bool,
           lead_present: bool = False, line_dist_m: float | None = None) -> tuple[float, bool]:
    v = max(0.0, float(v_ego))
    if departed or not flashing:
      if departed or v > 3.0 or not self.held:
        self.reset()
      if departed:
        return float(a_cmd), False
      if not self.held:
        return float(a_cmd), False
    if flashing and not departed:
      if not self.active:
        self.active = True
        self.d_line = float(line_dist_m) if line_dist_m is not None and math.isfinite(line_dist_m) else DEFAULT_LINE_M
      elif line_dist_m is not None and math.isfinite(line_dist_m):
        self.d_line = float(line_dist_m)
    if not self.active:
      return float(a_cmd), False
    self.d_line = max(0.0, self.d_line - v * max(0.0, dt))
    if lead_present:
      # Lead follow owns the gap; still hold once stopped until the brake-release confirmation.
      if v < HOLD_BELOW_MS:
        self.held = True
        return min(float(a_cmd), A_HANDOFF), True
      return float(a_cmd), False
    target = regen_stop_target(v, self.d_line)
    if v < HOLD_BELOW_MS:
      self.held = True
    if self.held:
      return min(float(a_cmd), A_HANDOFF), True
    return min(float(a_cmd), float(target)), v < HOLD_BELOW_MS
