"""NAP sharp-turn off-tracking guard (steering only, removable).

Problem (Dec 5 2026, route 00000047, 7:46 AM CT): in a right-hand turn at ~24 mph the inside rear
wheel rode up on the curb. The Model S has a 2.96 m wheelbase, and the model's path is for the camera,
~1.9 m ahead of the rear axle, so the rear wheels cut inside that path and the model turns in early
(it was trained on shorter cars). An earlier fork experiment delayed turn-in at all speeds,
including highways, which caused lane drift and is why that approach was removed.

This does the same thing, but only inside a narrow window: the commanded curvature is played back
`tau` seconds late (tau * v is about `SHIFT_M` of road), so the car turns in later and swings wide
by roughly SHIFT_M * sin(turn angle) (about 1 m in a 90 degree intersection turn, open loop; the model's lane keeping pulls
some of it back). A pure time delay is symmetric (left and right turns) and keeps the model's own curvature profile.

Window (all must hold, otherwise tau slews back to 0 and the output is the input, bit for bit):
  speed  : full at or below 11.2 m/s (25 mph), zero at 13.4 m/s (30 mph) and above
  |k|    : zero at or below 0.003 1/m (R = 333 m), full at 0.006 1/m (R = 167 m)
  active : lateral active, no lane change, no driver steering, no cone/roundabout/maneuver override
tau is slewed at 1 s per second (full delay in under 0.2 s, early enough to be in place before the corner tightens),
so entering or leaving the window never steps the steering.

controlsd calls SharpTurnOfftrack.apply(...) once per loop. Disabled: output unchanged.
"""
from __future__ import annotations

import math

PARAM_ENABLED = "NAPSharpTurnOfftrack"   # BOOL, default On

SHIFT_M = 1.2              # road distance the turn-in is delayed by
TAU_MAX_S = 0.25           # cap at low speed
SPEED_FULL_MS = 11.2       # 25 mph
SPEED_ZERO_MS = 13.4       # 30 mph
K_ZERO = 0.003             # 1/m
K_FULL = 0.006
TAU_SLEW_S_PER_S = 1.0
V_FLOOR_MS = 3.0
BUF_S = 0.5
LOOP_DT = 0.01


def speed_weight(v_ego: float) -> float:
  v = float(v_ego)
  if not math.isfinite(v):
    return 0.0
  return min(1.0, max(0.0, (SPEED_ZERO_MS - v) / (SPEED_ZERO_MS - SPEED_FULL_MS)))


def curvature_weight(k: float) -> float:
  a = abs(float(k))
  if not math.isfinite(a):
    return 0.0
  return min(1.0, max(0.0, (a - K_ZERO) / (K_FULL - K_ZERO)))


def target_tau(v_ego: float, k: float, k_out: float = 0.0) -> float:
  """Delay (s) asked for at this speed and curvature. 0 outside the window.

  k_out is the curvature we are currently sending: the delay is held until the delayed copy of the turn has
  also finished, so releasing it never skips the tail of the turn (that would leave the car with extra heading).
  """
  w = speed_weight(v_ego) * max(curvature_weight(k), curvature_weight(k_out))
  if w <= 0.0:
    return 0.0
  return w * min(TAU_MAX_S, SHIFT_M / max(float(v_ego), V_FLOOR_MS))


class SharpTurnOfftrack:
  def __init__(self, params=None) -> None:
    self.params = params
    self.enabled = True
    self.tau = 0.0
    self._buf: list[float] = []   # newest last, one entry per loop
    self._frame = -1
    self._k_out = 0.0

  def _read_params(self) -> None:
    self._frame += 1
    if self.params is None or self._frame % 100:
      return
    try:
      self.enabled = bool(self.params.get_bool(PARAM_ENABLED))
    except Exception:
      self.enabled = True

  def reset(self) -> None:
    self.tau = 0.0
    self._k_out = 0.0
    self._buf.clear()

  def apply(self, k_model: float, v_ego: float, lat_active: bool, blocked: bool = False,
            dt: float = LOOP_DT) -> float:
    self._read_params()
    k_in = float(k_model)
    if not self.enabled or not lat_active or not math.isfinite(k_in):
      self.reset()
      return k_model
    n_max = int(BUF_S / dt) + 2
    self._buf.append(k_in)
    if len(self._buf) > n_max:
      del self._buf[:len(self._buf) - n_max]
    target = 0.0 if blocked else target_tau(v_ego, k_in, self._k_out)
    step = TAU_SLEW_S_PER_S * dt
    self.tau += min(step, max(-step, target - self.tau))
    if self.tau <= 0.0:
      self.tau = 0.0
      self._k_out = k_in
      return k_model
    # sample `tau` seconds ago, linear between loop samples; before the buffer starts, the oldest sample
    pos = self.tau / dt
    i = int(pos)
    frac = pos - i
    last = len(self._buf) - 1
    a = self._buf[max(0, last - i)]
    b = self._buf[max(0, last - i - 1)]
    self._k_out = a + (b - a) * frac
    return self._k_out
