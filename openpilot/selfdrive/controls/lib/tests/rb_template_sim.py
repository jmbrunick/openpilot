"""Closed-loop kinematic sim for the NAP roundabout template (tests and tools/nap replay).

Car: 100 Hz controls. Template output -> openpilot clip_curvature (3.0 m/s^2, 5.0 m/s^3) -> steering angle through the
Pre-AP vehicle model -> opendbc apply_steer_angle_limits_vm at 50 Hz (CarControllerParams) -> panda
steer_angle_cmd_checks_vm (Python port, vehicle_speed - 1 m/s) -> EPAS (first-order lag) -> curvature -> pose.
Roundabout cap (core.cap): while core.cap_active the openpilot, opendbc and panda accel limits are 4.0 (<= 21 mph);
after it ends opendbc clamps before the jerk limit (ring_cap.py) so the wheel never steps.
GNSS: 1 Hz, logged 0.6 s after the position it reports, plus an error stream.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

from openpilot.selfdrive.controls.lib import nap_roundabout_template as rbt
from openpilot.selfdrive.controls.lib.drive_helpers import clip_curvature
from openpilot.selfdrive.mapd.roundabout_map import RingGeometry, latlon_from_xy

DT = 0.01
SR, WB, SF = 15.0, 2.96, -0.0005666           # Pre-AP VehicleModel (tesla_preap_tx.h PREAP_STEERING_PARAMS)
ISO_A = 3.0
AVG_ROLL_A = 9.81 * 0.06
OPENDBC_A = ISO_A + AVG_ROLL_A                 # CarControllerParams MAX_LATERAL_ACCEL (~3.59)
OPENDBC_J = 3.0 + AVG_ROLL_A                   # MAX_LATERAL_JERK (~3.59)
OPENDBC_RATE_DEG = 5.0                         # deg / 20 ms frame
EPAS_TAU = 0.25
GNSS_LATENCY = 0.6


def steer_from_curvature(k: float, v: float) -> float:
  """deg; VehicleModel.get_steer_from_curvature (roll 0)."""
  return math.degrees(k * SR * WB * (1.0 - SF * v * v))


def curvature_from_steer(a_deg: float, v: float) -> float:
  return math.radians(a_deg) / (SR * WB * (1.0 - SF * v * v))


def opendbc_limit(angle: float, last: float, v_raw: float, a_lim: float = OPENDBC_A, j_lim: float = OPENDBC_J) -> float:
  v = max(v_raw, 1.0)
  d = steer_from_curvature(j_lim / (v * v), v) * 0.02
  d = min(d, OPENDBC_RATE_DEG)
  angle = min(max(angle, last - d), last + d)
  amax = steer_from_curvature(a_lim / (v * v), v)
  return min(max(angle, -amax), amax)


def opendbc_limit_accel_first(angle: float, last: float, v_raw: float, a_lim: float, j_lim: float = OPENDBC_J) -> float:
  """opendbc preap/ring_cap.py apply_angle_limits_accel_first (cap on, or releasing back under the stock limit)."""
  v = max(v_raw, 1.0)
  amax = steer_from_curvature(a_lim / (v * v), v)
  angle = min(max(angle, -amax), amax)
  d = min(steer_from_curvature(j_lim / (v * v), v) * 0.02, OPENDBC_RATE_DEG)
  return min(max(angle, last - d), last + d)


def panda_violation(angle: float, last: float, v_min: float, a_lim: float = OPENDBC_A, j_lim: float = OPENDBC_J) -> bool:
  """Port of lateral.h steer_angle_cmd_checks_vm (CAN units 0.1 deg, 50 Hz)."""
  fs = max(v_min - 1.0, 1.0)
  cf = 1.0 / (1.0 - SF * fs * fs) / WB
  def to_deg(k):
    return k * SR / cf * 57.29577951308232
  dmax = int(to_deg(j_lim / (fs * fs)) / 50.0 * 10.0 + 1.0)
  amax = int(to_deg(a_lim / (fs * fs)) * 10.0 + 1.0)
  a, l = int(round(angle * 10.0)), int(round(last * 10.0))
  return a > l + dmax or a < l - dmax or a > amax or a < -amax


def synthetic_ring(radius: float = 20.0, legs_deg=(0.0, 90.0, 180.0, 270.0), ccw: bool = True, lanes: int = 1,
                   rms: float = 0.3, lat: float = 43.0, lon: float = -89.4) -> RingGeometry:
  apps = []
  for d in legs_deg:
    c, s = math.cos(math.radians(d)), math.sin(math.radians(d))
    apps.append([(radius * c, radius * s), ((radius + 80.0) * c, (radius + 80.0) * s)])      # exit (leaves the ring)
    # entry lane (toward the ring), offset to the right of the incoming direction for a CCW ring
    ox, oy = (-s, c) if ccw else (s, -c)
    apps.append([((radius + 150.0) * c + 1.75 * ox, (radius + 150.0) * s + 1.75 * oy),
                 ((radius + 3.0) * c + 1.75 * ox, (radius + 3.0) * s + 1.75 * oy)])
  return RingGeometry(lat=lat, lon=lon, radius_m=radius, rms_m=rms, ccw=ccw, lanes=lanes, coverage_deg=355.0,
                      way_ids=[1001], approaches=apps)


@dataclass
class SimResult:
  t: list = field(default_factory=list)
  x: list = field(default_factory=list)
  y: list = field(default_factory=list)
  v: list = field(default_factory=list)
  k_out: list = field(default_factory=list)       # template output (openpilot sign)
  k_act: list = field(default_factory=list)
  state: list = field(default_factory=list)
  active: list = field(default_factory=list)
  alerts: list = field(default_factory=list)
  reasons: list = field(default_factory=list)
  hold: list = field(default_factory=list)
  angle_cmd: list = field(default_factory=list)
  odbc_clip_frames: int = 0
  odbc_frames: int = 0
  panda_violations: int = 0
  max_out_accel: float = 0.0
  max_out_jerk: float = 0.0
  max_rate_dps: float = 0.0
  cap_frames: int = 0
  max_wheel_accel: float = 0.0

  def states(self) -> list[str]:
    out = []
    for s in self.state:
      n = rbt.STATE_NAMES[s]
      if not out or out[-1] != n:
        out.append(n)
    return out


def run(core: rbt.RoundaboutTemplate, ring: RingGeometry, x0: float, y0: float, psi0: float, duration: float,
        speed_fn, model_fn, blinker_fn=lambda t, x, y, core: False, gnss_err_fn=lambda t: (0.0, 0.0, 1.5),
        driver_fn=lambda t, x, y, core: (False, False), gnss_hz: float = 1.0, a_lim_odbc: float = OPENDBC_A,
        a_lim_op: float = ISO_A, lat_active_fn=lambda t: True) -> SimResult:
  """speed_fn(t, x, y) -> v; model_fn(t, x, y, psi, v) -> openpilot curvature; driver_fn -> (yielded, steering_pressed)."""
  core.set_ring(ring)
  res = SimResult()
  x, y, psi = x0, y0, psi0
  k_act = 0.0
  k_des = 0.0
  angle_last = 0.0
  hist: list[tuple[float, float, float, float]] = []
  next_fix = 0.0
  t = 0.0
  prev_k_out = None
  prev_angle = None
  releasing = False
  n = int(duration / DT)
  for i in range(n):
    t = i * DT
    v = float(speed_fn(t, x, y))
    hist.append((t, x, y, psi))
    if t >= next_fix:
      next_fix += 1.0 / gnss_hz
      t_pos = t - GNSS_LATENCY
      if t_pos >= 0.0:
        j = max(0, min(len(hist) - 1, int(round(t_pos / DT))))
        _, hx, hy, hpsi = hist[j]
        err = gnss_err_fn(t)                        # (east m, north m, horizontalAccuracy[, speedAccuracy])
        ex, ey, hacc = err[:3]
        sacc = list(err)[3] if len(err) > 3 else None
        lat, lon = latlon_from_xy(hx + ex, hy + ey, ring.lat, ring.lon)
        core.gnss(t, lat, lon, math.degrees(hpsi) % 360.0, v, 1.0, hacc, rbt.GPS_LATENCY_S, sacc)
    model_k = float(model_fn(t, x, y, psi, v))
    yielded, pressed = driver_fn(t, x, y, core)
    lat_on = bool(lat_active_fn(t)) and not yielded
    k = core.update(rbt.TemplateInputs(t=t, v=v, yaw_rate=v * k_act, model_k=model_k, lat_active=lat_on,
                                       yielded=yielded, steering_pressed=pressed,
                                       right_blinker=bool(blinker_fn(t, x, y, core))))
    if core.active:
      vv = max(v, 1.0)
      res.max_out_accel = max(res.max_out_accel, abs(k) * vv * vv)
      if prev_k_out is not None:
        res.max_out_jerk = max(res.max_out_jerk, abs(k - prev_k_out) / DT * vv * vv)
      prev_k_out = k
    else:
      prev_k_out = None
    # openpilot clip (accel a_lim_op, jerk 5); the roundabout cap raises it to A_CAP while active
    cap = bool(lat_on and core.cap_active)
    if lat_on:
      if a_lim_op == ISO_A:
        k_des, _ = clip_curvature(v, k_des, k, 0.0, rbt.A_CAP if cap else ISO_A)
      else:
        vv = max(v, 1.0)
        dk = 5.0 / (vv * vv) * DT
        k_des = min(max(k, k_des - dk), k_des + dk)
        k_des = min(max(k_des, -a_lim_op / (vv * vv)), a_lim_op / (vv * vv))
    else:
      k_des = k_act
    # 50 Hz opendbc + panda; angle sign is irrelevant for the limits (symmetric)
    if i % 2 == 0:
      want = steer_from_curvature(k_des, v)
      if lat_on:
        # opendbc (CarControl.ringCapNAP, <= 21 mph) and panda (0x561 bit 0x04 sent first, its own speed <= 21 mph)
        cap_odbc = cap and v <= rbt.CAP_MAX_SPEED_MS
        if cap_odbc or releasing:
          lim = opendbc_limit_accel_first(want, angle_last, v, rbt.A_CAP if cap_odbc else a_lim_odbc, OPENDBC_J)
        else:
          lim = opendbc_limit(want, angle_last, v, a_lim_odbc, OPENDBC_J)
        releasing = abs(lim) > steer_from_curvature(a_lim_odbc / max(v, 1.0) ** 2, v) + 1e-6
        res.odbc_frames += 1
        if cap_odbc:
          res.cap_frames += 1
        if abs(lim - want) > 0.05 and core.active:
          res.odbc_clip_frames += 1
        a_panda = rbt.A_CAP if (cap and v <= rbt.CAP_MAX_SPEED_MS) else a_lim_odbc
        if panda_violation(lim, angle_last, v, a_panda, OPENDBC_J):
          res.panda_violations += 1
        if core.active:
          res.max_wheel_accel = max(res.max_wheel_accel, abs(curvature_from_steer(lim, v)) * v * v)
        if prev_angle is not None and core.active:
          res.max_rate_dps = max(res.max_rate_dps, abs(lim - prev_angle) / 0.02)
        angle_last = lim
      else:
        angle_last = steer_from_curvature(k_act, v)
        releasing = False
      prev_angle = angle_last
    # driver has the wheel: the driver drives model_fn's line
    k_target = curvature_from_steer(angle_last, v) if lat_on else model_k
    k_act += (k_target - k_act) * DT / EPAS_TAU
    psi += v * k_act * DT
    x += v * math.sin(psi) * DT
    y += v * math.cos(psi) * DT
    res.t.append(t)
    res.x.append(x)
    res.y.append(y)
    res.v.append(v)
    res.k_out.append(k)
    res.k_act.append(k_act)
    res.state.append(core.state)
    res.active.append(core.active)
    res.alerts.append(core.alert)
    res.reasons.append(core.reason)
    res.hold.append(core.ring_hold)
    res.angle_cmd.append(angle_last)
  return res


def ring_follower_model(ring: RingGeometry, r_ref_extra: float = 0.0, lag_m: float = 0.0):
  """A stand-in model: follows the outer approach line, then the ring lane circle (openpilot sign)."""
  sense = 1.0 if ring.ccw else -1.0
  R = ring.radius_m

  def fn(t, x, y, psi, v):
    r = math.hypot(x, y)
    radial = (math.sin(psi) * x + math.cos(psi) * y) / max(r, 1e-3)
    if r > R + 4.0 and radial > 0.3:
      return 0.0            # leaving: follow the exit road straight out
    if r > R + 12.0:
      # head for the ring, staying right: aim at the ring tangent point on the right
      tx, ty = -sense * y / r, sense * x / r
      aim_x, aim_y = (R + 1.0) * x / r + 6.0 * tx, (R + 1.0) * y / r + 6.0 * ty
      dx, dy = aim_x - x, aim_y - y
      ang = math.atan2(dx, dy) - psi
      ang = (ang + math.pi) % (2 * math.pi) - math.pi
      d = max(math.hypot(dx, dy), 5.0)
      return 2.0 * math.sin(ang) / d
    from openpilot.selfdrive.controls.lib.roundabout_guide import circle_follow_curvature
    return circle_follow_curvature(x, y, psi, v, R + r_ref_extra, ring.ccw)
  return fn


def exit_model(ring: RingGeometry, target_deg: float, lead_deg: float = 50.0):
  """Stand-in model that circulates, then turns out onto the target exit road once it is lead_deg ahead."""
  base = ring_follower_model(ring)
  sense = 1.0 if ring.ccw else -1.0
  R = ring.radius_m
  c, s_ = math.cos(math.radians(target_deg)), math.sin(math.radians(target_deg))

  def fn(t, x, y, psi, v):
    r = math.hypot(x, y)
    ahead = (sense * (target_deg - math.degrees(math.atan2(y, x)))) % 360.0
    if r < R + 6.0 and (ahead <= lead_deg or ahead > 350.0):
      ax, ay = (R + 30.0) * c, (R + 30.0) * s_
      dx, dy = ax - x, ay - y
      ang = (math.atan2(dx, dy) - psi + math.pi) % (2 * math.pi) - math.pi
      return 2.0 * math.sin(ang) / max(math.hypot(dx, dy), 5.0)
    return base(t, x, y, psi, v)
  return fn


def approach_start(ring: RingGeometry, leg_deg: float = 270.0, dist: float = 110.0) -> tuple[float, float, float]:
  """Start on the entry lane of leg leg_deg, dist m from the ring center, heading at the center."""
  c, s = math.cos(math.radians(leg_deg)), math.sin(math.radians(leg_deg))
  ox, oy = (-s, c) if ring.ccw else (s, -c)
  x, y = dist * c + 1.75 * ox, dist * s + 1.75 * oy
  psi = math.atan2(-c, -s)    # heading toward the center (cw from north)
  return x, y, psi
