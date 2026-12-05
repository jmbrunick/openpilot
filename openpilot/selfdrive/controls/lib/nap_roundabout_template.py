"""NAP Roundabout Template steering (Pre-AP, NAPRoundaboutTemplate, default On on nap-alpha).

Steers a mapped single-lane roundabout the way Justin drives it. Steering only: no longitudinal change.

Template: 103 of his own passes, 19 rings, Sep 18 - Dec 2 2026 (rb_template analysis). Curvature against arc length s from
the yield line (outer ring edge), circulation side positive (left on a CCW ring):
  * approach deflection away from the island: 0 at -22.7 m, ramp to -0.0335 at -10.7 m, hold
  * reversal ramp at 0.0060 /m^2, crossing zero +5 m past the yield line, up to an apex of 1.15 / R
  * decay (8 m) to the circulating curvature 1 / R, map-position feedback around the lane circle
  * exit: ramp down at 0.0037 /m^2 so the curvature crosses zero 4 m before the exit leg, small -0.0047 tail
  * blinker at entry (exit 1): right-turn template (-0.050 peak at -2 m, ~92 deg of heading)
The template is corrected by the map position (circle follow around R) and blended 70/30 with the model.

Activation (all at the commit point s = -22.7 m, otherwise REFUSED for this ring, before entry):
  mapped ring 12-30 m radius, single lane (lanes <= 1), fit rms <= 2 m, coverage >= 270 deg, at least one exit;
  GNSS fix < 1.5 s old with horizontal accuracy < 5 m, pose initialized with >= 3 good fixes and residual <= 2.5 m
  (the 3X's qcom GNSS never fills horizontalAccuracy: qcomgpsd.py leaves it 0, every Dec 2 fix reads 0. When it is 0
  the accuracy is taken as 2x the measured GNSS-vs-odometry residual, and speedAccuracy must be <= 1.5 m/s);
  OP lateral engaged and no takeover (yield / steeringPressed / lat off / lane change) since arming at 60 m;
  speed <= sqrt(3.0 * R / 1.15) + 1 mph (17.2 mph at R = 20); template within 1.5 m of the model at 1 s.
Exits: no blinker = keep circulating; right blinker = the next exit whose leg is >= 25 m of arc ahead (else the one after);
right blinker at entry = exit 1. Blinker off before the exit ramp starts = keep circulating.
Cap: chime at 360 deg or 15 s on the ring, alert + hand back to the model at 450 deg or 20 s.
Hand back (with alert) on: speed > gate + 2 mph, GNSS stale / accuracy > 8 m, pose residual > 2.5 m, lane change,
model disagreement > 1.5 m at 1 s for 0.3 s. A driver takeover (handoff yield / lat off) ends the template for this ring and
holds the yield (no automatic resume) until 20 m past the exit (ring_hold -> DriverLateralHandoff; see the lat_yield
INFERENCE CONTRACT: a longer yield only).

Curvature returned is openpilot's (positive = right). Pure core + one controlsd wrapper; replayable without cereal.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

from openpilot.selfdrive.controls.lib import roundabout_ring_hold as RH
from openpilot.selfdrive.controls.lib.roundabout_guide import (
  BIAS_GAIN, BIAS_MAX_M, GPS_EXT_LATENCY_S, GPS_LATENCY_S, PoseTracker, circle_follow_curvature, map_match_offset)
from openpilot.selfdrive.mapd.roundabout_map import RingGeometry

PARAM_ROUNDABOUT_TEMPLATE = "NAPRoundaboutTemplate"
PARAM_ROUNDABOUT_CAP20 = "NAPRoundaboutCap20"
MPH = 0.44704

# --- Justin's template (circulation side positive) -----------------------------------------------------------------
T_KER = -0.0335          # 1/m approach deflection away from the island
T_DER = -10.7            # m before the yield line where it peaks
T_ER_RAMP_M = 12.0
T_C_IN = 0.0060          # 1/m^2 reversal ramp
T_SREV = 5.0             # m past the yield line where the reversal crosses zero
T_APEX_KR = 1.15         # apex curvature x R
T_APEX_DECAY_M = 8.0
T_C_OUT = 0.0037         # 1/m^2 exit ramp
T_EXIT_ZERO_BEFORE_LEG_M = 4.0   # exit ramp crosses zero this far (arc) before the exit leg
T_KXR = -0.0047          # exit tail
T_KXR_DECAY_M = 15.0
# exit 1 (right turn): -0.050 at -2 m, ramps 0.0031 /m^2
T_R1_K = -0.050
T_R1_START = -18.0
T_R1_PEAK = -2.0
T_R1_HOLD_END = 14.0
T_R1_END = 30.0
S_START = T_DER - T_ER_RAMP_M    # commit point (-22.7 m)

# --- gates --------------------------------------------------------------------------------------------------------
R_MIN, R_MAX = 12.0, 30.0
RMS_MAX = 2.0
COVERAGE_MIN = 270.0
HACC_MAX = 5.0
HACC_RESID_K = 2.0       # qcom (no horizontalAccuracy): accuracy ~ 2 x the GNSS-vs-odometry residual (~95 % radius)
SPEED_ACC_MAX = 1.5      # m/s, qcom speedAccuracy above this = poor fix
HACC_ABORT = 8.0
FIX_MAX_AGE_S = 1.5
FIX_ABORT_AGE_S = 2.5
POSE_GOOD_FIXES = 3
POSE_RESID_MAX = 2.5
A_GATE = 3.0             # m/s^2 used for the speed gate (openpilot clip_curvature without roll)
GATE_MARGIN_MS = 1.0 * MPH
ABORT_MARGIN_MS = 2.0 * MPH
ARM_M = 60.0             # arm (start watching for takeovers) this far from the ring edge
LEAVE_M = 60.0

# --- control ------------------------------------------------------------------------------------------------------
W_MAX = 0.7              # template share; the model keeps 0.3
W_RATE = 1.0             # 1/s
A_LIM = 3.0              # m/s^2 own accel limit (stock openpilot)
# Roundabout cap (NAPRoundaboutCap20): while the template steers at <= 21 mph the lateral accel limit is 4.0 m/s^2 in
# openpilot, opendbc (CarControl.ringCapNAP) and panda (0x561 bit 0x04 + its own speed). 4.0 = 20 mph on a 20 m ring
# centerline (8.94^2 / 20). The speed gate then uses the centerline (1/R), not his 1.15/R entry apex.
A_CAP = 4.0
CAP_MAX_SPEED_MS = 21.0 * MPH       # the cap (and panda's) speed bound
CAP_GATE_MAX_MS = 20.5 * MPH        # highest gate with the cap; the abort (+1 mph) stays at the 21 mph bound
J_LIM = 3.4              # m/s^3 own jerk limit (< 3.588 opendbc / panda)
RATE_LIM_DPS = 150.0     # deg/s steering-wheel rate cap (his passes peak ~140 deg/s with no EPAS fault; stock 250)
SR, WB, SLIP = 15.0, 2.96, -0.0005666   # Pre-AP vehicle model (tesla_preap_tx.h PREAP_STEERING_PARAMS)
FB_MAX = 0.015           # 1/m map-feedback clamp
FB_FADE_M = 6.0
DISAGREE_M = 1.5
DISAGREE_T_S = 1.0
DISAGREE_HOLD_S = 0.3
EXIT_MIN_AHEAD_M = 25.0
EXIT_LEG_SKIP_DEG = 15.0  # a leg this close behind / beside the car is not "next"
EXIT1_SHARP_DEG = 75.0    # blinker at entry and the first exit is within this much ring angle: right-turn template
EXIT1_SKIP_DEG = -3.0     # exit 1 is measured from the projected entry point; a leg up to 3 deg behind it still counts
EXIT1_DECIDE_S = -4.0     # exit 1 is picked here, from the projected entry point (the approach and right-turn
                          # templates differ by < 0.005 /m before this; earlier projections miss the entry by > 10 deg)
EXIT1_TURN_DEG = 55.0     # exit 1 needs this much heading change toward the outside: right-turn template, else ring template
EXIT1_OWN_ROAD_DEG = 135.0  # an exit road pointing back where the car came from is its own approach road, not exit 1
HANDBACK_AFTER_EXIT_M = 3.0    # start the 1 s hand-back blend this far past the exit edge (the model has the road)
RING_HOLD_PAST_EXIT_M = 20.0   # takeover: no automatic resume until this far past the exit (ring edge)
TAKEN_MAX_S = 60.0       # safety valve for the hold when the pose is lost
LAP_CHIME_DEG, LAP_CHIME_S = 360.0, 15.0
LAP_CAP_DEG, LAP_CAP_S = 450.0, 20.0
BLINKER_HOLD_S = 0.8     # the lamp flashes; treat it as on this long after the last on sample
ALERT_HOLD_S = 3.0

IDLE, ARMED, ACTIVE, EXITING, HANDBACK, REFUSED, TAKEN, DONE = range(8)
STATE_NAMES = ("idle", "armed", "active", "exiting", "handback", "refused", "taken", "done")
ALERT_NONE, ALERT_LAP, ALERT_HANDBACK, ALERT_REFUSED = range(4)


def ring_half_width(ring: RingGeometry) -> float:
  """Single-lane (or unknown) ring: ~5.5 m circulating width."""
  return 2.75 if int(ring.lanes or 0) <= 1 else ring.half_width_m


def v_gate(radius_m: float, a_lat: float = A_GATE) -> float:
  """Highest approach speed for which Justin's apex (1.15 / R) fits a_lat, plus 1 mph."""
  return math.sqrt(max(a_lat, 0.0) * max(radius_m, 1.0) / T_APEX_KR) + GATE_MARGIN_MS


def v_gate_cap(radius_m: float) -> float:
  """Gate with the roundabout cap: 4.0 m/s^2 on the ring centerline, plus 1 mph, at most 20.5 mph."""
  return min(math.sqrt(A_CAP * max(radius_m, 1.0)) + GATE_MARGIN_MS, CAP_GATE_MAX_MS)


def ring_gate_reason(ring: RingGeometry | None) -> str:
  if ring is None:
    return "no_ring"
  if not (R_MIN <= ring.radius_m <= R_MAX):
    return "radius"
  if int(ring.lanes or 0) > 1:
    return "multi_lane"
  if ring.rms_m > RMS_MAX:
    return "map_fit"
  if ring.coverage_deg < COVERAGE_MIN:
    return "map_coverage"
  if not RH.exit_angles(ring):
    return "no_exits"
  return ""


def template_k(s: float, radius_m: float, s_zero: float | None = None, exit1: bool = False) -> float:
  """Justin's curvature (1/m, circulation side positive) at arc length s (m) from the yield line.

  s_zero: arc position where the exit ramp crosses zero (None = keep circulating). exit1: right-turn template.
  """
  if exit1:
    if s <= T_R1_START or s >= T_R1_END:
      return 0.0
    if s < T_R1_PEAK:
      return T_R1_K * (s - T_R1_START) / (T_R1_PEAK - T_R1_START)
    if s <= T_R1_HOLD_END:
      return T_R1_K
    return T_R1_K * (T_R1_END - s) / (T_R1_END - T_R1_HOLD_END)
  kc = 1.0 / radius_m
  kpk = T_APEX_KR / radius_m
  if s < T_DER - T_ER_RAMP_M:
    k = 0.0
  elif s < T_DER:
    k = T_KER * (s - (T_DER - T_ER_RAMP_M)) / T_ER_RAMP_M
  else:
    k = T_KER
  srev0 = T_SREV + T_KER / T_C_IN
  if s >= srev0:
    k = min(T_KER + T_C_IN * (s - srev0), kpk)
  spk = srev0 + (kpk - T_KER) / T_C_IN
  if s > spk:
    k = kc + (kpk - kc) * math.exp(-(s - spk) / T_APEX_DECAY_M)
  if s_zero is not None:
    ramp0 = s_zero - kc / T_C_OUT
    if s > ramp0:
      k = min(k, kc - T_C_OUT * (s - ramp0))
    if s > s_zero:
      k = max(k, T_KXR * math.exp(-(s - s_zero) / T_KXR_DECAY_M))
  return k


def exit_ramp_start(s_zero: float, radius_m: float) -> float:
  return s_zero - (1.0 / radius_m) / T_C_OUT


def lateral_gap_m(k_a: float, k_b: float, v: float, t_s: float = DISAGREE_T_S) -> float:
  """Lateral separation of two constant-curvature paths after t_s (small angle)."""
  d = max(v, 0.0) * t_s
  return 0.5 * abs(k_a - k_b) * d * d


def exit_legs(ring: RingGeometry | None) -> list[tuple[float, float]]:
  """(polar angle deg, road heading rad cw from north) of each exit branch, as roundabout_ring_hold.exit_angles."""
  out: list[tuple[float, float]] = []
  if ring is None:
    return out
  for a in ring.approaches:
    if len(a) < 2:
      continue
    x0, y0 = a[0]
    x1, y1 = a[-1]
    if abs(math.hypot(x0, y0) - ring.radius_m) > RH.EXIT_ON_RING_M or abs(math.hypot(x1, y1) - ring.radius_m) <= RH.EXIT_ON_RING_M:
      continue
    deg = math.degrees(math.atan2(y0, x0)) % 360.0
    if all(abs(RH._wrap_deg(deg - o[0])) > RH.EXIT_MERGE_DEG for o in out):
      out.append((deg, math.atan2(x1 - x0, y1 - y0)))
  return sorted(out)


def first_exit(theta_entry: float, psi: float, sense: float, legs: list[tuple[float, float]], r_arc: float):
  """Exit 1 from the projected entry point: (arc m, turn deg toward the outside) or None.

  Legs from 3 deg behind the entry point count (a right-turn exit attaches right next to it); a leg whose road points
  back the way the car came is the car's own road and is skipped.
  """
  best = None
  for deg, hd in legs:
    a = RH.ahead_deg(theta_entry, sense, deg)
    if a < EXIT1_SKIP_DEG:
      a += 360.0
    turn = sense * math.degrees((hd - psi + math.pi) % (2.0 * math.pi) - math.pi)
    if abs(turn) > EXIT1_OWN_ROAD_DEG:
      continue
    if best is None or a < best[0]:
      best = (a, turn)
  if best is None:
    return None
  return math.radians(max(best[0], 0.0)) * r_arc, best[1]


def projected_entry_theta(x: float, y: float, psi: float, ro: float) -> float:
  """Polar angle where the current heading meets the ring's outer edge (current angle if inside / not heading in)."""
  hx, hy = math.sin(psi), math.cos(psi)
  b = x * hx + y * hy
  c = x * x + y * y - ro * ro
  disc = b * b - c
  if c <= 0.0 or disc < 0.0 or b > 0.0:
    return math.atan2(y, x)
  tt = -b - math.sqrt(disc)
  return math.atan2(y + tt * hy, x + tt * hx)


def pick_exit(theta: float, sense: float, exits: list[float], r_arc: float, min_ahead_m: float = EXIT_MIN_AHEAD_M,
              skip_deg: float = EXIT_LEG_SKIP_DEG) -> float | None:
  """Arc (m) to the next exit leg at least min_ahead_m ahead; the one after if the nearest is closer."""
  if not exits or r_arc <= 0.0:
    return None
  arcs = []
  for e in exits:
    a = RH.ahead_deg(theta, sense, e)          # (-180, 180]
    if a < skip_deg:
      a += 360.0
    arcs.append(math.radians(max(a, 0.0)) * r_arc)
  arcs.sort()
  for a in arcs:
    if a >= min_ahead_m:
      return a
  return arcs[0] + 2.0 * math.pi * r_arc if arcs else None


@dataclass
class TemplateInputs:
  t: float
  v: float
  yaw_rate: float               # rad/s, positive right (calibrated frame)
  model_k: float                # openpilot curvature (positive right)
  lat_active: bool = True       # CC.latActive and not yielded
  yielded: bool = False         # DriverLateralHandoff yielded (driver has the wheel)
  steering_pressed: bool = False
  right_blinker: bool = False
  lane_change: bool = False
  on_ring_hint: bool = False
  assist_active: bool = False   # NAPRoundaboutAssist (legacy guide) owns the ring: never both


class RoundaboutTemplate:
  """Pure state machine. update() returns the curvature to use (== model_k whenever not steering)."""

  def __init__(self, a_lim: float = A_LIM, a_gate: float = A_GATE, cap: bool = False) -> None:
    self.pose = PoseTracker()
    self.ring: RingGeometry | None = None
    self.exits: list[float] = []
    self.legs: list[tuple[float, float]] = []
    self.a_lim = float(a_lim)
    self.a_gate = float(a_gate)
    self.cap = bool(cap)          # NAPRoundaboutCap20
    self.v = 0.0
    self.hacc = 99.0
    self.hacc_reported: float | None = None
    self.speed_acc_bad = False
    self.reset()

  # -- setup --------------------------------------------------------------------------------------------------------
  def reset(self) -> None:
    self.state = IDLE
    self.reason = ""
    self.w = 0.0
    self.s = -1e9
    self.entered = False
    self.min_d_edge = 1e9
    self.s_integrating = False
    self.active_t: float | None = None
    self.theta_prev: float | None = None
    self.exit_target_deg: float | None = None
    self.swept_deg = 0.0
    self.entry_t: float | None = None
    self.exit1 = False
    self.exit_req = False
    self.exit1_arc: float | None = None
    self.s_zero: float | None = None
    self.exit_edge_s: float | None = None
    self.takeover_seen = False
    self.k_out: float | None = None
    self.k_last: float | None = None
    self.k_tmpl = 0.0
    self.disagree_s = 0.0
    self.last_t: float | None = None
    self.blinker_t = -1e9
    self.lap_chimed = False
    self.alert = ALERT_NONE
    self.alert_t = -1e9
    self.taken_t: float | None = None
    self.hold = False
    self.bias = (0.0, 0.0)
    self.d_edge: float | None = None
    self.target_exit_m = -1.0
    self.debug: dict = {}

  def set_ring(self, ring: RingGeometry | None) -> None:
    if ring is None:
      return
    if self.ring is not None and set(ring.way_ids) == set(self.ring.way_ids):
      return
    self.ring = ring
    self.exits = RH.exit_angles(ring)
    self.legs = exit_legs(ring)
    self.pose.set_origin(ring.lat, ring.lon)
    self.reset()

  def gnss(self, t_log: float, lat: float, lon: float, bearing_deg: float | None, speed: float | None = None,
           bearing_acc_deg: float | None = None, hacc: float | None = None, latency_s: float = GPS_LATENCY_S,
           speed_acc: float | None = None) -> None:
    if self.pose.origin is None:
      self.pose.set_origin(lat, lon)
    self.pose.fix(t_log, lat, lon, bearing_deg, speed, bearing_acc_deg, latency_s)
    self.hacc_reported = float(hacc) if (hacc is not None and math.isfinite(hacc) and hacc > 0.0) else None
    self.speed_acc_bad = speed_acc is not None and math.isfinite(speed_acc) and speed_acc > SPEED_ACC_MAX
    self._update_bias()
    self.hacc = self.effective_hacc()

  def effective_hacc(self) -> float:
    """Horizontal accuracy (m): reported when the receiver fills it, else 2 x the pose residual (qcom)."""
    if self.speed_acc_bad or not self.pose.initialized:
      return 99.0
    if self.hacc_reported is not None:
      return self.hacc_reported
    return HACC_RESID_K * self.pose.innov

  def _update_bias(self) -> None:
    raw = self.pose.pose()
    if self.ring is None or raw is None or self.pose.n_good < 1:
      return
    m = map_match_offset(self.ring, raw[0], raw[1], raw[2])
    if m is None:
      return
    nx, ny, ex = m
    bx, by = self.bias
    bn = bx * nx + by * ny
    step = BIAS_GAIN * (ex - bn)
    bx, by = bx + step * nx, by + step * ny
    mag = math.hypot(bx, by)
    if mag > BIAS_MAX_M:
      bx, by = bx * BIAS_MAX_M / mag, by * BIAS_MAX_M / mag
    self.bias = (bx, by)

  def corrected_pose(self) -> tuple[float, float, float] | None:
    raw = self.pose.pose()
    if raw is None:
      return None
    return raw[0] - self.bias[0], raw[1] - self.bias[1], raw[2]

  # -- properties ---------------------------------------------------------------------------------------------------
  @property
  def active(self) -> bool:
    """Template output is in the curvature (incl. the hand-back blend)."""
    return self.state in (ACTIVE, EXITING, HANDBACK) and self.w > 0.0

  @property
  def ring_hold(self) -> bool:
    return bool(self.hold)

  @property
  def cap_active(self) -> bool:
    """Roundabout cap requested: template steering (incl. the hand-back blend) with the cap on, <= 21 mph."""
    return self.cap and self.active and self.v <= CAP_MAX_SPEED_MS

  def gate_speed(self) -> float:
    assert self.ring is not None
    return v_gate_cap(self.ring.radius_m) if self.cap else v_gate(self.ring.radius_m, self.a_gate)

  # -- helpers ------------------------------------------------------------------------------------------------------
  def _raise(self, t: float, alert: int) -> None:
    self.alert, self.alert_t = alert, t

  def _refuse(self, t: float, reason: str) -> None:
    self.state, self.reason = REFUSED, reason
    self._raise(t, ALERT_REFUSED)

  def _handback(self, t: float, reason: str, alert: bool = True) -> None:
    self.state, self.reason = HANDBACK, reason
    if alert:
      self._raise(t, ALERT_HANDBACK)

  def _take(self, t: float) -> None:
    self.state, self.reason = TAKEN, "takeover"
    self.taken_t = t
    self.hold = True
    self.w = 0.0
    self.k_out = None

  def _fix_ok(self, t: float, max_age: float, max_hacc: float) -> bool:
    return (t - self.pose.last_fix_t) <= max_age and self.hacc < max_hacc

  def _limit(self, k: float, v: float, dt: float) -> float:
    vv = max(v, 1.0)
    k_max = (A_CAP if (self.cap and v <= CAP_MAX_SPEED_MS) else self.a_lim) / (vv * vv)
    k = min(max(k, -k_max), k_max)
    prev = self.k_out if self.k_out is not None else self.k_last    # first template frame: from the last command
    if prev is not None and dt > 0.0:
      dk = J_LIM / (vv * vv) * dt
      dk_rate = math.radians(RATE_LIM_DPS) / (SR * WB * (1.0 - SLIP * vv * vv)) * dt
      dk = min(dk, dk_rate)
      k = min(max(k, prev - dk), prev + dk)
    return k

  # -- main ---------------------------------------------------------------------------------------------------------
  def update(self, u: TemplateInputs) -> float:
    t, v = float(u.t), float(u.v)
    model_k = float(u.model_k)
    dt = 0.0 if self.last_t is None else min(max(t - self.last_t, 0.0), 0.2)
    self.last_t = t
    self.v = v
    if math.isfinite(v) and math.isfinite(u.yaw_rate):
      self.pose.predict(t, v, float(u.yaw_rate))
    if self.alert != ALERT_NONE and t - self.alert_t > ALERT_HOLD_S:
      self.alert = ALERT_NONE
    ring = self.ring
    pose = self.corrected_pose()
    if ring is None or not all(math.isfinite(z) for z in (model_k, v)):
      self.hold = self.hold and self.state == TAKEN
      return self._out(model_k, model_k)

    driver = bool(u.yielded or u.steering_pressed or not u.lat_active or u.lane_change)

    if pose is None:
      self.d_edge = None
      if self.state in (ACTIVE, EXITING) and (t - self.pose.last_fix_t) > FIX_ABORT_AGE_S:
        self._handback(t, "pose_lost")
      if self.state == TAKEN:
        if (t - (self.taken_t or t)) > TAKEN_MAX_S or (not u.on_ring_hint and (t - (self.taken_t or t)) > 2.0 and not self.entered):
          self.hold = False
          self.state = DONE
      if self.state in (ACTIVE, EXITING, HANDBACK):
        return self._blend_out(model_k, v, dt)
      return self._out(model_k, model_k)

    x, y, psi = pose
    R = ring.radius_m
    ro = R + ring_half_width(ring)
    r = math.hypot(x, y)
    d_edge = r - ro
    self.d_edge = d_edge
    theta = math.atan2(y, x)
    sense = 1.0 if ring.ccw else -1.0
    radial_v = v * (math.sin(psi) * x + math.cos(psi) * y) / max(r, 1e-3)
    if u.right_blinker:
      self.blinker_t = t
    blinker = (t - self.blinker_t) <= BLINKER_HOLD_S

    # ring angle swept since entry
    if self.theta_prev is not None and self.entered:
      dth = (theta - self.theta_prev + math.pi) % (2.0 * math.pi) - math.pi
      self.swept_deg += math.degrees(sense * dth)
    self.theta_prev = theta

    # arc length from the yield line: the distance to the ring edge until the commit point, then integrated (a right
    # turn onto exit 1 may never cross into the ring band)
    if self.state in (ACTIVE, EXITING, HANDBACK):
      s_prev = self.s
      if not self.s_integrating and (d_edge <= 0.0 or radial_v > -1.0):
        self.s_integrating = True
      if self.s_integrating:
        self.s += v * dt
      else:
        self.s = max(self.s, -d_edge)      # still heading in: the yield line is the ring edge
      if s_prev < 0.0 <= self.s and self.entry_t is None:
        self.entry_t = t
    else:
      self.s = -d_edge
    if self.state != IDLE:
      self.min_d_edge = min(self.min_d_edge, d_edge)
      if d_edge <= 0.0 and not self.entered:
        self.entered = True
        if self.entry_t is None:
          self.entry_t = t

    st = self.state
    if st == IDLE:
      if d_edge <= ARM_M and radial_v < -0.5 and d_edge > 0.0:
        self.state = ARMED
        self.takeover_seen = driver
      return self._out(model_k, model_k)

    if st in (DONE, REFUSED):
      if driver and (d_edge <= ARM_M) and (u.yielded or not u.lat_active):
        if self.min_d_edge < 5.0:
          self._take(t)
          return self._out(model_k, model_k)
      if d_edge > LEAVE_M:
        self._reset_keep_pose()
      return self._out(model_k, model_k)

    if st == TAKEN:
      past_exit = self.min_d_edge < 8.0 and d_edge >= RING_HOLD_PAST_EXIT_M and radial_v > 0.0
      gone = d_edge > ARM_M + 10.0
      if past_exit or gone or (t - (self.taken_t or t)) > TAKEN_MAX_S:
        self.hold = False
        self.state = DONE
      return self._out(model_k, model_k)

    if st == ARMED:
      self.takeover_seen = self.takeover_seen or driver
      if d_edge > ARM_M + 10.0:
        self._reset_keep_pose()
        return self._out(model_k, model_k)
      if (u.yielded or not u.lat_active) and d_edge < ARM_M:
        self._take(t)
        return self._out(model_k, model_k)
      if self.s >= S_START or self.entered:
        reason = "assist" if u.assist_active else self._gate_reason(t, v, model_k)
        if self.s > S_START + 5.0 and not reason:
          reason = "late"
        if reason:
          self._refuse(t, reason)
          return self._out(model_k, model_k)
        self.state = ACTIVE
        self.reason = ""
        self.active_t = t
      else:
        return self._out(model_k, model_k)

    # ACTIVE / EXITING / HANDBACK
    if u.yielded or not u.lat_active:
      self._take(t)
      return self._out(model_k, model_k)

    if self.state in (ACTIVE, EXITING):
      reason = self._abort_reason(t, v, u)
      if reason:
        self._handback(t, reason)

    if self.state == ACTIVE:
      # Right blinker before the yield line = exit 1 (the first leg ahead). A sharp first exit uses the right-turn
      # template, a later one the ring template with the exit ramp at that leg.
      if self.s < 0.0:
        if blinker:
          self.exit_req = True
        elif self.s < T_R1_START:
          self.exit_req = False                  # cancelled before the right-turn ramp would start
        if self.exit_req and self.s >= EXIT1_DECIDE_S and self.exit1_arc is None:
          th_in = projected_entry_theta(x, y, psi, ro)
          fe = first_exit(th_in, psi, sense, self.legs, R)
          self.exit1_arc = fe[0] if fe is not None else None
          if fe is not None:
            self.exit_target_deg = math.degrees(th_in + sense * fe[0] / R)
          self.exit1 = fe is not None and fe[1] >= EXIT1_TURN_DEG and fe[0] <= math.radians(EXIT1_SHARP_DEG) * R
      elif self.exit_req and not self.exit1 and self.s_zero is None:
        if self.exit1_arc is not None:
          self.s_zero = self.exit1_arc - T_EXIT_ZERO_BEFORE_LEG_M   # arc from the entry point (s = 0)
        else:
          self.exit_target_deg = None
        self.exit_req = False
      if self.s >= 0.0 and not self.exit1:
        if blinker and self.s_zero is None:
          arc = pick_exit(theta, sense, self.exits, R)
          if arc is not None:
            self.s_zero = self.s + arc - T_EXIT_ZERO_BEFORE_LEG_M
            self.exit_target_deg = math.degrees(theta + sense * arc / R)
        elif not blinker and self.s_zero is not None and self.s < exit_ramp_start(self.s_zero, R):
          self.s_zero = None                     # blinker cancelled before the ramp: keep circulating
          self.exit_target_deg = None
        elif self.s_zero is not None and self.exit_target_deg is not None and self.s < exit_ramp_start(self.s_zero, R):
          # keep the exit on its leg by angle: the car may circulate off the mapped radius, so the distance still to
          # drive is the angle left times the radius it is actually on
          rem = RH.ahead_deg(theta, sense, self.exit_target_deg)
          if rem > -30.0:
            r_eff = min(max(r, R - 1.0), ro + 3.0)
            self.s_zero = self.s + math.radians(max(rem, 0.0)) * r_eff - T_EXIT_ZERO_BEFORE_LEG_M
        if self.s_zero is not None and self.s >= exit_ramp_start(self.s_zero, R):
          self.state = EXITING
        # circulation cap
        el = t - (self.entry_t if self.entry_t is not None else t)
        if self.state == ACTIVE:
          if not self.lap_chimed and (self.swept_deg >= LAP_CHIME_DEG or el >= LAP_CHIME_S):
            self.lap_chimed = True
            self._raise(t, ALERT_LAP)
          if self.swept_deg >= LAP_CAP_DEG or el >= LAP_CAP_S:
            self._handback(t, "lap_cap")
      if self.exit1 and self.s >= T_R1_START:
        self.state = EXITING

    if self.state == EXITING:
      if self.exit_edge_s is None and self.entered and d_edge > 0.0 and radial_v > 1.0 and self.s > 3.0:
        self.exit_edge_s = self.s
      done_s = T_R1_END if self.exit1 else (None if self.exit_edge_s is None else self.exit_edge_s + HANDBACK_AFTER_EXIT_M)
      if done_s is not None and self.s >= done_s:
        self._handback(t, "exited", alert=False)
      elif (t - (self.active_t if self.active_t is not None else t)) > 35.0:
        self._handback(t, "exit_timeout")

    # template + map feedback
    k_c = template_k(self.s, R, self.s_zero, self.exit1)
    if self.s >= 0.0 and not self.exit1:
      spk = T_SREV + T_KER / T_C_IN + (T_APEX_KR / R - T_KER) / T_C_IN
      s_on = spk + T_APEX_DECAY_M
      s_off = exit_ramp_start(self.s_zero, R) if self.s_zero is not None else 1e9
      f = min(1.0, max(0.0, (self.s - s_on) / FB_FADE_M), max(0.0, (s_off - self.s) / FB_FADE_M))
      if f > 0.0:
        k_cf = -sense * circle_follow_curvature(x, y, psi, v, R, ring.ccw)   # circulation-positive
        fb = min(max(k_cf - 1.0 / R, -FB_MAX), FB_MAX)
        k_c += f * fb
    k_tmpl = -sense * k_c                                             # openpilot sign (positive right)
    self.k_tmpl = k_tmpl

    if self.state in (ACTIVE, EXITING):
      gap = lateral_gap_m(k_tmpl, model_k, v)
      self.disagree_s = self.disagree_s + dt if gap > DISAGREE_M else 0.0
      if self.disagree_s >= DISAGREE_HOLD_S:
        self._handback(t, "model_disagree")
      self.w = min(W_MAX, self.w + W_RATE * dt)
      if self.state in (ACTIVE, EXITING):
        k = self.w * k_tmpl + (1.0 - self.w) * model_k
        return self._out(self._limit(k, v, dt), model_k)
    return self._blend_out(model_k, v, dt)

  def _blend_out(self, model_k: float, v: float, dt: float) -> float:
    self.w = max(0.0, self.w - W_RATE * dt)
    if self.w <= 0.0:
      if self.state in (ACTIVE, EXITING, HANDBACK):
        self.state = DONE
      self.k_out = None
      return self._out(model_k, model_k)
    k = self.w / W_MAX * (self.k_out if self.k_out is not None else model_k) + (1.0 - self.w / W_MAX) * model_k
    return self._out(self._limit(k, v, dt), model_k)

  def _out(self, k: float, model_k: float) -> float:
    self.k_last = float(k)
    if self.state in (ACTIVE, EXITING, HANDBACK) and self.w > 0.0:
      self.k_out = k
    else:
      self.k_out = None
    self.target_exit_m = -1.0 if self.s_zero is None else max(self.s_zero + T_EXIT_ZERO_BEFORE_LEG_M - self.s, 0.0)
    self.debug = {"state": STATE_NAMES[self.state], "reason": self.reason, "s": self.s, "w": self.w,
                  "swept": self.swept_deg, "k_tmpl": self.k_tmpl, "model": model_k, "out": k,
                  "d_edge": self.d_edge, "exit1": self.exit1, "s_zero": self.s_zero, "hold": self.hold}
    return float(k)

  def _reset_keep_pose(self) -> None:
    hacc = self.hacc
    self.reset()
    self.hacc = hacc

  def _gate_reason(self, t: float, v: float, model_k: float) -> str:
    reason = ring_gate_reason(self.ring)
    if reason:
      return reason
    assert self.ring is not None
    if not self._fix_ok(t, FIX_MAX_AGE_S, HACC_MAX):
      return "gps"
    if self.pose.n_good < POSE_GOOD_FIXES or self.pose.innov > POSE_RESID_MAX:
      return "pose"
    if self.takeover_seen:
      return "takeover"
    if v > self.gate_speed():
      return "speed"
    k0 = -(1.0 if self.ring.ccw else -1.0) * template_k(self.s, self.ring.radius_m)
    if lateral_gap_m(k0, model_k, v) > DISAGREE_M:
      return "model_disagree"
    return ""

  def _abort_reason(self, t: float, v: float, u: TemplateInputs) -> str:
    assert self.ring is not None
    if u.lane_change:
      return "lane_change"
    v_abort = self.gate_speed() + (ABORT_MARGIN_MS - GATE_MARGIN_MS)
    if v > (min(v_abort, CAP_MAX_SPEED_MS) if self.cap else v_abort):
      return "speed"
    if not self._fix_ok(t, FIX_ABORT_AGE_S, HACC_ABORT):
      return "gps"
    if self.pose.innov > POSE_RESID_MAX:
      return "pose"
    return ""


class RoundaboutTemplateHook:
  """controlsd wrapper: toggle, GNSS feed, ring load, blinker, outputs for controlsState / selfdrived."""

  PARAM_READ_FRAMES = 100

  def __init__(self, preap: bool, params=None) -> None:
    self.preap = bool(preap)
    self.params = params
    self.core = RoundaboutTemplate()
    self.enabled = False
    self._frame = -1
    self._gps_frames: dict[str, int] = {}
    self._last_ring_read_t = -1e9
    self._last_log_state = -1
    self._log = None

  @property
  def active(self) -> bool:
    return self.preap and self.enabled and self.core.active

  @property
  def ring_hold(self) -> bool:
    return self.preap and self.enabled and self.core.ring_hold

  @property
  def cap_active(self) -> bool:
    """CarControl.ringCapNAP: raised roundabout lateral accel this frame (template steering, cap on, <= 21 mph)."""
    return self.preap and self.enabled and self.core.cap_active

  def max_lat_accel_no_roll(self, stock: float) -> float:
    """openpilot clip_curvature accel limit: A_CAP while the cap is active, else stock."""
    return max(float(stock), A_CAP) if self.cap_active else float(stock)

  def _read_toggle(self) -> None:
    if self._frame < 0 or self._frame >= self.PARAM_READ_FRAMES:
      self._frame = 0
      on = False
      if self.params is not None:
        try:
          on = bool(self.params.get_bool(PARAM_ROUNDABOUT_TEMPLATE))
        except Exception:
          on = False
      if not on and self.enabled:
        self.core.reset()
      self.enabled = on
      cap = False
      if self.params is not None and on:
        try:
          cap = bool(self.params.get_bool(PARAM_ROUNDABOUT_CAP20))
        except Exception:
          cap = False
      if cap != self.core.cap and not self.core.active:
        self.core.cap = cap                  # never switch the gate / limit mid-ring
    self._frame += 1

  def _load_ring(self, t: float, way_id: int) -> None:
    if self.params is None or (self.core.ring is not None and int(way_id) in self.core.ring.way_ids):
      return
    if t - self._last_ring_read_t < 1.0:
      return
    self._last_ring_read_t = t
    try:
      from openpilot.selfdrive.mapd.roundabout_map import PARAM_RING
      ring = RingGeometry.from_json(self.params.get(PARAM_RING))
    except Exception:
      ring = None
    if ring is not None and int(way_id) in ring.way_ids:
      self.core.set_ring(ring)

  def _feed_gnss(self, sm) -> None:
    for sock, lat_s in (("gpsLocationExternal", GPS_EXT_LATENCY_S), ("gpsLocation", GPS_LATENCY_S)):
      try:
        frame = int(sm.recv_frame[sock])
      except Exception:
        continue
      if frame <= 0 or frame == self._gps_frames.get(sock):
        continue
      self._gps_frames[sock] = frame
      g = sm[sock]
      lat, lon = float(g.latitude), float(g.longitude)
      if not (math.isfinite(lat) and math.isfinite(lon)) or (abs(lat) < 1e-6 and abs(lon) < 1e-6):
        continue
      if hasattr(g, "hasFix") and not bool(g.hasFix):
        continue
      self.core.gnss(float(sm.logMonoTime[sock]) * 1e-9, lat, lon, float(g.bearingDeg), float(g.speed),
                     float(getattr(g, "bearingAccuracyDeg", 0.0) or 0.0),
                     float(getattr(g, "horizontalAccuracy", 0.0) or 0.0), lat_s,
                     float(getattr(g, "speedAccuracy", 0.0) or 0.0))
      return

  def update(self, sm, CS, *, t: float, yaw_rate: float, model_k: float, k_in: float, lat_active: bool,
             yielded: bool, lane_change: bool, hint=None, assist_active: bool = False) -> float:
    """Curvature to use in place of k_in. Identity unless the template is steering."""
    if not self.preap:
      return float(k_in)
    self._read_toggle()
    if not self.enabled:
      return float(k_in)
    self._feed_gnss(sm)
    if hint is not None and getattr(hint, "way_id", 0):
      self._load_ring(t, int(hint.way_id))
    on_ring = bool(hint is not None and getattr(hint, "on_roundabout", False))
    right = bool(getattr(CS, "rightBlinker", False)) or int(getattr(CS, "turnSignalStalkState", 0) or 0) == 2
    out = self.core.update(TemplateInputs(
      t=t, v=float(CS.vEgo), yaw_rate=float(yaw_rate), model_k=float(model_k), lat_active=bool(lat_active),
      yielded=bool(yielded), steering_pressed=bool(CS.steeringPressed), right_blinker=right,
      lane_change=bool(lane_change), on_ring_hint=on_ring, assist_active=bool(assist_active)))
    self._log_state()
    return float(out) if self.core.active else float(k_in)

  def _log_state(self) -> None:
    st = self.core.state
    if st == self._last_log_state:
      return
    self._last_log_state = st
    try:
      from openpilot.common.swaglog import cloudlog
      d = self.core.debug
      cloudlog.error("roundabout_template " + " ".join(f"{k}={v:.3f}" if isinstance(v, float) else f"{k}={v}"
                                                         for k, v in d.items()))
    except Exception:
      pass

  def publish(self, cs) -> None:
    """controlsState fields (log + selfdrived alerts)."""
    c = self.core
    on = self.preap and self.enabled
    cs.ringTemplateState = int(c.state) if on else 0
    cs.ringTemplateAlert = int(c.alert) if on else 0
    cs.ringTemplateExitM = float(c.target_exit_m) if on else -1.0
    cs.ringTemplateHold = bool(on and c.ring_hold)
    cs.ringTemplateCap = bool(self.cap_active)
