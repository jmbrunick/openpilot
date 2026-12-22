"""On-command Draggy performance timer state machine (pure logic, no cereal).

States: IDLE -> (tap) -> ARMING (only if moving) -> READY -> RUNNING -> DONE -> IDLE

IDLE never records or shows anything by itself. The only ways in are an explicit
tap: the "Full Send?" pill on the comma screen (shown only stopped in Drive) or
Arm on the nap_dash Draggy tab.

Timing uses high-rate carState.vEgo samples (100 Hz on the Pre-AP Model S).
The clock starts at the linearly interpolated moment speed left 0, and each
speed / distance split is linearly interpolated between the two samples that
straddle it.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

from openpilot.selfdrive.ev.draggy.can_power import kw_to_hp, motor_power_kw

MPH_TO_MS = 0.44704
KPH_TO_MS = 1.0 / 3.6
V_40_MPH = 40 * MPH_TO_MS       # 17.8816
V_60_MPH = 60 * MPH_TO_MS       # 26.8224
V_100_KPH = 100 * KPH_TO_MS     # 27.7778
EIGHTH_MILE_M = 201.168
QUARTER_MILE_M = 402.336

STOP_SPEED = 0.15        # m/s, "at a full stop"
STOP_HOLD_S = 0.5        # must be stopped this long before READY
LAUNCH_SPEED = 0.3       # m/s, launch detected when speed crosses this
DECEL_DROP = 2.0         # m/s below peak speed = driver let off
RUN_TIMEOUT_S = 30.0
DONE_AUTO_DISMISS_S = 20.0
ARMING_TIMEOUT_S = 120.0  # armed while moving but never stopped: give up
READY_TIMEOUT_S = 120.0   # READY but never launched: give up
POWER_FRESH_S = 0.5

IDLE, ARMING, READY, RUNNING, DONE = "idle", "arming", "ready", "running", "done"


def grade_pct_from_pitch(pitch_rad: float) -> float:
  """Road grade in %. Positive pitch = uphill (same convention as EV hill climb)."""
  return 100.0 * math.tan(float(pitch_rad))


def _interp(x0: float, x1: float, target: float) -> float:
  if x1 == x0:
    return 1.0
  return max(0.0, min(1.0, (target - x0) / (x1 - x0)))


@dataclass
class _Run:
  t_start: float
  dist: float = 0.0
  peak_v: float = 0.0
  t_40: float | None = None
  t_60: float | None = None
  t_100k: float | None = None
  t_eighth: float | None = None
  v_eighth: float | None = None
  t_quarter: float | None = None
  v_quarter: float | None = None
  peak_kw: float | None = None
  grade_sum: float = 0.0
  grade_n: int = 0
  power_seen: bool = False
  extra: dict = field(default_factory=dict)


class DraggyTimer:
  def __init__(self):
    self.state = IDLE
    self.enabled = True
    self.metric = False
    self.t = 0.0
    self.v = 0.0
    self.gear = "unknown"
    self._prev: tuple[float, float] | None = None   # (t, v) of previous speed sample
    self._stopped_since: float | None = None
    self._state_since = 0.0
    self._run: _Run | None = None
    self.result: dict | None = None
    self._pending_save: dict | None = None
    self._power: tuple[float, float, float] | None = None  # (t, torque Nm, rpm)
    self.power_available = False
    self._pitch: float | None = None
    self._run_seq = 0

  # ── inputs ──────────────────────────────────────────────────────────
  def set_power(self, t: float, torque_nm: float | None, rpm: float | None) -> None:
    if torque_nm is None or rpm is None:
      return
    self.power_available = True
    self._power = (t, float(torque_nm), float(rpm))

  def set_pitch(self, pitch_rad: float | None) -> None:
    self._pitch = None if pitch_rad is None else float(pitch_rad)

  def command(self, cmd: str, t: float) -> None:
    self.t = max(self.t, t)
    if cmd == "arm":
      if not self.enabled:
        return
      if self.state in (IDLE, DONE):
        self.result = None
        # Stopped already (the "Full Send?" pill case): READY right away.
        if self._stopped_long_enough(t) and self._in_drive_or_unknown():
          self._set_state(READY, t)
        else:
          self._set_state(ARMING, t)   # "Come to a stop to arm"; READY once stopped STOP_HOLD_S
    elif cmd == "again":
      if self.state == DONE and self.enabled:
        self.result = None
        if self._stopped_long_enough(t) and self._in_drive_or_unknown():
          self._set_state(READY, t)
        else:
          self._set_state(ARMING, t)
    elif cmd in ("cancel", "dismiss"):
      if self.state == RUNNING and cmd == "cancel":
        self._finish(t, aborted=True, reason="cancelled", save=False)
        self._set_state(IDLE, t)
        self.result = None
      elif self.state != IDLE:
        self._set_state(IDLE, t)
        if cmd == "dismiss" or self.state == IDLE:
          self.result = None

  def update(self, t: float, v: float, gear: str | None = None) -> None:
    """Feed one speed sample (carState, 100 Hz)."""
    v = max(0.0, float(v))
    prev = self._prev
    self.t = t
    self.v = v
    if gear is not None:
      self.gear = str(gear)

    if v <= STOP_SPEED:
      if self._stopped_since is None:
        self._stopped_since = t
    else:
      self._stopped_since = None

    if not self.enabled and self.state != IDLE:
      self._set_state(IDLE, t)
      self._run = None
      self.result = None

    if self.state == ARMING:
      if self._stopped_long_enough(t) and self._in_drive_or_unknown():
        self._set_state(READY, t)
      elif t - self._state_since > ARMING_TIMEOUT_S:
        self._set_state(IDLE, t)
    elif self.state == READY:
      if v >= LAUNCH_SPEED and prev is not None:
        self._launch(prev, (t, v))
      elif self.gear in ("reverse", "park"):
        self._set_state(IDLE, t)
      elif t - self._state_since > READY_TIMEOUT_S:
        self._set_state(IDLE, t)
    elif self.state == RUNNING:
      self._running_sample(prev, (t, v))
    elif self.state == DONE:
      if t - self._state_since >= DONE_AUTO_DISMISS_S:
        self._set_state(IDLE, t)
        self.result = None

    self._prev = (t, v)

  # ── helpers ─────────────────────────────────────────────────────────
  def _set_state(self, state: str, t: float) -> None:
    self.state = state
    self._state_since = t

  def _stopped_long_enough(self, t: float) -> bool:
    return self._stopped_since is not None and (t - self._stopped_since) >= STOP_HOLD_S - 1e-6

  def _in_drive_or_unknown(self) -> bool:
    return self.gear in ("drive", "sport", "low", "unknown", "")

  def offer_visible(self) -> bool:
    """Show the "Full Send?" pill: enabled, IDLE, in Drive, fully stopped."""
    return (self.enabled and self.state == IDLE and self.gear in ("drive", "sport")
            and self.v <= STOP_SPEED)

  def _launch(self, prev: tuple[float, float], cur: tuple[float, float]) -> None:
    tp, vp = prev
    tc, vc = cur
    t0 = tc
    if vc > vp:
      # Straight line through (tp, vp) and (tc, vc), extended back to v = 0.
      t0 = tp - vp * (tc - tp) / (vc - vp)
      t0 = max(t0, tp - 1.0)   # guard against a flat slope
    # The previous sample may itself be from before the launch if speed jumped;
    # never start later than the previous sample when it was still stopped.
    if vp <= STOP_SPEED:
      t0 = min(max(t0, tp), tc)
    # distance already covered between t0 and the first sample above the threshold
    self._run = _Run(t_start=t0)
    self._run.dist = 0.5 * vc * max(0.0, tc - t0)
    self._run.peak_v = vc
    self._set_state(RUNNING, tc)
    self._sample_power_and_grade(tc)
    self._check_speed_splits(t0, 0.0, tc, vc)
    self._check_dist_splits(t0, 0.0, tc, self._run.dist, vc)

  def _check_speed_splits(self, tp, vp, tc, vc) -> None:
    r = self._run
    if r is None or vc <= vp:
      return
    for attr, target in (("t_40", V_40_MPH), ("t_60", V_60_MPH), ("t_100k", V_100_KPH)):
      if getattr(r, attr) is None and vp < target <= vc:
        f = _interp(vp, vc, target)
        setattr(r, attr, tp + f * (tc - tp) - r.t_start)

  def _check_dist_splits(self, tp, dprev, tc, dcur, vc) -> None:
    r = self._run
    if r is None or dcur <= dprev:
      return
    for tattr, vattr, target in (("t_eighth", "v_eighth", EIGHTH_MILE_M), ("t_quarter", "v_quarter", QUARTER_MILE_M)):
      if getattr(r, tattr) is None and dprev < target <= dcur:
        f = _interp(dprev, dcur, target)
        setattr(r, tattr, tp + f * (tc - tp) - r.t_start)
        setattr(r, vattr, vc)

  def _sample_power_and_grade(self, t: float) -> None:
    r = self._run
    if r is None:
      return
    if self._power is not None and abs(t - self._power[0]) <= POWER_FRESH_S:
      r.power_seen = True
      kw = motor_power_kw(self._power[1], self._power[2])
      if r.peak_kw is None or kw > r.peak_kw:
        r.peak_kw = kw
    if self._pitch is not None:
      r.grade_sum += grade_pct_from_pitch(self._pitch)
      r.grade_n += 1

  def _running_sample(self, prev, cur) -> None:
    r = self._run
    tc, vc = cur
    if r is None:
      self._set_state(IDLE, tc)
      return
    if prev is not None:
      tp, vp = prev
      dt = max(0.0, tc - tp)
      dprev = r.dist
      r.dist += 0.5 * (vp + vc) * dt
      self._check_speed_splits(tp, vp, tc, vc)
      self._check_dist_splits(tp, dprev, tc, r.dist, vc)
    r.peak_v = max(r.peak_v, vc)
    self._sample_power_and_grade(tc)

    if r.t_quarter is not None:
      self._finish(tc, aborted=False, reason="quarter_mile")
    elif r.peak_v >= V_40_MPH and vc <= r.peak_v - DECEL_DROP:
      self._finish(tc, aborted=False, reason="let_off")
    elif tc - r.t_start >= RUN_TIMEOUT_S:
      self._finish(tc, aborted=r.t_40 is None, reason="timeout")
    elif self.gear in ("reverse", "park") or (vc <= STOP_SPEED and tc - r.t_start > 1.0):
      self._finish(tc, aborted=r.t_40 is None, reason="stopped")

  def _finish(self, t: float, aborted: bool, reason: str, save: bool = True) -> None:
    r = self._run
    self._run = None
    if r is None:
      self._set_state(IDLE, t)
      return
    self._run_seq += 1
    grade = (r.grade_sum / r.grade_n) if r.grade_n else None
    peak_kw = r.peak_kw if r.power_seen else None
    note = ""
    if aborted:
      note = "aborted before 40 mph"
    elif grade is not None and abs(grade) >= 1.0:
      note = f"uphill {grade:.1f}%" if grade > 0 else f"downhill {abs(grade):.1f}%"
    res = {
      "id": f"{int(time_wall() * 1000)}-{self._run_seq}",
      "wall": time_wall(),
      "t_0_40_mph": _r3(r.t_40),
      "t_0_60_mph": _r3(r.t_60),
      "t_0_100_kph": _r3(r.t_100k),
      "t_eighth_mile": _r3(r.t_eighth),
      "trap_eighth_mph": _r2(None if r.v_eighth is None else r.v_eighth / MPH_TO_MS),
      "t_quarter_mile": _r3(r.t_quarter),
      "trap_quarter_mph": _r2(None if r.v_quarter is None else r.v_quarter / MPH_TO_MS),
      "peak_kw": _r1(peak_kw),
      "peak_hp": _r1(None if peak_kw is None else kw_to_hp(peak_kw)),
      "avg_grade_pct": _r2(grade),
      "top_speed_mph": _r2(r.peak_v / MPH_TO_MS),
      "distance_m": _r1(r.dist),
      "elapsed_s": _r3(t - r.t_start),
      "aborted": bool(aborted),
      "valid": not aborted,
      "reason": reason,
      "note": note,
      "metric": bool(self.metric),
    }
    self.result = res
    if save and not aborted:
      self._pending_save = res
    self._set_state(DONE if save else IDLE, t)

  def take_pending_save(self) -> dict | None:
    out = self._pending_save
    self._pending_save = None
    return out

  # ── output ──────────────────────────────────────────────────────────
  def status(self) -> dict:
    r = self._run
    elapsed = (self.t - r.t_start) if (r is not None and self.state == RUNNING) else 0.0
    msg = {
      IDLE: "",
      ARMING: "Come to a stop to arm",
      READY: "READY \u2014 Launch!",
      RUNNING: "Running",
      DONE: "Run complete",
    }[self.state]
    if self.state == DONE and self.result and self.result.get("aborted"):
      msg = "Run aborted"
    return {
      "state": self.state,
      "message": msg,
      "enabled": bool(self.enabled),
      "offer": bool(self.offer_visible()),
      "metric": bool(self.metric),
      "gear": self.gear,
      "speed_ms": round(self.v, 3),
      "elapsed_s": round(max(0.0, elapsed), 2),
      "live": None if r is None else {
        "t_0_40_mph": _r3(r.t_40), "t_0_60_mph": _r3(r.t_60), "t_0_100_kph": _r3(r.t_100k),
        "distance_m": _r1(r.dist),
      },
      "result": self.result,
      "done_left_s": round(max(0.0, DONE_AUTO_DISMISS_S - (self.t - self._state_since)), 1) if self.state == DONE else None,
      "power_available": bool(self.power_available),
    }


def _r1(x):
  return None if x is None else round(float(x), 1)


def _r2(x):
  return None if x is None else round(float(x), 2)


def _r3(x):
  return None if x is None else round(float(x), 3)


def time_wall() -> float:
  import time
  return time.time()  # noqa: TID251  wall clock timestamp stored with each run
