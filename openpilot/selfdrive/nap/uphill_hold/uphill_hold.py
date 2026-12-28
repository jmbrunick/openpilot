"""Uphill anti-rollback hold during co-op braking lead_hold (alpha experiment).

Opt-in via EVUphillRollbackHold (default OFF, hidden in Release Mode).
Pedal mode only. When stopped behind a confirmed stationary lead on a gentle
uphill slope and the driver lifts off the brake (co-op braking lead_hold),
gently ramps a tightly capped Creep-level forward pedal command if the gap
begins expanding (rollback), holding position without ever pulling forward
past the captured stop gap.

Self-contained: wraps PreAPLongController.update via install_uphill_hold()
called from card.py. opendbc and coop_braking are not modified.
"""
from __future__ import annotations

import math
import time
from dataclasses import dataclass

PARAM_ENABLED = "EVUphillRollbackHold"  # BOOL, default Off (0)
PARAM_PERIOD_S = 1.0

# Pitch gates (CC.orientationNED[1]: positive = nose-up / uphill)
MIN_UPHILL_PITCH_RAD = math.radians(1.5)   # ~0.0262 rad (~2.6% grade) to activate
PITCH_EXIT_RAD = math.radians(0.8)         # hysteresis exit while holding (still strictly uphill)
MAX_VALID_PITCH_RAD = math.radians(35.0)   # sanity bound for finite/plausible IMU

# Lead and gap gates
MIN_LEAD_GAP_M = 1.8           # hard close-gap safety floor
MAX_LEAD_GAP_M = 12.0          # only behind a close stopped lead
LEAD_STATIONARY_MPS = 0.35     # |v_lead| must stay below this
GAP_DEADBAND_M = 0.15          # gap must grow by at least +0.15 m above d_hold
GAP_SHRINK_CUTOFF_M = 0.05     # instant cutoff if d_rel < d_hold - 0.05 m
MAX_SINGLE_FRAME_JUMP_M = 0.40 # radar jump / flicker guard between consecutive frames
CONFIRM_FRAMES = 2             # consecutive consistent frames required before ramping

# Ego speed / forward motion guard
EGO_FORWARD_CUTOFF_MPS = 0.25  # cut immediately if moving forward above 0.25 m/s
EGO_MAX_ROLL_MPS = 1.0         # cut if rolling fast in any direction

# Gentle, tightly capped hold control (~5.6% grade / Creep-level torque)
MAX_HOLD_ACCEL_MS2 = 0.55      # hard cap on forward hold accel (m/s^2)
RAMP_UP_RATE_MS2_S = 0.25      # gentle slew rate while arresting rollback (m/s^2 per s)
RAMP_DOWN_RATE_MS2_S = 0.80    # faster ease-off when gap stops growing / starts shrinking
HOLD_PEDAL_RAMP_UP_DI = 0.5    # max DI/step @ 50 Hz upward (gentle)
HOLD_PEDAL_RAMP_DOWN_DI = 4.0  # fast DI/step @ 50 Hz downward

# Thermal / duration backstop (never hold stalled motor torque indefinitely)
MAX_HOLD_DURATION_S = 60.0     # max active hold time before smooth fade-out
FADE_OUT_DURATION_S = 3.0      # smooth fade to 0 over 3 s after timeout

POSE_STALE_S = 1.0


@dataclass
class UphillHoldInputs:
  enabled: bool = False
  engaged: bool = False
  in_drive: bool = False
  in_lead_hold: bool = False
  brake_pressed: bool = False
  gas_pressed: bool = False
  lead_present: bool = False
  d_rel: float = 0.0
  v_lead: float = 0.0
  v_ego: float = 0.0
  pitch_rad: float = 0.0
  pitch_valid: bool = False


class UphillRollbackHold:
  """Pure state machine for gentle, tightly capped uphill anti-rollback hold."""

  def __init__(self) -> None:
    self.reset()

  def reset(self) -> None:
    self.active: bool = False
    self.hold_accel: float = 0.0
    self.d_hold: float | None = None
    self._prev_d_rel: float | None = None
    self._filtered_gap_rate: float = 0.0
    self._confirm_count: int = 0
    self._active_time_s: float = 0.0
    self._fading_out: bool = False
    self._fade_start_accel: float = 0.0
    self._fade_elapsed_s: float = 0.0
    self.timed_out: bool = False

  def _cut_to_zero(self, *, keep_session: bool = False) -> float:
    self.active = False
    self.hold_accel = 0.0
    self._confirm_count = 0
    self._filtered_gap_rate = 0.0
    self._fading_out = False
    self._fade_start_accel = 0.0
    self._fade_elapsed_s = 0.0
    if not keep_session:
      self.d_hold = None
      self._prev_d_rel = None
      self._active_time_s = 0.0
      self.timed_out = False
    return 0.0

  def update(self, inp: UphillHoldInputs, dt: float = 0.02) -> float:
    """Advance one step and return desired forward hold accel in [0.0, MAX_HOLD_ACCEL_MS2]."""
    dt = max(0.0, min(0.1, float(dt)))

    # 1. Hard session / prerequisite cutoffs (instant zero & full reset)
    if (not inp.enabled
        or not inp.engaged
        or not inp.in_drive
        or not inp.in_lead_hold
        or inp.brake_pressed
        or inp.gas_pressed):
      return self._cut_to_zero(keep_session=False)

    # 2. Lead presence, range, and stationary check
    if (not inp.lead_present
        or not math.isfinite(inp.d_rel)
        or not math.isfinite(inp.v_lead)
        or not math.isfinite(inp.v_ego)):
      return self._cut_to_zero(keep_session=False)

    if inp.d_rel < MIN_LEAD_GAP_M or inp.d_rel > MAX_LEAD_GAP_M:
      return self._cut_to_zero(keep_session=False)

    if abs(inp.v_lead) >= LEAD_STATIONARY_MPS:
      return self._cut_to_zero(keep_session=False)

    # 3. Pitch validity & uphill deadband check (positive = nose-up)
    if (not inp.pitch_valid
        or not math.isfinite(inp.pitch_rad)
        or abs(inp.pitch_rad) > MAX_VALID_PITCH_RAD):
      return self._cut_to_zero(keep_session=False)

    min_pitch = PITCH_EXIT_RAD if (self.active or self._fading_out) else MIN_UPHILL_PITCH_RAD
    if inp.pitch_rad < min_pitch:
      return self._cut_to_zero(keep_session=False)

    # 4. Capture stop gap on first valid lead_hold frame
    if self.d_hold is None:
      self.d_hold = float(inp.d_rel)
      self._prev_d_rel = float(inp.d_rel)
      self._confirm_count = 0
      return 0.0

    # 5. If thermal timeout already completed for this stop, stay at 0
    if self.timed_out:
      self._prev_d_rel = float(inp.d_rel)
      return 0.0

    # 6. Radar single-frame jump / flicker guard
    prev_d = self._prev_d_rel if self._prev_d_rel is not None else self.d_hold
    delta_d = float(inp.d_rel) - prev_d
    if abs(delta_d) > MAX_SINGLE_FRAME_JUMP_M:
      # Ignore sudden single-frame radar jump: do not advance confirm or ramp up.
      # Keep _prev_d_rel at last trusted value so a 1-frame spike is rejected cleanly.
      self._confirm_count = 0
      return self.hold_accel

    self._prev_d_rel = float(inp.d_rel)
    inst_rate = (delta_d / dt) if dt > 1e-6 else 0.0
    if dt > 1e-6:
      # Light exponential smoothing to damp radar quantization jitter
      alpha = min(1.0, dt / 0.08)
      self._filtered_gap_rate = (1.0 - alpha) * self._filtered_gap_rate + alpha * inst_rate

    # 7. Gap shrink & forward motion safety cutoffs
    if inp.d_rel < self.d_hold - GAP_SHRINK_CUTOFF_M:
      return self._cut_to_zero(keep_session=True)

    if abs(inp.v_ego) > EGO_MAX_ROLL_MPS:
      return self._cut_to_zero(keep_session=True)

    # If ego is moving forward (> 0.25 m/s) and not clearly rolling backward, instant cut
    if inp.v_ego > EGO_FORWARD_CUTOFF_MPS and inst_rate <= 0.05:
      return self._cut_to_zero(keep_session=True)

    # 8. Smooth thermal fade-out if duration backstop was reached
    if self._fading_out:
      self._fade_elapsed_s += dt
      frac = max(0.0, 1.0 - self._fade_elapsed_s / FADE_OUT_DURATION_S)
      self.hold_accel = self._fade_start_accel * frac
      if frac <= 0.0 or self.hold_accel <= 1e-4:
        self._cut_to_zero(keep_session=True)
        self.timed_out = True
        return 0.0
      return self.hold_accel

    # 9. Check gap expansion above deadband
    gap_error = float(inp.d_rel) - self.d_hold
    if not self.active:
      if gap_error >= GAP_DEADBAND_M:
        self._confirm_count += 1
        if self._confirm_count >= CONFIRM_FRAMES:
          self.active = True
      else:
        self._confirm_count = 0
      if not self.active:
        return 0.0

    # 10. Active hold control: gentle ramp while rolling back, hold steady once arrested,
    #     immediately back off if gap starts shrinking (never pull forward past d_hold).
    self._active_time_s += dt
    if self._active_time_s >= MAX_HOLD_DURATION_S:
      self._fading_out = True
      self._fade_start_accel = self.hold_accel
      self._fade_elapsed_s = 0.0
      return self.hold_accel

    if inp.d_rel <= self.d_hold or self._filtered_gap_rate < -0.02:
      # Gap is shrinking or back at d_hold: ease off quickly so we never creep forward
      self.hold_accel = max(0.0, self.hold_accel - RAMP_DOWN_RATE_MS2_S * dt)
      if self.hold_accel <= 1e-4:
        self.hold_accel = 0.0
        self.active = False
        self._confirm_count = 0
    elif gap_error >= GAP_DEADBAND_M and inst_rate > 0.005 and self._filtered_gap_rate > 0.005:
      # Still rolling back past deadband: gently ramp up toward hard cap
      self.hold_accel = min(MAX_HOLD_ACCEL_MS2, self.hold_accel + RAMP_UP_RATE_MS2_S * dt)
    elif gap_error >= GAP_DEADBAND_M and self.hold_accel == 0.0:
      # Just crossed deadband with very slow drift: nudge gently to begin arresting
      self.hold_accel = min(MAX_HOLD_ACCEL_MS2, self.hold_accel + RAMP_UP_RATE_MS2_S * dt)
    # Otherwise (-0.02 <= gap_rate <= 0.005 and gap_error > 0): rollback arrested, hold steady!

    return self.hold_accel


# ---------------------------------------------------------------------------
# Runtime glue (card.py + PreAPLongController.update wrapper)
# ---------------------------------------------------------------------------

_installed = False
_ORIG_CTRL_UPDATE = None
_enabled_cache = (0.0, False)
_pose_health = {"seen": False, "ok": True, "t": 0.0}


def uphill_hold_enabled() -> bool:
  """Read EVUphillRollbackHold (default Off / False)."""
  global _enabled_cache
  now = time.monotonic()
  t, val = _enabled_cache
  if now - t < PARAM_PERIOD_S:
    return val
  try:
    from openpilot.common.params import Params
    val = bool(Params().get_bool(PARAM_ENABLED))
  except Exception:
    val = False  # unreadable / unregistered: fail safe (Off)
  _enabled_cache = (now, val)
  return val


def note_pose(sm) -> None:
  """card, once per step: track deviceMotion health alongside calibrated CC.orientationNED."""
  try:
    if not sm.seen.get("deviceMotion", False):
      return
    dm = sm["deviceMotion"]
    ok = (bool(sm.valid.get("deviceMotion", False))
          and bool(getattr(getattr(dm, "orientationNED", None), "valid", False))
          and bool(getattr(dm, "inputsOK", False))
          and bool(getattr(dm, "sensorsOK", False))
          and bool(getattr(dm, "posenetOK", True)))
    _pose_health.update(seen=True, ok=ok, t=time.monotonic())
  except Exception:
    _pose_health.update(seen=True, ok=False, t=time.monotonic())


def _pose_health_ok() -> bool:
  if not _pose_health["seen"]:
    return True  # unit tests / replay without note_pose: rely on CC.orientationNED
  if time.monotonic() - float(_pose_health["t"]) > POSE_STALE_S:
    return False
  return bool(_pose_health["ok"])


def _extract_pitch(CC) -> tuple[float, bool]:
  try:
    orient = CC.orientationNED
    if len(orient) == 3:
      pitch = float(orient[1])
      if math.isfinite(pitch) and abs(pitch) <= MAX_VALID_PITCH_RAD and _pose_health_ok():
        return pitch, True
  except Exception:
    pass
  return 0.0, False


def _is_in_drive(CS) -> bool:
  try:
    gear = getattr(getattr(CS, "out", None), "gearShifter", None)
    if gear is None:
      return False
    name = getattr(gear, "name", None)
    if name is not None:
      return str(name).lower() == "drive"
    return str(gear).lower() == "drive"
  except Exception:
    return False


def _driver_brake(CS) -> bool:
  out = getattr(CS, "out", None)
  return (bool(getattr(CS, "real_brake_pressed", False))
          or bool(getattr(out, "driverBrakeApplied", False))
          or bool(getattr(out, "brakePressed", False)))


def _hold_for(ctrl) -> UphillRollbackHold:
  hold = getattr(ctrl, "_nap_uphill_hold", None)
  if hold is None:
    hold = UphillRollbackHold()
    ctrl._nap_uphill_hold = hold
  return hold


def _apply_hold_pedal(ctrl, CC, CS, frame, tesla_can, now_nanos: int, hold_accel: float):
  """Send tightly capped hold torque through PedalAuthority + VirtualDAS feedforward."""
  from opendbc.car.tesla.preap.carcontroller import PedalAuthorityState, PedalCommandAction
  from opendbc.car.tesla.preap.nap_conf import nap_conf, PEDAL_BP
  from numpy import clip, interp

  can_sends = []
  use_pedal = bool(nap_conf.use_pedal)
  pedal_factor = float(nap_conf.pedal_factor)
  pedal_long_allowed = use_pedal and math.isfinite(pedal_factor) and abs(pedal_factor) > 1e-6

  ctrl.prev_requested_long = False
  ctrl.regen_decel_monitor.reset()

  if frame % 2 == 0:
    authority_requested = pedal_long_allowed and hold_accel > 0.0
    pedal_action = ctrl.pedal_authority.update(authority_requested, CS.pedal)

    if use_pedal:
      # Keep grade estimator warm while holding so normal pull-away is seamless.
      ctrl.vdas.observe(CS.out.aEgo, list(CC.orientationNED))

    if pedal_action == PedalCommandAction.RESET:
      ctrl._append_pedal_command(can_sends, CS, tesla_can.create_pedal_command(0, enable=0))
      ctrl.preap_long_handoff_slew_active = False

    elif pedal_action == PedalCommandAction.RELEASE:
      ctrl._append_pedal_command(can_sends, CS, tesla_can.create_pedal_command(0, enable=0))
      ctrl.prev_pedal_di = 0.0
      ctrl.preap_long_handoff_slew_active = False

    elif pedal_action in (PedalCommandAction.ACQUIRE, PedalCommandAction.ENABLE):
      try:
        v_ego = max(0.0, float(getattr(CS.out, "vEgo", 0.0) or 0.0))
        target_di = float(ctrl.vdas._feedforward(hold_accel, v_ego))
        max_hold_di = float(ctrl.vdas._feedforward(MAX_HOLD_ACCEL_MS2, 0.0))
        pedal_profile = nap_conf.get_pedal_profile_values()
        max_pedal_val = float(interp(v_ego, PEDAL_BP, pedal_profile))
        target_di = float(clip(target_di, 0.0, min(max_hold_di, max_pedal_val)))

        prev_di = max(0.0, float(ctrl.prev_pedal_di))
        pedal_di = float(clip(
          target_di,
          prev_di - HOLD_PEDAL_RAMP_DOWN_DI,
          prev_di + HOLD_PEDAL_RAMP_UP_DI,
        ))
        ctrl.prev_pedal_di = pedal_di
        pedal_cmd = nap_conf.di_to_pedal(ctrl.prev_pedal_di)
        ctrl._append_pedal_command(can_sends, CS, tesla_can.create_pedal_command(pedal_cmd, enable=1))
        if pedal_action == PedalCommandAction.ACQUIRE and getattr(CS, "pedal_first_enabled_mono_time", 0) == 0:
          CS.pedal_first_enabled_mono_time = now_nanos
      except Exception:
        ctrl.pedal_authority.command_failed()
        ctrl._handle_pedal_unavailable(CS)
        ctrl._append_pedal_command(can_sends, CS, tesla_can.create_pedal_command(0, enable=0))
        ctrl.prev_pedal_di = 0.0
        _hold_for(ctrl).reset()
        pedal_action = PedalCommandAction.FAILURE

    elif pedal_action == PedalCommandAction.FAILURE:
      ctrl._handle_pedal_unavailable(CS)
      _hold_for(ctrl).reset()

    CS.pedal_authority_requested = authority_requested
    CS.pedal_authority_active = (
      ctrl.pedal_authority.state == PedalAuthorityState.ACTIVE
      and not getattr(getattr(CS, "engagement", None), "pedal_unavailable", False)
    )
    CS.pedal_authority_state = int(ctrl.pedal_authority.state)
    CS.pedal_authority_action = int(pedal_action)

  CS.vdas_limited_accel = float(hold_accel)
  CS.pedal_command_di = float(ctrl.prev_pedal_di)
  CS.pedal_brake_required = False
  return can_sends


def _long_update_with_uphill_hold(self, CC, CS, frame, tesla_can, can_bus_party, now_nanos=0):
  hold = _hold_for(self)
  if not uphill_hold_enabled():
    if hold.active or hold.hold_accel > 0.0 or hold.d_hold is not None:
      hold.reset()
    return _ORIG_CTRL_UPDATE(self, CC, CS, frame, tesla_can, can_bus_party, now_nanos)

  from openpilot.selfdrive.nap.coop_braking.coop_braking import lead_snapshot

  now = (now_nanos / 1e9) if now_nanos else time.monotonic()
  prev_t = getattr(self, "_nap_uphill_prev_t", None)
  dt = 0.01 if prev_t is None else max(0.0, min(0.1, now - prev_t))
  self._nap_uphill_prev_t = now

  engagement = getattr(CS, "engagement", None)
  coop = getattr(engagement, "_nap_coop_brake", None) if engagement is not None else None
  in_lead_hold = bool(coop is not None and getattr(coop, "lead_hold", False))
  engaged = bool(getattr(CS, "cruiseEnabled", False)) and not bool(getattr(CS, "enableLongControl", False))
  lead = lead_snapshot()
  lead_present = bool(lead is not None and lead.get("present", False))
  pitch_rad, pitch_valid = _extract_pitch(CC)

  inp = UphillHoldInputs(
    enabled=True,
    engaged=engaged,
    in_drive=_is_in_drive(CS),
    in_lead_hold=in_lead_hold,
    brake_pressed=_driver_brake(CS),
    gas_pressed=bool(getattr(getattr(CS, "out", None), "gasPressed", False)),
    lead_present=lead_present,
    d_rel=float(lead.get("dRel", 0.0) or 0.0) if lead_present else 0.0,
    v_lead=float(lead.get("vLead", 0.0) or 0.0) if lead_present else 0.0,
    v_ego=float(getattr(getattr(CS, "out", None), "vEgo", 0.0) or 0.0),
    pitch_rad=pitch_rad,
    pitch_valid=pitch_valid,
  )
  hold_accel = hold.update(inp, dt=dt)
  if hold_accel > 0.0:
    return _apply_hold_pedal(self, CC, CS, frame, tesla_can, now_nanos, hold_accel)

  return _ORIG_CTRL_UPDATE(self, CC, CS, frame, tesla_can, can_bus_party, now_nanos)


def install_uphill_hold() -> None:
  """Wrap PreAPLongController.update. Call after install_coop_braking()."""
  global _installed, _ORIG_CTRL_UPDATE
  if _installed:
    return
  from opendbc.car.tesla.preap.carcontroller import PreAPLongController
  _ORIG_CTRL_UPDATE = PreAPLongController.update
  PreAPLongController.update = _long_update_with_uphill_hold
  _installed = True


def uninstall_uphill_hold() -> None:
  """Test helper: restore PreAPLongController.update."""
  global _installed
  if not _installed:
    return
  from opendbc.car.tesla.preap.carcontroller import PreAPLongController
  PreAPLongController.update = _ORIG_CTRL_UPDATE
  _installed = False
