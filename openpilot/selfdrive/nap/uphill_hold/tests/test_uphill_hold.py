"""Unit and integration tests for opt-in uphill anti-rollback hold."""
from __future__ import annotations

import math
from types import SimpleNamespace

import pytest

from openpilot.selfdrive.nap.uphill_hold import uphill_hold as uh
from openpilot.selfdrive.nap.uphill_hold.uphill_hold import (
  FADE_OUT_DURATION_S,
  GAP_DEADBAND_M,
  MAX_HOLD_ACCEL_MS2,
  MAX_HOLD_DURATION_S,
  MIN_LEAD_GAP_M,
  MIN_UPHILL_PITCH_RAD,
  RAMP_UP_RATE_MS2_S,
  UphillHoldInputs,
  UphillRollbackHold,
)


def _base_inp(**overrides) -> UphillHoldInputs:
  kw = dict(
    enabled=True,
    engaged=True,
    in_drive=True,
    in_lead_hold=True,
    brake_pressed=False,
    gas_pressed=False,
    lead_present=True,
    d_rel=4.0,
    v_lead=0.0,
    v_ego=0.0,
    pitch_rad=math.radians(3.0),
    pitch_valid=True,
  )
  kw.update(overrides)
  return UphillHoldInputs(**kw)


def _activate_hold(ctrl: UphillRollbackHold, *, pitch_deg: float = 3.0, d0: float = 4.0) -> float:
  """Capture stop gap d0 and roll back smoothly past deadband until hold is active."""
  pitch = math.radians(pitch_deg)
  # Frame 0: capture d_hold
  assert ctrl.update(_base_inp(d_rel=d0, pitch_rad=pitch), dt=0.02) == 0.0
  d = d0
  out = 0.0
  for _ in range(40):
    d += 0.008  # gentle 0.4 m/s rollback
    out = ctrl.update(_base_inp(d_rel=d, pitch_rad=pitch), dt=0.02)
  assert ctrl.active
  assert out > 0.0
  return out


# ------------------------------------------------------------------ Core gates
def test_toggle_off_is_complete_noop():
  ctrl = UphillRollbackHold()
  d = 4.0
  for _ in range(50):
    d += 0.01
    out = ctrl.update(_base_inp(enabled=False, d_rel=d), dt=0.02)
    assert out == 0.0
    assert not ctrl.active
    assert ctrl.d_hold is None


@pytest.mark.parametrize("pitch_deg", [0.0, 0.5, 1.4, -1.0, -4.0])
def test_flat_crown_and_downhill_never_activate(pitch_deg: float):
  ctrl = UphillRollbackHold()
  d = 4.0
  for _ in range(60):
    d += 0.01
    out = ctrl.update(_base_inp(d_rel=d, pitch_rad=math.radians(pitch_deg)), dt=0.02)
    assert out == 0.0
    assert not ctrl.active


@pytest.mark.parametrize("bad_pitch,valid", [
  (float("nan"), True),
  (float("inf"), True),
  (math.radians(40.0), True),
  (math.radians(3.0), False),
])
def test_invalid_pitch_never_activates_and_cuts_if_active(bad_pitch: float, valid: bool):
  ctrl = UphillRollbackHold()
  for i in range(20):
    assert ctrl.update(_base_inp(d_rel=4.0 + i * 0.01, pitch_rad=bad_pitch, pitch_valid=valid), dt=0.02) == 0.0

  # Now activate on valid uphill, then corrupt pitch -> instant cutoff
  _activate_hold(ctrl)
  assert ctrl.update(_base_inp(d_rel=4.3, pitch_rad=bad_pitch, pitch_valid=valid), dt=0.02) == 0.0
  assert not ctrl.active


# ------------------------------------------------------------------ Physics & caps
def test_uphill_gentle_ramp_stabilizes_and_respects_slew_rate():
  ctrl = UphillRollbackHold()
  pitch = math.radians(3.0)
  dt = 0.02
  # Capture stop gap
  assert ctrl.update(_base_inp(d_rel=4.0, pitch_rad=pitch), dt=dt) == 0.0

  # Roll back gently past deadband (+0.15 m)
  d = 4.0
  prev_out = 0.0
  for _ in range(60):
    d += 0.005  # 0.25 m/s rollback
    out = ctrl.update(_base_inp(d_rel=d, pitch_rad=pitch), dt=dt)
    assert out - prev_out <= RAMP_UP_RATE_MS2_S * dt + 1e-6
    prev_out = out

  assert ctrl.active
  assert 0.0 < prev_out <= MAX_HOLD_ACCEL_MS2

  # Once rollback stops (gap steady at d), hold stays steady without ramping further
  settled = prev_out
  for _ in range(30):
    out = ctrl.update(_base_inp(d_rel=d, pitch_rad=pitch), dt=dt)
    assert abs(out - settled) < 1e-6


def test_steep_hill_respects_hard_torque_cap():
  ctrl = UphillRollbackHold()
  pitch = math.radians(10.0)
  dt = 0.02
  ctrl.update(_base_inp(d_rel=4.0, pitch_rad=pitch), dt=dt)
  d = 4.0
  max_seen = 0.0
  for _ in range(250):  # 5 s of continuous rollback
    d = min(10.0, d + 0.01)
    out = ctrl.update(_base_inp(d_rel=d, pitch_rad=pitch), dt=dt)
    max_seen = max(max_seen, out)
    assert out <= MAX_HOLD_ACCEL_MS2 + 1e-9
  assert abs(max_seen - MAX_HOLD_ACCEL_MS2) < 1e-6


def test_radar_single_frame_jump_does_not_trigger_lunge():
  ctrl = UphillRollbackHold()
  pitch = math.radians(3.0)
  assert ctrl.update(_base_inp(d_rel=4.0, pitch_rad=pitch), dt=0.02) == 0.0
  # Sudden +2.0 m single-frame radar spike
  assert ctrl.update(_base_inp(d_rel=6.0, pitch_rad=pitch), dt=0.02) == 0.0
  assert not ctrl.active
  # Back to normal 4.0 m on next frame
  assert ctrl.update(_base_inp(d_rel=4.0, pitch_rad=pitch), dt=0.02) == 0.0
  assert not ctrl.active

  # While active, a sudden +2.0 m spike holds previous output instead of lunging
  prev = _activate_hold(ctrl)
  out = ctrl.update(_base_inp(d_rel=6.5, pitch_rad=pitch), dt=0.02)
  assert out == prev


# ------------------------------------------------------------------ Safety cutoffs
def test_gap_shrinking_eases_off_and_below_d_hold_cuts_instantly():
  ctrl = UphillRollbackHold()
  prev = _activate_hold(ctrl, d0=4.0)
  # Gap starts shrinking -> hold eases off
  d = 4.30
  for _ in range(10):
    d -= 0.01
    out = ctrl.update(_base_inp(d_rel=d), dt=0.02)
  assert out < prev

  # Gap shrinks below d_hold - 0.05 m -> instant zero
  out = ctrl.update(_base_inp(d_rel=3.90), dt=0.02)
  assert out == 0.0
  assert not ctrl.active


def test_forward_ego_motion_cuts_instantly():
  ctrl = UphillRollbackHold()
  _activate_hold(ctrl, d0=4.0)
  # Ego moving forward at 0.30 m/s with constant gap -> instant zero
  out = ctrl.update(_base_inp(d_rel=4.32, v_ego=0.30), dt=0.02)
  assert out == 0.0
  assert not ctrl.active


@pytest.mark.parametrize("cutoff_kwargs", [
  {"brake_pressed": True},
  {"gas_pressed": True},
  {"engaged": False},
  {"in_drive": False},
  {"in_lead_hold": False},
  {"lead_present": False},
  {"v_lead": 0.5},
  {"v_lead": -0.4},
  {"d_rel": MIN_LEAD_GAP_M - 0.1},
  {"d_rel": 13.0},
  {"pitch_rad": math.radians(0.2)},
])
def test_instant_safety_cutoffs(cutoff_kwargs: dict):
  ctrl = UphillRollbackHold()
  _activate_hold(ctrl, d0=4.0)
  kw = dict(d_rel=4.32)
  kw.update(cutoff_kwargs)
  out = ctrl.update(_base_inp(**kw), dt=0.02)
  assert out == 0.0
  assert not ctrl.active
  assert ctrl.hold_accel == 0.0


def test_thermal_duration_timeout_fades_smoothly_and_latches():
  ctrl = UphillRollbackHold()
  dt = 0.02
  _activate_hold(ctrl, d0=4.0)
  d = 4.32

  # Hold steady for 60 s -> stays active until MAX_HOLD_DURATION_S
  steps_60s = int(round(MAX_HOLD_DURATION_S / dt))
  last = ctrl.hold_accel
  for _ in range(steps_60s):
    last = ctrl.update(_base_inp(d_rel=d), dt=dt)
  assert last > 0.0

  # Next 3 s should smoothly fade to 0
  fade_vals = []
  for _ in range(int(round(FADE_OUT_DURATION_S / dt)) + 5):
    fade_vals.append(ctrl.update(_base_inp(d_rel=d), dt=dt))
  assert fade_vals[0] < last
  assert fade_vals[-1] == 0.0
  assert ctrl.timed_out
  assert not ctrl.active

  # Even if rollback resumes in the same stop, stays timed out at 0
  for i in range(20):
    assert ctrl.update(_base_inp(d_rel=d + i * 0.01), dt=dt) == 0.0

  # Ending lead_hold resets timeout for the next stop
  assert ctrl.update(_base_inp(in_lead_hold=False, d_rel=d), dt=dt) == 0.0
  assert not ctrl.timed_out


# ------------------------------------------------------------------ Integration & Release Mode
def test_preap_long_controller_wrapper_and_pullaway_handoff(monkeypatch):
  from opendbc.car.tesla.preap.carcontroller import PreAPLongController
  from opendbc.car.tesla.preap.nap_conf import nap_conf
  monkeypatch.setattr(type(nap_conf), "use_pedal", property(lambda self: True))
  monkeypatch.setattr(type(nap_conf), "pedal_factor", property(lambda self: 1.0))

  uh.uninstall_uphill_hold()
  uh.install_uphill_hold()
  try:
    ctrl = PreAPLongController()
    sent_cmds: list[tuple[float, int]] = []

    class FakeTeslaCAN:
      def create_pedal_command(self, pedal_cmd, enable=0):
        sent_cmds.append((float(pedal_cmd), int(enable)))
        return (0x551, bytes([0, 0, 0, 0, 0, 0]), 0)

    coop = SimpleNamespace(lead_hold=True)
    engagement = SimpleNamespace(_nap_coop_brake=coop, pedal_unavailable=False)
    pedal_fb = SimpleNamespace(available=True, interceptor_state=0, idx=1, torque_level=0.0)
    CS = SimpleNamespace(
      cruiseEnabled=True,
      enableLongControl=False,
      real_brake_pressed=False,
      pedal_interceptor_value=0.0,
      pedal_first_enabled_mono_time=0,
      pedal_command_counter=0,
      cruise_buttons=0,
      prev_cruise_buttons=0,
      pedal=pedal_fb,
      engagement=engagement,
      out=SimpleNamespace(
        gasPressed=False,
        brakePressed=False,
        driverBrakeApplied=False,
        vEgo=0.0,
        aEgo=0.0,
        gearShifter=SimpleNamespace(name="drive"),
      ),
    )
    CC = SimpleNamespace(
      longActive=False,
      orientationNED=[0.0, math.radians(4.0), 0.0],
      actuators=SimpleNamespace(accel=0.0),
    )
    can = FakeTeslaCAN()

    lead_state = {"present": True, "dRel": 4.0, "vLead": 0.0, "vRel": 0.0}
    monkeypatch.setattr("openpilot.selfdrive.nap.coop_braking.coop_braking.lead_snapshot", lambda: dict(lead_state))

    # 1. Toggle OFF -> completely no-op, no enable=1 pedal commands
    monkeypatch.setattr(uh, "uphill_hold_enabled", lambda: False)
    for i in range(10):
      lead_state["dRel"] = 4.0 + i * 0.03
      ctrl.update(CC, CS, frame=i * 2, tesla_can=can, can_bus_party=0, now_nanos=int((1.0 + i * 0.02) * 1e9))
    assert not any(en == 1 for _, en in sent_cmds)

    # 2. Toggle ON -> uphill rollback triggers gentle enable=1 hold command
    sent_cmds.clear()
    lead_state["dRel"] = 4.0
    monkeypatch.setattr(uh, "uphill_hold_enabled", lambda: True)
    max_di = float(ctrl.vdas._feedforward(MAX_HOLD_ACCEL_MS2, 0.0))
    for i in range(60):
      lead_state["dRel"] = 4.0 + i * 0.008
      pedal_fb.idx = i + 2
      ctrl.update(CC, CS, frame=i * 2, tesla_can=can, can_bus_party=0, now_nanos=int((2.0 + i * 0.02) * 1e9))
    enabled_cmds = [(cmd, en) for cmd, en in sent_cmds if en == 1]
    assert len(enabled_cmds) > 0
    assert ctrl.prev_pedal_di > 0.0
    # Strictly capped at MAX_HOLD_ACCEL_MS2 feedforward (no double-counted g*sin(pitch))
    assert ctrl.prev_pedal_di <= max_di + 1e-6

    # 3. Lead pulls away -> coop_braking ends lead_hold & resumes long -> clean handoff
    coop.lead_hold = False
    CS.enableLongControl = True
    CC.longActive = True
    CC.actuators.accel = 0.4
    lead_state["vLead"] = 1.2
    pedal_fb.idx = 99
    ctrl.update(CC, CS, frame=122, tesla_can=can, can_bus_party=0, now_nanos=int(4.0 * 1e9))
    assert not ctrl._nap_uphill_hold.active
    assert ctrl._nap_uphill_hold.hold_accel == 0.0
  finally:
    uh.uninstall_uphill_hold()


def test_alpha_only_release_mode_registration():
  from openpilot.selfdrive.ev.driver_profiles.params_allowlist import TRACKED_PROFILE_PARAMS
  from openpilot.selfdrive.ev.driver_profiles.release_sync import FALLBACK_MANIFEST
  from openpilot.selfdrive.ev.driver_profiles.release_visibility import CONTROL_ATTRS
  from openpilot.selfdrive.ev.settings_backup.backup import EV_ONLY_KEYS

  assert TRACKED_PROFILE_PARAMS.get("EVUphillRollbackHold") == "bool"
  assert "EVUphillRollbackHold" in FALLBACK_MANIFEST["alpha_only_keys"]
  assert "EVUphillRollbackHold" not in FALLBACK_MANIFEST["release_keys"]
  assert CONTROL_ATTRS.get("EVUphillRollbackHold") == "_speed_following_page._uphill_rollback_hold"
  assert "EVUphillRollbackHold" in EV_ONLY_KEYS
