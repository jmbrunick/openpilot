"""Gap Lock authority (gap_lock_authority.py, NAPGapLockAuthority default On).

While Gap Lock holds a solid radar target it owns longitudinal: no curve
ceilings, no MAX, no model-confidence / model-path terms. Target lost:
hold current speed for 4 s (a lead in front may only brake it), resume if
the target comes back, then clear. Brake, gas, cancel or disengage clear at
once. FCW and a closer cut-in still win.
"""
import pytest

from openpilot.selfdrive.controls.lib import gap_lock_authority as gla
from openpilot.selfdrive.controls.lib.gap_lock import GAP_LOCK_ABSENT_S, GapLockLatch
from openpilot.selfdrive.controls.lib.unified_lead import UnifiedLeadController, unified_follow_desired
from openpilot.selfdrive.controls.tests.test_curve_follow_planner import (
  BEND, DT, STRAIGHT, _arm_gap_lock, _authority_off, _long_on,
)
from openpilot.selfdrive.controls.tests.test_curve_preview import _set_model_path
from openpilot.selfdrive.controls.tests.test_unified_lead_planner import (
  _ConstantAccelerationMpc, _capture_lead_free, _own_lead, _planner,
)

LOCK_M = 30.0
V = 20.0


def _drop_lead(inputs):
  lead = inputs["radarState"].leadOne
  lead.present = False
  lead.radar = False
  lead.radarTrackId = -1


def _run(n, hook, *, bend=STRAIGHT, mpc_accel=0.4, off=False, monkeypatch=None):
  """Arm once at k == 0 (the latch then runs on its own). Rows: (a, gap_m, mode, lead_free)."""
  planner, inputs, params = _planner(V, accel=mpc_accel)
  params.curve_follow = 2
  free = _capture_lead_free(monkeypatch, planner) if monkeypatch is not None else None
  s = 0.0
  rows = []
  for k in range(n):
    _set_model_path(inputs["modelV2"], V, s, bend)
    if k == 0:
      _arm_gap_lock(planner, inputs, LOCK_M)
      if off:
        _authority_off(planner)
    hook(k, planner, inputs)
    planner.update(inputs)
    rows.append((float(planner.output_a_target), planner._gap_lock.gap_m, planner._gap_auth.frame.mode,
                 free[-1] if free else None))
    s += V * DT
  return planner, inputs, rows


# ---- param / mode -----------------------------------------------------------

class _P:
  def __init__(self, v):
    self.v = v

  def get_bool(self, key):
    assert key == gla.PARAM_KEY
    if isinstance(self.v, Exception):
      raise self.v
    return self.v


def test_param_is_on_by_default_and_only_an_explicit_zero_turns_it_off():
  assert gla.authority_param_enabled(_P(True))
  assert gla.authority_param_enabled(_P(None))  # unset / missing key
  assert gla.authority_param_enabled(_P(KeyError("NAPGapLockAuthority")))
  assert not gla.authority_param_enabled(_P(False))


def test_param_default_on_in_the_keys_header():
  import pathlib
  hdr = (pathlib.Path(__file__).resolve().parents[3] / "common/nap_params_keys.h").read_text()
  assert '{"NAPGapLockAuthority", {PERSISTENT, BOOL, "1"}}' in hdr


def test_mode_needs_the_locked_radar_track():
  auth = gla.GapLockAuthority()
  latch = GapLockLatch()

  class L:
    radar = True
    radarTrackId = 7

  assert auth.update(enabled=True, latch=latch, lead=L, live=True).mode == gla.MODE_OFF
  latch.gap_m, latch.track_id = 25.0, 7
  assert auth.update(enabled=True, latch=latch, lead=L, live=True).mode == gla.MODE_OWN
  assert latch.absent_s == gla.AUTHORITY_ABSENT_S == 4.0
  L.radarTrackId = 8  # a different car (cut-in) is never owned
  assert auth.update(enabled=True, latch=latch, lead=L, live=True).mode == gla.MODE_HOLD
  L.radarTrackId = 7
  L.radar = False  # vision-only reading of the same id
  assert auth.update(enabled=True, latch=latch, lead=L, live=True).mode == gla.MODE_HOLD
  L.radar = True
  assert auth.update(enabled=True, latch=latch, lead=L, live=False).mode == gla.MODE_HOLD
  assert auth.update(enabled=False, latch=latch, lead=L, live=True).mode == gla.MODE_OFF
  assert latch.absent_s == GAP_LOCK_ABSENT_S == 2.0


def test_hold_command_never_accelerates():
  assert gla.hold_command(None) == 0.0
  assert gla.hold_command(0.8) == 0.0
  assert gla.hold_command(-1.2) == -1.2


# ---- target lost: hold current speed 4 s -----------------------------------

LOST = 40
N_HOLD = int(gla.AUTHORITY_ABSENT_S / DT)


@pytest.mark.parametrize("bend", [STRAIGHT, BEND])
def test_target_lost_holds_current_speed_for_four_seconds_then_clears(bend, monkeypatch):
  def hook(k, planner, inputs):
    _long_on(inputs)
    if k < LOST:
      _own_lead(inputs, LOCK_M, V, track=1)
    else:
      _drop_lead(inputs)

  planner, _, rows = _run(LOST + N_HOLD + 40, hook, bend=bend, monkeypatch=monkeypatch)
  hold = rows[LOST:LOST + N_HOLD - 2]
  assert all(r[1] == LOCK_M for r in hold)
  assert all(r[2] == gla.MODE_HOLD for r in hold)
  # Current speed: no climb toward MAX (lead-free wants +0.4) and no curve brake.
  assert all(-0.1 <= r[0] <= 1e-9 for r in hold), [round(r[0], 3) for r in hold]
  if bend is BEND:
    assert min(r[3] for r in hold) < -0.5  # the bend would have slowed the car
  # After 4 s the lock is gone and the normal law (lead-free here) is back.
  after = rows[LOST + N_HOLD + 4:]
  assert all(r[1] is None and r[2] == gla.MODE_OFF for r in after)
  assert all(r[0] == pytest.approx(r[3]) for r in after)
  assert planner._gap_lock.gap_m is None


def test_authority_off_keeps_the_two_second_clear(monkeypatch):
  def hook(k, planner, inputs):
    _long_on(inputs)
    if k < LOST:
      _own_lead(inputs, LOCK_M, V, track=1)
    else:
      _drop_lead(inputs)

  _, _, rows = _run(LOST + 80, hook, off=True, monkeypatch=monkeypatch)
  assert rows[LOST + 30][1] == LOCK_M
  assert all(r[1] is None for r in rows[LOST + 45:])
  # No hold: the lead-free command (+0.4 climb) is published while the lock waits.
  assert max(r[0] for r in rows[LOST:LOST + 30]) > 0.2


def test_a_new_faster_lead_during_the_hold_cannot_pull_the_car_forward(monkeypatch):
  """The locked car changes lanes and reveals a faster car farther ahead: hold, do not chase."""
  def hook(k, planner, inputs):
    _long_on(inputs)
    if k < LOST:
      _own_lead(inputs, LOCK_M, V, track=1)
    else:
      _own_lead(inputs, 60.0, V + 5.0, track=2)

  _, _, rows = _run(LOST + N_HOLD - 4, hook, monkeypatch=monkeypatch)
  hold = rows[LOST:]
  assert all(r[2] == gla.MODE_HOLD for r in hold)
  assert all(r[0] <= 1e-9 for r in hold)


@pytest.mark.parametrize("bend", [STRAIGHT, BEND])
def test_target_returns_inside_the_window_and_the_lock_resumes(bend, monkeypatch):
  back = LOST + 40  # 2 s gone

  def hook(k, planner, inputs):
    _long_on(inputs)
    if k < LOST:
      _own_lead(inputs, LOCK_M, V, track=1)
    elif k < back:
      _drop_lead(inputs)
    else:
      _own_lead(inputs, LOCK_M + 8.0, V + 3.0, track=1)

  planner, _, rows = _run(back + N_HOLD + 20, hook, bend=bend, monkeypatch=monkeypatch)
  assert all(r[2] == gla.MODE_HOLD for r in rows[LOST + 2:back])
  resumed = rows[back + 1:]
  assert all(r[1] == LOCK_M and r[2] == gla.MODE_OWN for r in resumed)
  # It picks up from the hold (0), not from the lead-free MAX / curve command.
  assert min(r[0] for r in resumed[:10]) >= -0.05
  if bend is BEND:
    assert max(r[3] for r in resumed[:10]) < -0.5
  # The lock closes the opened gap again (accelerates), it is not the hold.
  assert max(r[0] for r in resumed) > 0.2
  assert planner._gap_lock.gap_m == LOCK_M


def test_lock_accelerates_in_a_turn_like_on_a_straight(monkeypatch):
  """No turn accel cap while owned: the locked lead pulls away mid-turn and the lock closes the gap."""
  def run(curv, bend):
    def hook(k, planner, inputs):
      _long_on(inputs)
      inputs["controlsState"].curvature = curv
      inputs["carState"].steeringAngleDeg = 25.0 if curv else 0.0
      _own_lead(inputs, LOCK_M + 10.0, V + 4.0, track=1)
    return _run(80, hook, bend=bend, monkeypatch=monkeypatch)
  planner, _, turn = run(1.0 / 45.0, (0.0, 500.0, 1.0 / 45.0))
  assert planner._turn_a_max is not None and planner._turn_a_max < 0.3  # the turn clip is binding
  flat = run(0.0, STRAIGHT)[2]
  assert all(r[2] == gla.MODE_OWN for r in turn[2:])
  assert max(abs(a[0] - b[0]) for a, b in zip(turn, flat, strict=True)) <= 1e-9
  assert max(r[0] for r in turn) > 0.5


@pytest.mark.parametrize("speed_scale", [1.0, 1.12, 1.25])
def test_lock_ignores_the_scaled_curve_ceilings(speed_scale, monkeypatch):
  """NAPCurveSpeedScale (#440) scales curve follow, the curve cap and the turn +a limit. While the
  lock owns, none of them apply, so the locked command in a bend is the same at every scale and the
  same as on a straight. With authority off the scale does reach the command (the ceilings bind)."""
  from openpilot.selfdrive.controls.lib import longitudinal_planner as lp
  from openpilot.selfdrive.nap.curve_speed import scale as css
  monkeypatch.setattr(lp, "refresh_curve_speed_scale", lambda _p: css.set_scale(speed_scale))
  bend = (0.0, 500.0, 1.0 / 45.0)

  def run(curv, path, off=False):
    def hook(k, planner, inputs):
      _long_on(inputs)
      inputs["controlsState"].curvature = curv
      inputs["carState"].steeringAngleDeg = 25.0 if curv else 0.0
      _own_lead(inputs, LOCK_M + 10.0, V + 4.0, track=1)
    return _run(80, hook, bend=path, off=off, monkeypatch=monkeypatch)[2]
  turn = run(1.0 / 45.0, bend)
  flat = run(0.0, STRAIGHT)
  assert css.get_scale() == pytest.approx(speed_scale)
  assert all(r[2] == gla.MODE_OWN for r in turn[2:])
  assert max(abs(a[0] - b[0]) for a, b in zip(turn, flat, strict=True)) <= 1e-9
  off = run(1.0 / 45.0, bend, off=True)
  assert max(r[0] for r in off[10:]) < max(r[0] for r in turn[10:]) - 0.3


# ---- driver input clears at once --------------------------------------------

@pytest.mark.parametrize("how", ["gas", "brake", "disengage"])
def test_driver_input_clears_the_lock_immediately(how, monkeypatch):
  at = 30

  def hook(k, planner, inputs):
    cs = inputs["carState"]
    _long_on(inputs)
    _own_lead(inputs, LOCK_M + 5.0, V + 2.0, track=1)
    if k >= at:
      if how == "gas":
        cs.gasPressed = True
        cs.enableLongControl = False
      elif how == "brake":
        cs.brakePressed = True
        cs.enableLongControl = False
      else:
        cs.cruiseState.enabled = False

  _, _, rows = _run(at + 20, hook, monkeypatch=monkeypatch)
  assert all(r[2] == gla.MODE_OWN for r in rows[2:at])
  assert all(r[1] is None and r[2] == gla.MODE_OFF for r in rows[at:])


# ---- safety still wins -----------------------------------------------------

def test_a_closer_cut_in_is_not_owned_and_still_brakes(monkeypatch):
  cut = 40

  def hook(k, planner, inputs):
    _long_on(inputs)
    if k < cut:
      _own_lead(inputs, LOCK_M, V, track=1)
    else:
      _own_lead(inputs, 12.0, V - 6.0, track=2)

  _, _, rows = _run(cut + 30, hook, monkeypatch=monkeypatch)
  assert all(r[2] == gla.MODE_OWN for r in rows[2:cut])
  assert all(r[2] == gla.MODE_HOLD for r in rows[cut:])
  assert min(r[0] for r in rows[cut:cut + 20]) < -1.0


@pytest.mark.parametrize("lost", [False, True])
def test_fcw_takes_the_deeper_lead_free_command(lost, monkeypatch):
  at = 30

  def hook(k, planner, inputs):
    _long_on(inputs)
    if lost and k >= at:
      _drop_lead(inputs)
    else:
      _own_lead(inputs, LOCK_M + 8.0, V + 3.0, track=1)  # the lock wants +a
    if k == at:
      planner.mpc = _ConstantAccelerationMpc(V, -3.0)
      planner.mpc.crash_cnt = 3

  planner, _, rows = _run(at + 20, hook, monkeypatch=monkeypatch)
  assert planner.fcw
  assert rows[at - 1][0] > 0.1
  for a, _gap, mode, free in rows[at:]:
    assert mode == (gla.MODE_HOLD if lost else gla.MODE_OWN)
    assert a <= free + 1e-9
  assert min(r[0] for r in rows[at:]) < -1.0


# ---- inside the law: model terms bypassed, MAX bypassed when pulling away ---

@pytest.mark.parametrize("case", [
  (90.0, 25.0, 21.0, -2.5, 40.0),   # far braking lead, gap well past the lock
  (100.0, 22.0, 14.0, -1.5, 80.0),  # remote fast close: trust-bound territory
  (110.0, 22.0, 17.0, -3.5, 80.0),  # remote fast close, harder lead brake
  (100.0, 25.0, 24.0, -4.5, 40.0),  # far rapid lead brake: path-credit territory
])
def test_locked_law_ignores_the_model_path_and_model_quality(case):
  """A locked lead the model path calls off-path or leaving: same command as dead on-path."""
  g, ve, vl, al, lock = case
  base = unified_follow_desired(g, ve, vl, al, 1.45, path_lat=0.0, model_prob=1.0,
                                v_ceiling=None, gap_set_override_m=lock, lock_owns=True, radar=True)
  for path_lat, leave_w, prob in ((2.6, 0.0, 1.0), (0.0, 0.9, 1.0), (3.5, 0.8, 0.2), (1.8, 0.0, 1.0)):
    owned = unified_follow_desired(g, ve, vl, al, 1.45, path_lat=path_lat, leave_w=leave_w, model_prob=prob,
                                   v_ceiling=None, gap_set_override_m=lock, lock_owns=True, radar=True)
    assert owned == pytest.approx(base, abs=1e-12), (path_lat, leave_w, prob)
  plain = unified_follow_desired(g, ve, vl, al, 1.45, path_lat=2.6, model_prob=1.0,
                                 v_ceiling=None, gap_set_override_m=lock, lock_owns=False, radar=True)
  assert plain > base + 0.05  # the model terms soften an unowned lock


def _owned_controller(path_lat, lock_owns=True):
  ctl = UnifiedLeadController()
  out = []
  for _ in range(80):
    out.append(ctl.step(dt=DT, present=True, gap=42.0, v_ego=24.0, v_lead=25.0, a_lead=0.0, t_follow=1.45,
                        lead_id=("radar", 3), seed_a=0.0, v_ceiling=None, gap_set_override_m=30.0,
                        path_lat=path_lat, model_prob=1.0, radar=True, lock_owns=lock_owns))
  return out


def test_locked_controller_skips_the_model_confidence_blend():
  """The model path calls the locked car off-path: the owned command is the on-path one, frame for frame."""
  on_path = _owned_controller(0.0)
  for off in (2.6, 3.5):
    assert _owned_controller(off) == pytest.approx(on_path, abs=1e-12)
  assert max(on_path) > 0.3
  assert max(_owned_controller(3.5, lock_owns=False)) < 0.1


def test_locked_law_keeps_the_hard_decel_floor_for_a_remote_lead():
  """Radar-only trust: a remote locked lead still cannot brake past its kinematic floor at full depth."""
  owned = unified_follow_desired(105.0, 30.0, 24.0, -4.5, 1.45, gap_set_override_m=40.0, lock_owns=True)
  near = unified_follow_desired(45.0, 30.0, 24.0, -4.5, 1.45, gap_set_override_m=40.0, lock_owns=True)
  assert near < owned


def _pullaway(lock_owns):
  ctl = UnifiedLeadController()
  out = []
  for _ in range(60):
    out.append(ctl.step(dt=DT, present=True, gap=34.0, v_ego=26.0, v_lead=29.0, a_lead=0.4, t_follow=1.45,
                        lead_id=("radar", 5), seed_a=0.0, v_ceiling=24.0, gap_set_override_m=30.0,
                        lock_owns=lock_owns))
  return ctl, out


def test_pulling_away_branch_does_not_apply_max_while_owned():
  ctl, owned = _pullaway(True)
  assert ctl.pulling_away
  _, plain = _pullaway(False)
  assert max(plain) <= 1e-9  # MAX (24 m/s < 26 m/s) held the old pull-away branch down
  assert max(owned) > 0.05
