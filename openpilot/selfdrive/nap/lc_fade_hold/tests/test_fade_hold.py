"""NAP lane-change fade hold (supersedes PR #435).

Replay fixture lc_events.json.gz: every tipped lane change from the Dec 5 PM (route 0000004e),
Dec 5 AM (route 00000048) and Dec 8 AM (route 00000054) drives on ev-alpha. 6:14 PM and 6:30 PM
are rlog (20 Hz modelV2); the rest are qlog (2 Hz model interpolated, 10 Hz carState held).
Frame: [t, vEgo, steeringAngleDeg, torque - rest, steeringPressed, leftBlinker, rightBlinker,
stalk, latActive, enabled, laneLine y[0] x4, laneLineProbs x4, desiredCurvature, logged state].
"""
import gzip
import json
import types
from pathlib import Path

import pytest

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.desire_helper import DT_MDL, DesireHelper, LaneChangeState
from openpilot.selfdrive.controls.lib.lane_change_target import LOW_CONFIDENCE_CANCEL_S, STALL_REPULSE_S
from openpilot.selfdrive.nap.lc_fade_hold import fade_hold as FH
from openpilot.selfdrive.nap.lc_fade_hold.fade_hold import (
  HOLD_CEILING_S, HOLD_MIN_MOVE_M, OPPOSE_NM, PARAM_ENABLED, FadeHold,
)

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[4]
EVENTS = {e["name"]: e for e in json.load(gzip.open(HERE / "lc_events.json.gz", "rt"))}
FADE_EVENTS = ("dec05_1830_left_fade_stall", "dec08_0645_left_fade_stall")
OTHER_EVENTS = tuple(n for n in EVENTS if n not in FADE_EVENTS)
LEFT_LC = log.Desire.laneChangeLeft


class _Line:
  def __init__(self, y):
    self.y = [y] * 3


def _model(f):
  m = types.SimpleNamespace()
  m.laneLines = [_Line(y) for y in f[10]]
  m.laneLineProbs = list(f[11])
  m.action = types.SimpleNamespace(desiredCurvature=f[12])
  return m


def _cs(f):
  return types.SimpleNamespace(
    vEgo=f[1], steeringAngleDeg=f[2], steeringTorque=f[3], napRestTorqueNm=0.0, steeringPressed=bool(f[4]),
    leftBlinker=bool(f[5]), rightBlinker=bool(f[6]), turnSignalStalkState=f[7], leftBlindspot=False,
    rightBlindspot=False, handsOnLevel=1 if f[4] else 0, steeringTorqueEps=0.0)


def _replay(name, enabled):
  dh = DesireHelper()
  dh._fade_hold = FadeHold(enabled=enabled)
  rows = []
  for f in EVENTS[name]["frames"]:
    dh.update(_cs(f), bool(f[8]), 0.0, model=_model(f), engaged=bool(f[9]))
    rows.append((f[0], dh.lane_change_state, dh.desire, dh._fade_hold.holding,
                 None if dh.target is None else dh.target.dist_to_line_m))
  return rows


def _first_off_after_start(rows):
  started = False
  for t, st, *_ in rows:
    if st == LaneChangeState.laneChangeStarting:
      started = True
    elif started and st == LaneChangeState.off:
      return t
  return None


# ---------------------------------------------------------------- replay -----

@pytest.mark.parametrize("name", FADE_EVENTS)
def test_fade_events_are_held_past_the_old_cancel(name):
  base = _replay(name, False)
  hold = _replay(name, True)
  t_cancel = _first_off_after_start(base)
  assert t_cancel is not None
  at = [r for r in hold if r[0] >= t_cancel - 1e-6][0]
  # Old code dropped the change here; the hold keeps the change and its desire.
  assert at[3] is True
  assert at[1] == LaneChangeState.laneChangeStarting and at[2] == LEFT_LC
  assert _first_off_after_start(hold) > t_cancel + 0.3
  # The tracked line keeps closing while held (right line, not the next lane over).
  d = [r[4] for r in hold if r[3]]
  assert 0.0 < d[-1] <= d[0]


def test_dec05_1830_hold_reaches_within_a_metre_of_the_line():
  hold = _replay("dec05_1830_left_fade_stall", True)
  d = [r[4] for r in hold if r[3]]
  assert d[0] == pytest.approx(1.23, abs=0.1)
  assert min(d) < 1.0


@pytest.mark.parametrize("name", OTHER_EVENTS)
def test_successes_and_early_reversals_are_frame_identical(name):
  base = _replay(name, False)
  hold = _replay(name, True)
  assert [r[1:3] for r in base] == [r[1:3] for r in hold]
  assert not any(r[3] for r in hold)


@pytest.mark.parametrize("name", FADE_EVENTS)
def test_param_off_is_the_original_one_second_fade_cancel(name):
  base = _replay(name, False)
  t_cancel = _first_off_after_start(base)
  # Off: cancelled while the tracked line was still well short of crossing.
  before = [r for r in base if r[0] < t_cancel and r[4] is not None]
  assert before[-1][4] > 0.5


def test_hold_through_the_crossing_follows_the_crossed_line_on_every_logged_change(monkeypatch):
  """Stress: hold every fade (min move 0). The faint-line follow must see each crossing and
  finish on the target lane, never re-target the next lane over."""
  monkeypatch.setattr(FH, "HOLD_MIN_MOVE_M", 0.0)
  for name in ("dec05_0818_left", "dec05_0828a_left", "dec05_0828b_right", "dec05_1812_left", "dec05_1832_right"):
    rows = _replay(name, True)
    held = [r for r in rows if r[3]]
    assert held, name
    after = [r for r in rows if r[0] > held[-1][0] and r[4] is not None]
    assert after and min(r[4] for r in after) < -0.5, name           # crossed, by the crossed line
    assert all(r[4] < 0.5 for r in after), name                      # never a fresh line ahead
    assert rows[-1][1] == LaneChangeState.off, name                  # completed


# ------------------------------------------------------------- synthetic -----

W = 3.6


def _lines(x):
  """Ego lines for a car that has moved ``x`` m left of its start lane centre (+y right)."""
  world = [-W / 2 - k * W for k in range(4)] + [W / 2 + k * W for k in range(4)]
  rel = sorted(w + x for w in world)
  left = [y for y in rel if y < 0.0]
  right = [y for y in rel if y >= 0.0]
  return [left[-2], left[-1], right[0], right[1]]


def _m(x, p):
  m = types.SimpleNamespace()
  m.laneLines = [_Line(y) for y in _lines(x)]
  m.laneLineProbs = [p] * 4
  m.action = types.SimpleNamespace(desiredCurvature=0.0)
  return m


def _c(torque=0.0, pressed=False, left=True, lever=0, v=30.0):
  return types.SimpleNamespace(vEgo=v, steeringAngleDeg=0.0, steeringTorque=torque, napRestTorqueNm=0.0,
                               steeringPressed=pressed, leftBlinker=left, rightBlinker=False,
                               turnSignalStalkState=lever, leftBlindspot=False, rightBlindspot=False,
                               handsOnLevel=1 if pressed else 0, steeringTorqueEps=0.0)


def _start(enabled=True):
  dh = DesireHelper()
  dh._fade_hold = FadeHold(enabled=enabled)
  dh.update(_c(left=False), True, 0.0, model=_m(0, 0.95), engaged=True)
  dh.update(_c(lever=1), True, 0.0, model=_m(0, 0.95), engaged=True)
  dh.update(_c(lever=0), True, 0.0, model=_m(0, 0.95), engaged=True)
  dh.update(_c(torque=1.2, pressed=True), True, 0.0, model=_m(0, 0.95), engaged=True)
  assert dh.lane_change_state == LaneChangeState.laneChangeStarting and dh.target_locked
  return dh


def _run(dh, seconds, x_fn, p_fn, torque=0.0, lat=True, t0=0.0):
  out = []
  n = int(round(seconds / DT_MDL))
  for i in range(n):
    t = t0 + (i + 1) * DT_MDL
    dh.update(_c(torque=torque), lat if not callable(lat) else lat(t), 0.0, model=_m(x_fn(t), p_fn(t)), engaged=True)
    out.append((t, dh.lane_change_state, dh.desire, dh._fade_hold.holding))
  return out


def _end(out):
  return next((t for t, st, *_ in out if st == LaneChangeState.off), None)


def _ramp(rate, stop=None):
  return lambda t: rate * (min(t, stop) if stop is not None else t)


def test_fade_after_1m_is_held_and_fade_before_is_cancelled_at_1s():
  def fade(t):
    return 0.95 if t < 2.0 else 0.05
  # 0.6 m/s -> 1.2 m at the fade +1 s: held.
  out = _run(_start(), 5.0, _ramp(0.6, 2.3), fade)
  assert _end(out) is None and any(h for *_, h in out)
  # 0.3 m/s -> 0.9 m at the fade +1 s: original cancel at 1 s.
  out = _run(_start(), 5.0, _ramp(0.3), fade)
  assert _end(out) == pytest.approx(2.0 + LOW_CONFIDENCE_CANCEL_S, abs=0.11)
  assert HOLD_MIN_MOVE_M == 1.0


def test_hold_ends_at_the_six_second_ceiling_if_lines_never_return():
  out = _run(_start(), 8.0, _ramp(0.6, 2.0), lambda t: 0.95 if t < 1.5 else 0.05)
  end = _end(out)
  assert end == pytest.approx(HOLD_CEILING_S, abs=0.11)
  assert HOLD_CEILING_S == 6.0


def test_lat_drop_since_lock_means_no_hold():
  out = _run(_start(), 4.0, _ramp(0.7), lambda t: 0.95 if t < 2.0 else 0.05, lat=lambda t: not (0.5 < t < 0.7))
  assert not any(h for *_, h in out)
  assert _end(out) is not None and _end(out) <= 3.2


@pytest.mark.parametrize("nm,held", [(OPPOSE_NM, False), (OPPOSE_NM - 0.1, True)])
def test_any_opposing_torque_since_lock_means_no_hold(nm, held):
  dh = _start()
  _run(dh, 0.5, _ramp(0.7), lambda t: 0.95)
  dh.update(_c(torque=-nm), True, 0.0, model=_m(0.4, 0.95), engaged=True)
  out = _run(dh, 3.5, lambda t: 0.4 + 0.7 * min(t, 1.2), lambda t: 0.95 if t < 1.5 else 0.05, t0=0.55)
  assert any(h for *_, h in out) is held


def test_driver_cancels_still_win_during_a_hold():
  dh = _start()
  out = _run(dh, 3.2, _ramp(0.6, 2.2), lambda t: 0.95 if t < 2.0 else 0.05)
  assert out[-1][3] is True
  # Opposite stalk press cancels at once.
  dh.update(_c(lever=2), True, 0.0, model=_m(1.3, 0.05), engaged=True)
  assert dh.lane_change_state == LaneChangeState.off
  # Disengage cancels at once.
  dh = _start()
  _run(dh, 3.2, _ramp(0.6, 2.2), lambda t: 0.95 if t < 2.0 else 0.05)
  dh.update(_c(), True, 0.0, model=_m(1.3, 0.05), engaged=False)
  assert dh.lane_change_state == LaneChangeState.off


def test_stall_repulse_still_fires_inside_a_hold():
  out = _run(_start(), 5.8, _ramp(0.6, 1.8), lambda t: 0.95 if t < 1.9 else 0.05)
  held = [(t, d) for t, st, d, h in out if h]
  gaps = [t for t, d in held if d == log.Desire.none]
  assert len(gaps) == 1
  assert gaps[0] == pytest.approx(1.8 + STALL_REPULSE_S, abs=0.2)


def test_lines_returning_complete_the_change_on_the_target_lane():
  # Fade from 1.6 s to 3.6 s while the car keeps moving; lines back after the crossing.
  out = _run(_start(), 9.0, _ramp(0.8, 4.5), lambda t: 0.95 if (t < 1.6 or t > 3.6) else 0.05)
  assert any(h for *_, h in out)
  states = [st for _, st, *_ in out]
  assert LaneChangeState.laneChangeFinishing in states
  assert states[-1] == LaneChangeState.off


def test_disabled_is_identical_to_the_original_cancel():
  a = _run(_start(enabled=False), 5.0, _ramp(0.6, 2.3), lambda t: 0.95 if t < 2.0 else 0.05)
  assert _end(a) == pytest.approx(3.0, abs=0.11)


# ---------------------------------------------------------------- wiring -----

def _read(rel):
  return (REPO / rel).read_text()


def test_single_hook_in_desire_helper():
  src = _read("openpilot/selfdrive/controls/lib/desire_helper.py")
  assert src.count("self._fade_hold") == 3
  assert "pulse_gap = self._update_locked(suspended) and not self._fade_hold.blocks_repulse\n" in src
  assert "fade_hold = self._fade_hold.update(self.target, offsets, lateral_active, torque_nm)\n" in src
  assert "(self.target.low_confidence and not fade_hold)" in src


def test_param_default_on_and_ci_wired():
  assert PARAM_ENABLED == "NAPLaneChangeFadeHold"
  assert '{"NAPLaneChangeFadeHold", {PERSISTENT, BOOL, "1"}}' in _read("openpilot/common/nap_params_keys.h")
  wf = _read(".github/workflows/tests.yaml")
  assert "openpilot/selfdrive/nap/lc_fade_hold/tests/test_fade_hold.py" in wf
  assert "run: python .github/ci/nap_lc_fade_hold_mutations.py" in wf


def test_a_faint_line_jump_past_the_gate_is_not_followed():
  dh = _start()
  _run(dh, 3.2, _ramp(0.6, 2.2), lambda t: 0.95 if t < 2.0 else 0.05)
  assert dh._fade_hold.holding
  d0 = dh.target.dist_to_line_m
  # A faint re-index glitch: every line 1.5 m off where it was (past the 1.2 m gate).
  dh.update(_c(), True, 0.0, model=_m(1.32 + 1.5, 0.05), engaged=True)
  assert dh._fade_hold.holding
  assert dh.target.dist_to_line_m == pytest.approx(d0, abs=1e-6)


def _held_desires_after(out, t_from):
  return [d for t, st, d, h in out if h and t >= t_from]


def test_no_repulse_inside_a_hold_once_the_car_has_crossed():
  # Lines fade at 1.6 s; the car crosses (1.8 m) at ~2.6 s and then sits in the new lane short of
  # centre with faint lines until the ceiling: no fresh desire pulse into a second change.
  out = _run(_start(), 5.9, _ramp(0.7, 3.0), lambda t: 0.95 if t < 1.6 else 0.05)
  held = _held_desires_after(out, 0.0)
  assert held and all(d == LEFT_LC for d in held)
  assert any(st == LaneChangeState.laneChangeFinishing for _, st, *_ in out)


def test_no_repulse_inside_a_hold_when_the_faint_line_is_lost():
  # Car stalls at 1.2 m with the lines faded; from 2.5 s the faint lines are garbage (1.5 m off the
  # tracked line, past the gate), so the crossing is not freshly seen: no re-pulse.
  def x(t):
    return 1.2 + (1.5 if t >= 2.5 else 0.0) if t >= 2.0 else 0.6 * t
  out = _run(_start(), 5.9, x, lambda t: 0.95 if t < 1.9 else 0.05)
  held = _held_desires_after(out, 2.6)
  assert held and all(d == LEFT_LC for d in held)
