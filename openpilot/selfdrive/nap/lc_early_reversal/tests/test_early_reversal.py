"""NAP lane-change early reversal (supersedes PR #435).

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
from openpilot.selfdrive.nap.lc_early_reversal.early_reversal import (
  CANCEL_NOTICE_SIGNAL, MAX_PROGRESS_M, MIN_LC_S, NOTICE_S, PARAM_ENABLED, RETRY_DELAY_S, REVERSAL_K,
  REVERSAL_SUSTAIN_S, EarlyReversal,
)

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[4]
EVENTS = {e["name"]: e for e in json.load(gzip.open(HERE / "lc_events.json.gz", "rt"))}
REVERSALS = ("dec05_0816_left_early_reversal", "dec05_1814_left_early_reversal")
OTHER_EVENTS = tuple(n for n in EVENTS if n not in REVERSALS)
LEFT_LC = log.Desire.laneChangeLeft
EventName = log.OnroadEvent.EventName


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
  dh._early_reversal = EarlyReversal(enabled=enabled)
  rows = []
  for f in EVENTS[name]["frames"]:
    dh.update(_cs(f), bool(f[8]), 0.0, model=_model(f), engaged=bool(f[9]))
    rows.append((f[0], dh.lane_change_state, dh.desire, dh.signals_remaining))
  return rows, dh._early_reversal


def _t_first(rows, pred):
  return next((r[0] for r in rows if pred(r)), None)


# ---------------------------------------------------------------- replay -----

@pytest.mark.parametrize("name", REVERSALS)
def test_logged_early_reversals_end_about_1s_after_the_start(name):
  base, _ = _replay(name, False)
  rows, er = _replay(name, True)
  t_lock = _t_first(rows, lambda r: r[1] == LaneChangeState.laneChangeStarting)
  t_abort = _t_first(rows, lambda r: r[3] == CANCEL_NOTICE_SIGNAL)
  assert t_abort is not None and er.aborts >= 1
  assert MIN_LC_S + REVERSAL_SUSTAIN_S - 0.01 <= t_abort - t_lock <= 1.2
  at = [r for r in rows if r[0] >= t_abort - 1e-6][0]
  assert at[1] == LaneChangeState.off and at[2] == log.Desire.none
  # Old code kept the refused change (blinker + desire) running for 4+ s.
  t_base_end = _t_first([r for r in base if r[0] > t_lock], lambda r: r[1] == LaneChangeState.off)
  assert t_base_end - t_lock > 4.0


def test_dec05_1814_retry_once_while_the_signal_lamp_is_still_on():
  rows, er = _replay("dec05_1814_left_early_reversal", True)
  assert er.retries == 1 and er.aborts == 1
  t_abort = _t_first(rows, lambda r: r[3] == CANCEL_NOTICE_SIGNAL)
  t_retry = _t_first([r for r in rows if r[0] > t_abort], lambda r: r[1] == LaneChangeState.laneChangeStarting)
  assert t_retry - t_abort == pytest.approx(RETRY_DELAY_S, abs=0.11)


@pytest.mark.parametrize("name", OTHER_EVENTS)
def test_successes_and_fade_stalls_are_frame_identical(name):
  base, _ = _replay(name, False)
  rows, er = _replay(name, True)
  assert [r[1:] for r in base] == [r[1:] for r in rows]
  assert er.aborts == 0


# ------------------------------------------------------------- synthetic -----

W = 3.6


def _lines(x):
  world = [-W / 2 - k * W for k in range(4)] + [W / 2 + k * W for k in range(4)]
  rel = sorted(w + x for w in world)
  left = [y for y in rel if y < 0.0]
  right = [y for y in rel if y >= 0.0]
  return [left[-2], left[-1], right[0], right[1]]


def _m(x, k, p=0.95):
  m = types.SimpleNamespace()
  m.laneLines = [_Line(y) for y in _lines(x)]
  m.laneLineProbs = [p] * 4
  m.action = types.SimpleNamespace(desiredCurvature=k)
  return m


def _c(torque=0.0, pressed=False, left=True, right=False, lever=0, v=30.0):
  return types.SimpleNamespace(vEgo=v, steeringAngleDeg=0.0, steeringTorque=torque, napRestTorqueNm=0.0,
                               steeringPressed=pressed, leftBlinker=left, rightBlinker=right,
                               turnSignalStalkState=lever, leftBlindspot=False, rightBlindspot=False,
                               handsOnLevel=1 if pressed else 0, steeringTorqueEps=0.0)


def _start(road_k=0.0, enabled=True):
  dh = DesireHelper()
  dh._early_reversal = EarlyReversal(enabled=enabled)
  for _ in range(25):
    dh.update(_c(left=False), True, 0.0, model=_m(0, road_k), engaged=True)
  dh.update(_c(lever=1), True, 0.0, model=_m(0, road_k), engaged=True)
  dh.update(_c(lever=0), True, 0.0, model=_m(0, road_k), engaged=True)
  dh.update(_c(torque=1.2, pressed=True), True, 0.0, model=_m(0, road_k - 3e-4), engaged=True)
  assert dh.lane_change_state == LaneChangeState.laneChangeStarting and dh.target_locked
  return dh


def _run(dh, seconds, k_fn, x_fn=lambda t: 0.0, cs_fn=lambda t: _c(), lat=lambda t: True, t0=0.0):
  out = []
  for i in range(int(round(seconds / DT_MDL))):
    t = t0 + (i + 1) * DT_MDL
    dh.update(cs_fn(t), lat(t), 0.0, model=_m(x_fn(t), k_fn(t)), engaged=True)
    out.append((t, dh.lane_change_state, dh.desire, dh.signals_remaining))
  return out


def _aborted(out):
  return _t_first(out, lambda r: r[3] == CANCEL_NOTICE_SIGNAL)


AWAY = REVERSAL_K + 1.0e-4   # left change: away from the change is positive (right)


@pytest.mark.parametrize("dur,aborts", [(REVERSAL_SUSTAIN_S - 0.06, False), (REVERSAL_SUSTAIN_S + 0.06, True)])
def test_away_curvature_must_last_0p3s(dur, aborts):
  out = _run(_start(), 3.0, lambda t: AWAY if 0.6 <= t < 0.6 + dur else -3e-4)
  assert (_aborted(out) is not None) is aborts


def test_not_in_the_first_half_second():
  out = _run(_start(), 3.0, lambda t: AWAY if t < 0.45 else -3e-4)
  assert _aborted(out) is None
  out = _run(_start(), 3.0, lambda t: AWAY)
  assert _aborted(out) == pytest.approx(MIN_LC_S + REVERSAL_SUSTAIN_S, abs=0.11)


def test_not_once_the_car_is_half_a_metre_over():
  # Straightening once well under way is normal, not a refusal.
  out = _run(_start(), 3.0, lambda t: AWAY if t >= 1.0 else -3e-4, x_fn=lambda t: min(t, 1.0) * 0.6)
  assert _aborted(out) is None
  out = _run(_start(), 3.0, lambda t: AWAY if t >= 1.0 else -3e-4, x_fn=lambda t: min(t, 1.0) * 0.4)
  assert _aborted(out) is not None
  assert MAX_PROGRESS_M == 0.5


def test_measured_against_the_road_curve_not_zero():
  # Left change on a right-hand bend (road +4e-4): plan still +2e-4 is toward the change. No abort.
  out = _run(_start(road_k=4e-4), 3.0, lambda t: 2e-4)
  assert _aborted(out) is None
  # On a left bend (road -4e-4), easing to -1e-4 is turning away by 3e-4: abort.
  out = _run(_start(road_k=-4e-4), 3.0, lambda t: -1e-4)
  assert _aborted(out) is not None


def test_not_while_lat_is_down():
  out = _run(_start(), 3.0, lambda t: AWAY, lat=lambda t: False)
  assert _aborted(out) is None


def test_abort_is_clean_notice_lasts_2s_and_blinker_released():
  dh = _start()
  out = _run(dh, 1.0, lambda t: AWAY, cs_fn=lambda t: _c(left=False))
  t_abort = _aborted(out)
  assert t_abort is not None
  assert dh.lane_change_state == LaneChangeState.off and dh.desire == log.Desire.none
  assert DesireHelper.lane_change_keep_blinker(dh.lane_change_state, dh.lane_change_direction) == (False, False)
  out = _run(dh, 3.0, lambda t: 0.0, cs_fn=lambda t: _c(left=False), t0=1.0)
  shown = [r[0] for r in out if r[3] == CANCEL_NOTICE_SIGNAL]
  assert shown and shown[-1] - t_abort == pytest.approx(NOTICE_S, abs=0.11)
  assert out[-1][3] != CANCEL_NOTICE_SIGNAL


def _abort_then(cs_after, seconds=3.0):
  dh = _start()
  _run(dh, 1.0, lambda t: AWAY)
  assert dh.lane_change_state == LaneChangeState.off
  out = _run(dh, seconds, lambda t: -3e-4, cs_fn=cs_after, t0=1.0)
  return dh, out


def test_one_retry_about_1p5s_later_if_the_lamp_is_still_on():
  dh, out = _abort_then(lambda t: _c(left=True))
  t_retry = _t_first(out, lambda r: r[1] == LaneChangeState.laneChangeStarting)
  assert t_retry is not None
  i = [r[0] for r in out].index(t_retry)
  assert out[i][2] == LEFT_LC and out[i - 1][2] == log.Desire.none   # fresh rising edge
  assert dh._early_reversal.retries == 1


@pytest.mark.parametrize("cs_after", [
  lambda t: _c(left=False),                      # lamp off
  lambda t: _c(left=True, lever=1),              # stalk held (a driver turn, not a change)
  lambda t: _c(left=True, right=True),           # hazards
  lambda t: _c(left=True, v=8.0),                # under 20 mph
  lambda t: _c(left=True, torque=-0.6),          # driver steering back
])
def test_no_retry_without_a_clean_signal(cs_after):
  _, out = _abort_then(cs_after)
  assert all(r[1] != LaneChangeState.laneChangeStarting for r in out)


def test_second_reversal_ends_it_for_good():
  dh, out = _abort_then(lambda t: _c(left=True), seconds=2.0)
  assert dh._early_reversal.retries == 1
  out = _run(dh, 4.0, lambda t: AWAY, cs_fn=lambda t: _c(left=True), t0=3.0)
  assert dh._early_reversal.aborts == 2
  assert all(r[1] == LaneChangeState.off for r in out[-40:])


def test_disabled_never_aborts():
  out = _run(_start(enabled=False), 3.0, lambda t: AWAY)
  assert _aborted(out) is None
  assert all(r[1] == LaneChangeState.laneChangeStarting for r in out)


def test_cancel_alert_text_and_stock_text():
  import openpilot.selfdrive.selfdrived.helpers  # noqa: F401  (installs the alerts)
  from openpilot.selfdrive.nap.lc_early_reversal.alert import early_reversal_notice
  from openpilot.selfdrive.selfdrived.events import EVENTS, ET
  cb = EVENTS[EventName.laneChange][ET.WARNING]
  assert callable(cb)
  meta = types.SimpleNamespace(laneChangeState=LaneChangeState.off, laneChangeSignalsRemaining=CANCEL_NOTICE_SIGNAL)
  sm = {'modelV2': types.SimpleNamespace(meta=meta)}
  assert early_reversal_notice(meta)
  assert cb(None, None, sm, False, 0, None).alert_text_1 == "Lane change cancelled"
  meta.laneChangeState = LaneChangeState.laneChangeStarting
  assert cb(None, None, sm, False, 0, None).alert_text_1 == "Changing Lanes"
  meta.laneChangeState = LaneChangeState.off
  meta.laneChangeSignalsRemaining = 7
  assert not early_reversal_notice(meta)


# ---------------------------------------------------------------- wiring -----

def _read(rel):
  return (REPO / rel).read_text()


def test_hooks_and_param():
  dh = _read("openpilot/selfdrive/controls/lib/desire_helper.py")
  assert dh.count("self._early_reversal") == 2
  assert "    self._early_reversal.step(self, carstate, lateral_active, engaged, model, offsets, torque_nm)\n\n    self.desire = DESIRES" in dh
  sd = _read("openpilot/selfdrive/selfdrived/selfdrived.py")
  assert "    elif early_reversal_notice(self.sm['modelV2'].meta):\n" in sd
  assert "\ninstall_early_reversal_alert()" in _read("openpilot/selfdrive/selfdrived/helpers.py")
  assert PARAM_ENABLED == "NAPLaneChangeEarlyReversal"
  assert '{"NAPLaneChangeEarlyReversal", {PERSISTENT, BOOL, "1"}}' in _read("openpilot/common/nap_params_keys.h")
  wf = _read(".github/workflows/tests.yaml")
  assert "openpilot/selfdrive/nap/lc_early_reversal/tests/test_early_reversal.py" in wf
  assert "run: python .github/ci/nap_lc_early_reversal_mutations.py" in wf
  assert REVERSAL_K == 1.5e-4 and REVERSAL_SUSTAIN_S == 0.3 and MIN_LC_S == 0.5 and RETRY_DELAY_S == 1.5
