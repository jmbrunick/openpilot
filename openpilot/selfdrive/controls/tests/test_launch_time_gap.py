"""Launch and follow a departing lead promptly, then settle at the selected
follow distance without moving before the lead or overshooting its speed."""
import itertools

import numpy as np
import pytest

from openpilot.cereal import log, messaging
from openpilot.common.params import Params
from openpilot.selfdrive.controls.lib import stop_gap as sg
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState, long_control_state_trans
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import NAP_T_FOLLOW
from openpilot.selfdrive.controls.tests.test_longitudinal_planner_preap import make_preap_params
from openpilot.selfdrive.modeld.constants import ModelConstants

DT = 0.05
LEAD_GO_T = 3.0
MPH = 0.44704


def _set(lvl: int) -> None:
  p = Params()
  p.put_bool("EVStopGap", True)  # device default
  p.put("EVFollowDistanceCity", lvl)
  p.put("EVFollowDistanceHwy", lvl)


def simulate(*, gap0=6.0, lvl=4, lead=None, T=40.0, max_mph=40.0, launch_on=True):
  """Closed loop: planner + stop-state machine + lagged accel plant."""
  _set(lvl)
  pl = LongitudinalPlanner(make_preap_params(), init_v=0.0)
  if not launch_on:
    assert pl._unified is not None
    step = pl._unified.step
    assert step is not None
    pl._unified.step = lambda **kw: step(**{**kw, "launch_on": False})
  x_ego = v_ego = a_ego = 0.0
  x_lead, v_lead = gap0, 0.0
  lcs = LongCtrlState.stopping
  rows = []
  assert lead is not None
  for k in range(int(T / DT)):
    t = k * DT
    a_lead = lead(t, v_lead)
    radar = messaging.new_message("radarState").radarState
    ld = radar.leadOne
    ld.present = True
    ld.radar = True
    ld.modelProb = 0.99
    ld.radarTrackId = 1
    ld.dRel = x_lead - x_ego
    ld.vRel = v_lead - v_ego
    ld.vLead = v_lead
    ld.vLeadK = v_lead
    ld.aLeadK = a_lead
    ld.aLeadTau = 1.5
    controls = messaging.new_message("controlsState").controlsState
    controls.longControlState = lcs
    cs = messaging.new_message("carState").carState
    cs.vEgo = v_ego
    cs.aEgo = a_ego
    cs.vCruise = max_mph * 1.609344
    cs.standstill = v_ego < 0.01
    cs.enableLongControl = True
    cs.cruiseState.enabled = True
    cc = messaging.new_message("carControl").carControl
    cc.orientationNED = [0.0, 0.0, 0.0]
    model = messaging.new_message("modelV2").modelV2
    pos = log.XYZTData.new_message()
    pos.x = (v_ego * np.array(ModelConstants.T_IDXS)).tolist()
    model.position = pos
    vel = log.XYZTData.new_message()
    vel.x = (v_ego * np.ones_like(ModelConstants.T_IDXS)).tolist()
    model.velocity = vel
    acc = log.XYZTData.new_message()
    acc.x = np.zeros_like(ModelConstants.T_IDXS).tolist()
    model.acceleration = acc
    sm = {"radarState": radar, "controlsState": controls,
          "selfdriveState": messaging.new_message("selfdriveState").selfdriveState,
          "carState": cs, "carControl": cc,
          "vehicleParameters": messaging.new_message("vehicleParameters").vehicleParameters,
          "modelV2": model}
    pl.update(sm)
    a_cmd = float(pl.output_a_target)
    lcs = long_control_state_trans(True, lcs, bool(pl.output_should_stop), False, False)
    a_act = a_cmd
    if lcs == LongCtrlState.stopping:
      a_act = min(a_cmd, -0.5) if v_ego > 0.01 else min(a_cmd, 0.0)
    a_ego += (a_act - a_ego) * min(1.0, DT / 0.3)
    v_new = v_ego + a_ego * DT
    if v_new < 0.0:
      v_new, a_ego = 0.0, min(a_ego, 0.0)
    x_ego += 0.5 * (v_ego + v_new) * DT
    v_ego = v_new
    v_ln = max(0.0, v_lead + a_lead * DT)
    x_lead += 0.5 * (v_lead + v_ln) * DT
    v_lead = v_ln
    L = pl._unified._launch
    rows.append({"t": t, "gap": x_lead - x_ego, "v_ego": v_ego, "v_lead": v_lead, "a": a_cmd,
                     "ss": bool(pl.output_should_stop), "lw": L.w, "active": L.active, "tf": float(pl.t_follow)})
  return rows


def depart(v_top, a=1.5, t_go=LEAD_GO_T):
  def lead(t, vl):
    if t < t_go:
      return 0.0
    return a if vl < v_top else 0.0
  return lead


def first_move_delay(rows, t_go=LEAD_GO_T):
  for r in rows:
    if r["t"] > t_go and r["v_ego"] > 0.3:
      return r["t"] - t_go
  return None


def at_speed(rows, v):
  for r in rows:
    if r["v_ego"] >= v:
      return r
  return None


def test_launch_setpoint_grows_with_speed_to_full_time_gap():
  stand = 6.0
  assert sg.launch_progress(0.0, 18.0) == 0.0
  assert sg.launch_progress(9.0, 18.0) == pytest.approx(0.5)
  assert sg.launch_progress(25.0, 18.0) == 1.0
  for lvl in range(1, 8):
    tf = NAP_T_FOLLOW[lvl - 1]
    vals = [sg.launch_gap_set_m(v, v, tf, stand, sg.launch_progress(v, 18.0)) for v in np.linspace(0, 18, 19)]
    assert vals[0] == pytest.approx(stand)
    assert all(b >= a - 1e-9 for a, b in itertools.pairwise(vals))
    assert vals[-1] == pytest.approx(stand + tf * 18.0)
  # Larger follow-distance setting -> larger launch gap at the same speed.
  mid = [sg.launch_gap_set_m(9.0, 9.0, NAP_T_FOLLOW[i], stand, 0.5) for i in range(7)]
  assert all(b > a for a, b in itertools.pairwise(mid))


def test_short_lead_creep_does_not_launch():
  def lead(t, vl):
    if 3.0 <= t < 3.3:
      return 1.0
    if 3.3 <= t < 3.8:
      return -1.0 if vl > 0 else 0.0
    return 0.0
  rows = simulate(lead=lead, T=8.0)
  after = [r for r in rows if r["t"] >= 3.0]
  assert max(r["v_ego"] for r in after) < 0.1
  assert not any(r["active"] for r in after)


def test_lead_standing_never_launches():
  rows = simulate(lead=lambda t, vl: 0.0, T=15.0)
  assert max(r["v_ego"] for r in rows) < 0.05
  assert not any(r["active"] for r in rows)


@pytest.mark.parametrize("gap0", [3.0, 6.0])
@pytest.mark.parametrize("lvl", [1, 4, 7])
def test_launch_follows_departing_lead_promptly(gap0, lvl):
  rows = simulate(gap0=gap0, lvl=lvl, lead=depart(30 * MPH))
  # Hold while the lead is standing and during the shortened confirmation pause (#476).
  before = [r for r in rows if r["t"] < LEAD_GO_T]
  assert max(r["v_ego"] for r in before) < 0.01
  pause = [r for r in rows if LEAD_GO_T <= r["t"] < LEAD_GO_T + 0.1 - 1e-9]
  assert all(r["a"] <= 0.15 for r in pause)

  # The unified controller releases the stop promptly once departure is confirmed.
  early = [r for r in rows if LEAD_GO_T <= r["t"] < LEAD_GO_T + 1.0]
  assert any(not r["ss"] and r["a"] > 0.0 for r in early), (gap0, lvl)
  delay = first_move_delay(rows)
  assert delay is not None and 0.18 <= delay <= 1.5, (gap0, lvl, delay)

  r5 = at_speed(rows, 5.0)
  assert r5 is not None
  assert r5["t"] - LEAD_GO_T <= 6.0, (gap0, lvl, r5)
  assert r5["gap"] < 20.0, (gap0, lvl, r5)
  assert min(r["gap"] for r in rows) >= gap0 - 0.1
  assert max(r["v_ego"] for r in rows) <= 30 * MPH + 1.0


def test_gap_grows_progressively_and_scales_with_follow_distance():
  settled = {}
  for lvl in (1, 4, 7):
    # The shorter follow settings take longer to close the gap after launch.
    rows = simulate(gap0=6.0, lvl=lvl, lead=depart(30 * MPH), T=100.0)
    samples = [at_speed(rows, v) for v in (2.0, 4.0, 6.0, 8.0, 10.0)]
    assert all(r is not None for r in samples)
    gaps = [r["gap"] for r in samples]
    assert all(b > a for a, b in itertools.pairwise(gaps)), (lvl, gaps)
    tail = rows[-1]
    settled[lvl] = tail["gap"]
    full = tail["tf"] * tail["v_lead"] + 6.0
    # At 30 mph under a 40 mph MAX the gap is near the full follow gap, not 80-100 m.
    assert 0.6 * full <= settled[lvl] <= full + 3.0, (lvl, settled[lvl], full)
    assert max(r["v_ego"] for r in rows) <= 30 * MPH + 1.0  # no speed overshoot past the lead
    assert min(r["gap"] for r in rows) >= 2.9
  assert settled[1] < settled[4] < settled[7]


def test_lead_brakes_mid_launch_stops_safely():
  def lead(t, vl):
    if t < LEAD_GO_T:
      return 0.0
    if t < 9.0:
      return 1.5 if vl < 30 * MPH else 0.0
    if t < 13.0:
      return -3.0 if vl > 0 else 0.0
    return 0.0
  rows = simulate(gap0=6.0, lvl=4, lead=lead, T=25.0)
  after = [r for r in rows if r["t"] >= 9.0]
  assert min(r["gap"] for r in after) >= 2.5
  assert min(r["a"] for r in after) < -1.5
  assert after[-1]["v_ego"] < 0.05
  assert not after[-1]["active"]
