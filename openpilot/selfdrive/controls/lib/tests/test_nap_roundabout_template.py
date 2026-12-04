"""NAP roundabout template (NAPRoundaboutTemplate): template shape, gates, exits, caps, takeover hold, limits."""
import math
import re
from pathlib import Path

import pytest

from openpilot.selfdrive.controls.lib import nap_roundabout_template as rbt
from openpilot.selfdrive.controls.lib.tests import rb_template_sim as S

REPO = Path(__file__).resolve().parents[4]
MPH = 0.44704


# -- template shape ----------------------------------------------------------------------------------------------

def test_template_matches_justins_numbers():
  R = 20.0
  assert rbt.template_k(-30.0, R) == 0.0
  assert rbt.template_k(rbt.S_START - 0.01, R) == 0.0
  assert rbt.template_k(-10.7, R) == pytest.approx(-0.0335)
  assert rbt.template_k(5.0, R) == pytest.approx(0.0, abs=1e-9)          # reversal crosses zero 5 m past the yield line
  ks = [rbt.template_k(s / 10.0, R) for s in range(400)]
  assert max(ks) == pytest.approx(1.15 / R, rel=1e-3)                       # apex 1.15 / R
  assert rbt.template_k(60.0, R) == pytest.approx(1.0 / R, rel=0.01)       # circulating
  # exit ramp crosses zero at s_zero, slope 0.0037 /m^2, small right tail after
  sz = 80.0
  assert rbt.template_k(sz, R, s_zero=sz) == pytest.approx(0.0, abs=1e-9)
  assert rbt.template_k(sz - 1.0, R, s_zero=sz) == pytest.approx(0.0037, rel=1e-6)
  assert -0.0048 < rbt.template_k(sz + 3.0, R, s_zero=sz) < 0.0
  assert rbt.exit_ramp_start(sz, R) == pytest.approx(sz - (1.0 / R) / 0.0037)


def test_exit1_right_turn_template():
  assert rbt.template_k(-18.0, 20.0, exit1=True) == 0.0
  assert rbt.template_k(-2.0, 20.0, exit1=True) == pytest.approx(-0.050)
  assert rbt.template_k(10.0, 20.0, exit1=True) == pytest.approx(-0.050)
  assert rbt.template_k(30.0, 20.0, exit1=True) == 0.0
  heading = sum(rbt.template_k(s / 10.0, 20.0, exit1=True) for s in range(-200, 320)) * 0.1
  assert math.degrees(abs(heading)) == pytest.approx(92.0, abs=6.0)


def test_speed_gate_is_17_mph_for_a_20_m_ring():
  assert rbt.v_gate(20.0) / MPH == pytest.approx(17.2, abs=0.2)
  assert rbt.v_gate(12.0) < rbt.v_gate(20.0) < rbt.v_gate(30.0)


def test_ring_gates():
  ok = S.synthetic_ring(20.0)
  assert rbt.ring_gate_reason(ok) == ""
  assert rbt.ring_gate_reason(None) == "no_ring"
  assert rbt.ring_gate_reason(S.synthetic_ring(11.0)) == "radius"
  assert rbt.ring_gate_reason(S.synthetic_ring(31.0)) == "radius"
  assert rbt.ring_gate_reason(S.synthetic_ring(20.0, lanes=2)) == "multi_lane"
  assert rbt.ring_gate_reason(S.synthetic_ring(20.0, rms=2.5)) == "map_fit"
  assert rbt.ring_gate_reason(S.synthetic_ring(20.0, lanes=0)) == ""       # lanes unknown in OSM = single lane
  r = S.synthetic_ring(20.0)
  r.coverage_deg = 200.0
  assert rbt.ring_gate_reason(r) == "map_coverage"
  r = S.synthetic_ring(20.0, legs_deg=())
  assert rbt.ring_gate_reason(r) == "no_exits"


def test_pick_exit_next_at_least_25_m_else_the_one_after():
  R = 20.0
  exits = [0.0, 90.0, 180.0]
  # car at -60 deg on a CCW ring: exit 0 is 60 deg = 20.9 m ahead (< 25 m) -> the one after (90 deg ahead = 52.4 m)
  arc = rbt.pick_exit(math.radians(-60.0), 1.0, exits, R)
  assert arc == pytest.approx(math.radians(150.0) * R)
  # car at -90 deg: exit 0 is 31.4 m ahead -> that one
  assert rbt.pick_exit(math.radians(-90.0), 1.0, exits, R) == pytest.approx(math.radians(90.0) * R)
  # a leg just behind the car is not "next"
  assert rbt.pick_exit(math.radians(5.0), 1.0, exits, R, 0.0) == pytest.approx(math.radians(85.0) * R)
  # clockwise ring
  assert rbt.pick_exit(math.radians(90.0), -1.0, exits, R) == pytest.approx(math.radians(90.0) * R)


# -- closed loop -------------------------------------------------------------------------------------------------

def _ring_run(v=7.0, duration=45.0, ring=None, blinker_fn=None, gnss_err_fn=None, driver_fn=None, model_fn=None,
              lat_active_fn=None, core=None):
  ring = ring or S.synthetic_ring(20.0)
  core = core or rbt.RoundaboutTemplate()
  x, y, psi = S.approach_start(ring)
  kw = {}
  if blinker_fn:
    kw["blinker_fn"] = blinker_fn
  if gnss_err_fn:
    kw["gnss_err_fn"] = gnss_err_fn
  if driver_fn:
    kw["driver_fn"] = driver_fn
  if lat_active_fn:
    kw["lat_active_fn"] = lat_active_fn
  speed = v if callable(v) else (lambda t, x, y: v)
  res = S.run(core, ring, x, y, psi, duration, speed, model_fn or S.ring_follower_model(ring), **kw)
  return core, ring, res


def _agreeing_exit_model(ring, core, target):
  """Model that circulates and, once the template leads out, roughly agrees with it (0.008 /m off)."""
  base = S.exit_model(ring, target)

  def fn(t, x, y, psi, v):
    if core.state == rbt.EXITING and core.w > 0.0:
      return core.k_tmpl + 0.008
    return base(t, x, y, psi, v)
  return fn


def _exit_angle(res, ring):
  """Polar angle (deg) where the car leaves the ring band for good (None if it never leaves)."""
  out = None
  inside = False
  for x, y in zip(res.x, res.y, strict=True):
    r = math.hypot(x, y)
    if r < ring.radius_m + 2.75:
      inside = True
      out = None
    elif inside and out is None:
      out = math.degrees(math.atan2(y, x)) % 360.0
  return out


def test_no_blinker_circulates_chimes_at_one_lap_and_hands_back():
  _core, _ring, res = _ring_run()
  assert res.states()[:3] == ["idle", "armed", "active"]
  assert "handback" in res.states() and "lap_cap" in res.reasons
  assert rbt.ALERT_LAP in res.alerts and rbt.ALERT_HANDBACK in res.alerts
  t_lap = res.t[res.alerts.index(rbt.ALERT_LAP)]
  t_hb = res.t[res.alerts.index(rbt.ALERT_HANDBACK)]
  t_in = next(t for t, x, y in zip(res.t, res.x, res.y, strict=True) if math.hypot(x, y) <= 22.75)
  assert t_lap - t_in == pytest.approx(min(15.0, 2 * math.pi * 20.0 / 7.0), abs=1.5)
  assert t_hb - t_in == pytest.approx(min(20.0, 1.25 * 2 * math.pi * 20.0 / 7.0), abs=1.5)
  # stayed on the lane circle while circulating
  rs = [math.hypot(x, y) for x, y, a, t in zip(res.x, res.y, res.active, res.t, strict=True) if a and t > t_in + 4.0]
  assert max(abs(r - 20.0) for r in rs) < 1.0


@pytest.mark.parametrize("target", [90.0, 180.0, 270.0])
def test_right_blinker_takes_the_next_exit_at_least_25_m_ahead(target):
  ring = S.synthetic_ring(20.0)

  def blink(t, x, y, core):
    ahead = math.radians((target - math.degrees(math.atan2(y, x))) % 360.0) * 20.0
    return (core.entered and 25.0 <= ahead <= 45.0) or core.s_zero is not None

  core = rbt.RoundaboutTemplate()
  core, ring, res = _ring_run(ring=ring, blinker_fn=blink, model_fn=_agreeing_exit_model(ring, core, target), core=core)
  ang = _exit_angle(res, ring)
  assert ang is not None, res.states()
  assert abs((ang - target + 180.0) % 360.0 - 180.0) < 25.0, (ang, target)
  assert "exited" in res.reasons and rbt.ALERT_HANDBACK not in res.alerts


def test_blinker_inside_25_m_skips_to_the_exit_after():
  ring = S.synthetic_ring(20.0)

  def blink(t, x, y, core):
    if not core.entered:
      return False
    ahead0 = math.radians((0.0 - math.degrees(math.atan2(y, x))) % 360.0) * 20.0
    return ahead0 < 20.0 or core.s_zero is not None        # first seen 20 m before exit 0

  core = rbt.RoundaboutTemplate()
  core, ring, res = _ring_run(ring=ring, blinker_fn=blink, model_fn=_agreeing_exit_model(ring, core, 90.0), core=core)
  ang = _exit_angle(res, ring)
  assert ang is not None and abs((ang - 90.0 + 180.0) % 360.0 - 180.0) < 25.0, ang


def test_blinker_at_entry_takes_exit_one():
  ring = S.synthetic_ring(20.0)
  core = rbt.RoundaboutTemplate()
  core, ring, res = _ring_run(ring=ring, blinker_fn=lambda t, x, y, c: math.hypot(x, y) < 60.0,
                              model_fn=_agreeing_exit_model(ring, core, 0.0), core=core)
  assert core.exit1 or "exited" in res.reasons
  assert "exited" in res.reasons and rbt.ALERT_HANDBACK not in res.alerts
  # a right turn onto the first leg (east): ~90 deg of heading, never past the leg on the ring
  hd = math.degrees(math.atan2(res.x[-1] - res.x[-100], res.y[-1] - res.y[-100])) % 360.0
  assert 75.0 <= hd <= 115.0, hd
  assert res.x[-1] > 60.0
  assert all(not (math.hypot(x, y) < 22.75 and math.atan2(y, x) > math.radians(10.0)) for x, y in zip(res.x, res.y, strict=True))


def test_blinker_cancelled_before_the_ramp_keeps_circulating():
  ring = S.synthetic_ring(20.0)

  def blink(t, x, y, core):
    if not core.entered:
      return False
    ahead = math.radians((90.0 - math.degrees(math.atan2(y, x))) % 360.0) * 20.0
    return 40.0 <= ahead <= 50.0      # on, then off well before the ramp

  _core, ring, res = _ring_run(ring=ring, blinker_fn=blink)
  assert "lap_cap" in res.reasons


# -- refusals (before entry) -------------------------------------------------------------------------------------

def _refused(res):
  return "refused" in res.states() and not any(res.active)


def test_refuses_above_the_speed_gate():
  _core, _ring, res = _ring_run(v=rbt.v_gate(20.0) + 0.3)
  assert _refused(res) and "speed" in res.reasons
  assert rbt.ALERT_REFUSED in res.alerts


def test_refuses_with_poor_gps_accuracy():
  _core, _ring, res = _ring_run(gnss_err_fn=lambda t: (0.0, 0.0, 6.0))
  assert _refused(res) and "gps" in res.reasons


def test_qcom_zero_horizontal_accuracy_uses_the_pose_residual():
  # the 3X's qcomgpsd never fills horizontalAccuracy (always 0): a clean fix still activates via the residual proxy
  core, _ring, res = _ring_run(gnss_err_fn=lambda t: (0.3, -0.2, 0.0, 0.3))
  assert any(res.active)
  assert core.hacc_reported is None and core.effective_hacc() < rbt.HACC_MAX


def test_qcom_zero_accuracy_with_noisy_fixes_or_bad_speed_accuracy_refuses():
  def jumpy(t):
    return (4.0 * math.sin(7.3 * t), 4.0 * math.cos(5.1 * t), 0.0, 0.3)
  _core, _ring, res = _ring_run(gnss_err_fn=jumpy)
  assert _refused(res) and ({"gps", "pose"} & set(res.reasons))
  _core, _ring, res = _ring_run(gnss_err_fn=lambda t: (0.0, 0.0, 0.0, 3.0))
  assert _refused(res) and "gps" in res.reasons


def test_refuses_multi_lane_and_large_rings():
  for ring in (S.synthetic_ring(20.0, lanes=2), S.synthetic_ring(32.0)):
    _core, ring, res = _ring_run(ring=ring)
    assert _refused(res), ring


def test_refuses_after_a_takeover_on_the_approach():
  # a steering press while armed (OP stays engaged) = takeover on this approach
  _core, _ring, res = _ring_run(driver_fn=lambda t, x, y, c: (False, 5.0 < t < 5.3))
  assert _refused(res) and "takeover" in res.reasons


def test_refuses_when_the_legacy_assist_owns_the_ring():
  ring = S.synthetic_ring(20.0)
  core = rbt.RoundaboutTemplate()
  x, y, psi = S.approach_start(ring)
  core.set_ring(ring)
  orig = core.update
  core.update = lambda u: orig(rbt.TemplateInputs(**{**u.__dict__, "assist_active": True}))
  res = S.run(core, ring, x, y, psi, 30.0, lambda t, x, y: 7.0, S.ring_follower_model(ring))
  assert _refused(res) and "assist" in res.reasons


def test_refuses_when_the_model_disagrees_at_entry():
  ring = S.synthetic_ring(20.0)
  _core, ring, res = _ring_run(ring=ring, model_fn=lambda t, x, y, psi, v: -0.08)
  assert not any(res.active)


# -- hand back / takeover ----------------------------------------------------------------------------------------

def test_model_disagreement_mid_ring_hands_back():
  ring = S.synthetic_ring(20.0)
  follow = S.ring_follower_model(ring)
  t_bad = {}

  def model(t, x, y, psi, v):
    if math.hypot(x, y) < 22.0 and t > 16.0:
      t_bad.setdefault("t", t)
      return 0.06           # model says hard right (exit) while the template circles left
    return follow(t, x, y, psi, v)

  _core, ring, res = _ring_run(ring=ring, model_fn=model)
  assert "model_disagree" in res.reasons and rbt.ALERT_HANDBACK in res.alerts


def test_gps_loss_mid_ring_hands_back():
  _core, _ring, res = _ring_run(gnss_err_fn=lambda t: (0.0, 0.0, 1.5 if t < 16.0 else 12.0))
  assert "gps" in res.reasons and rbt.ALERT_HANDBACK in res.alerts


def test_takeover_mid_ring_holds_until_20_m_past_the_exit():
  ring = S.synthetic_ring(20.0)
  state = {}

  def driver(t, x, y, core):
    r = math.hypot(x, y)
    if core.entered and 17.0 <= t < 17.5:
      return True, True
    # driver steers out at the 0 deg leg; the yield (driver has the wheel) lasts while the hold is up
    return (core.ring_hold and r < 50.0 and t > 17.0), False

  def model(t, x, y, psi, v):
    # after the takeover the driver drives out along leg 0 (east)
    if t > 17.0 and math.hypot(x, y) > 15.0 and abs(math.atan2(y, x)) < math.radians(40):
      state.setdefault("out", t)
      return 0.0
    return S.ring_follower_model(ring)(t, x, y, psi, v)

  _core, ring, res = _ring_run(ring=ring, driver_fn=driver, model_fn=model, duration=40.0)
  assert "taken" in res.states()
  i_taken = res.state.index(rbt.TAKEN)
  assert all(res.hold[i] for i in range(i_taken, i_taken + 100))
  # the hold clears only once the car is >= 20 m past the ring edge
  i_clear = next((i for i in range(i_taken, len(res.hold)) if not res.hold[i]), None)
  assert i_clear is not None, "hold never cleared"
  assert math.hypot(res.x[i_clear], res.y[i_clear]) - 22.75 >= rbt.RING_HOLD_PAST_EXIT_M - 0.5
  assert not any(res.active[i_taken:])                    # no mid-ring auto-resume of the template either


def test_lat_off_on_the_approach_is_a_takeover_with_hold():
  _core, _ring, res = _ring_run(lat_active_fn=lambda t: not (6.0 < t < 7.0), duration=12.0)
  assert "taken" in res.states() and any(res.hold)


# -- limits ------------------------------------------------------------------------------------------------------

@pytest.mark.parametrize("radius", [12.0, 16.0, 20.0, 25.0, 30.0])
def test_output_respects_accel_jerk_rate_and_panda(radius):
  ring = S.synthetic_ring(radius)
  v = rbt.v_gate(radius) - 0.2
  _core, ring, res = _ring_run(ring=ring, v=v)
  assert any(res.active)
  assert res.max_out_accel <= rbt.A_LIM + 1e-6
  assert res.max_out_jerk <= rbt.J_LIM + 1e-3
  assert res.max_rate_dps <= S.OPENDBC_RATE_DEG / 0.02 + 1e-6
  assert res.panda_violations == 0


def test_steering_only_no_longitudinal_outputs():
  src = (REPO / "selfdrive/controls/lib/nap_roundabout_template.py").read_text()
  for word in ("accel =", "aTarget", "longitudinal", "vCruise", "NAPMapSpeedAccel"):
    assert word not in src.split('"""', 2)[2], word


# -- wrapper / wiring --------------------------------------------------------------------------------------------

class _Params:
  def __init__(self, on):
    self.on = on

  def get_bool(self, k):
    return self.on if k == rbt.PARAM_ROUNDABOUT_TEMPLATE else False

  def get(self, k):
    return None


class _CS:
  vEgo = 7.0
  steeringPressed = False
  rightBlinker = False
  turnSignalStalkState = 0


class _SM(dict):
  recv_frame = {}
  logMonoTime = {}


def test_hook_is_identity_when_off_or_not_preap():
  for preap, on in ((True, False), (False, True)):
    h = rbt.RoundaboutTemplateHook(preap, _Params(on))
    out = h.update(_SM(), _CS(), t=1.0, yaw_rate=0.0, model_k=0.01, k_in=0.0123, lat_active=True, yielded=False,
                   lane_change=False)
    assert out == 0.0123 and not h.active and not h.ring_hold


def test_hook_publishes_fields():
  h = rbt.RoundaboutTemplateHook(True, _Params(True))
  h.update(_SM(), _CS(), t=1.0, yaw_rate=0.0, model_k=0.0, k_in=0.0, lat_active=True, yielded=False, lane_change=False)

  class CSOut:
    pass
  cs = CSOut()
  h.publish(cs)
  assert cs.ringTemplateState == 0 and cs.ringTemplateAlert == 0 and cs.ringTemplateExitM == -1.0
  assert cs.ringTemplateHold is False


def test_controlsd_single_hook_and_order():
  src = (REPO / "selfdrive/controls/controlsd.py").read_text()
  assert src.count("RoundaboutTemplateHook(self._turn_geom_preap, self.params)") == 1
  i_assist = src.index("self.rb_assist.update(")
  i_tmpl = src.index("self.rb_template.update(")
  i_bias = src.index("rb_bias = roundabout_lateral_curvature_bias(\n")
  i_zero = src.index("rb_bias = 0.0 if self.rb_template.active else rb_bias")
  i_stack = src.index("(0.0 if self.rb_assist.active else rb_bias)")
  assert i_assist < i_tmpl < i_bias < i_zero < i_stack
  assert "ring_hold=bool(self.rb_template.ring_hold)" in src
  assert "self.rb_template.publish(cs)" in src


def test_param_cereal_and_events_present():
  keys = (REPO / "common/nap_params_keys.h").read_text()
  assert '{"NAPRoundaboutTemplate", {PERSISTENT, BOOL, "1"}}' in keys
  assert '{"NAPRoundaboutAssist", {PERSISTENT, BOOL, "0"}}' in keys
  capnp = (REPO / "cereal/log.capnp").read_text()
  for f in ("ringTemplateState @80 :UInt8", "ringTemplateAlert @81 :UInt8", "ringTemplateExitM @82 :Float32",
            "ringTemplateHold @83 :Bool", "roundaboutTemplateLap @124", "roundaboutTemplateHandback @125",  # renumbered on the 0.11.3 rebase
            "roundaboutTemplateRefused @126"):
    assert f in capnp, f
  ev = (REPO / "selfdrive/selfdrived/events.py").read_text()
  for name in ("roundaboutTemplateLap", "roundaboutTemplateHandback", "roundaboutTemplateRefused"):
    assert re.search(rf'getattr\(EventName, "{name}"', ev), name
  sd = (REPO / "selfdrive/selfdrived/selfdrived.py").read_text()
  assert "ringTemplateAlert" in sd
