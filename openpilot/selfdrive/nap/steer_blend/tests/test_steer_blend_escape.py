"""Blend past-the-cap & blinker-turn escape into Release (lat_handoff) and back."""
import itertools
from types import SimpleNamespace

from openpilot.selfdrive.controls.lib.driver_lateral_handoff import DriverLateralHandoff
from openpilot.selfdrive.nap.steer_blend.steer_blend import SteerBlendHook

DT = 0.01


class P:
  def __init__(self, mode=1, handoff=True):
    self.mode = mode
    self.handoff = handoff

  def get(self, key, return_default=True):
    assert key == "EVLatHandoffMode"
    return self.mode

  def get_bool(self, key):
    assert key == "EVDriverLatHandoff"
    return self.handoff


class Rig:
  """Mirrors controlsd order: check_escape -> suppress_release -> lat_handoff.update ->
  escape bookkeeping -> latActive -> steer_blend.apply."""

  def __init__(self, mode=1, handoff=True):
    self.hook = SteerBlendHook(P(mode, handoff), True, DT)
    self.lh = DriverLateralHandoff(enabled=handoff)
    self.theta_op = 0.0
    self.log = []

  def step(self, theta, tau, *, engaged=True, blinker_paused=False, v_ego=25.0, hands_on=None):
    if hands_on is None:
      hands_on = 1 if abs(tau) >= 0.3 else 0
    cs = SimpleNamespace(steeringTorque=tau, steeringAngleDeg=theta, vEgo=v_ego)
    self.hook.check_escape(cs, engaged=engaged, blinker_turn=blinker_paused)
    blend_on = self.hook.suppress_release()
    out = self.lh.update(engaged=engaged, lat_would_be_active=engaged, steering_torque=tau,
                         steering_rate_deg=0.0, blinker_paused=blinker_paused,
                         hands_on_level=hands_on, v_ego=v_ego, steering_angle_deg=theta,
                         steering_pressed=abs(tau) >= 1.0)
    if self.hook.escape_entered():
      self.lh.force_yield()
      out = self.lh.output()
    elif blend_on:
      self.lh.reset()
      out = self.lh._identity()
    self.hook.note_handoff(engaged=engaged, yielded=out.yielded, authority=out.authority,
                           blinker_turn=blinker_paused)
    lat_active = engaged and not out.yielded
    cmd = self.hook.apply(self.theta_op, cs,
                          engaged=engaged, lat_active=lat_active, lat_authority=out.authority,
                          lat_handoff_paused=out.ui_paused)
    rec = {"theta": theta, "tau": tau, "cmd": cmd, "yielded": out.yielded, "authority": out.authority,
           "escape": self.hook.escape, "blend": self.hook.blend.mode, "lat_active": lat_active}
    self.log.append(rec)
    return rec

  def run(self, n, theta, tau, **kw):
    return [self.step(theta(i) if callable(theta) else theta,
                      tau(i) if callable(tau) else tau, **kw) for i in range(n)]


def test_nudge_within_cap_stays_in_blend():
  r = Rig()
  recs = r.run(300, theta=8.0, tau=1.2)
  assert any(x["blend"] == "blend" for x in recs)
  assert not any(x["escape"] or x["yielded"] for x in recs)
  assert max(x["cmd"] for x in recs) > 7.0


def test_push_past_cap_escapes_into_release_then_bleeds_back():
  r = Rig()
  r.run(100, theta=6.0, tau=1.0)
  assert not r.hook.escape
  recs = r.run(150, theta=lambda i: 6.0 + 0.4 * i, tau=2.5)
  assert r.hook.escape
  i_esc = next(i for i, x in enumerate(recs) if x["escape"])
  assert recs[i_esc]["theta"] >= 15.0
  assert recs[i_esc + 1]["yielded"]
  assert all(x["yielded"] for x in recs[i_esc + 1:])
  turn = r.run(300, theta=180.0, tau=2.0)
  assert all(x["yielded"] and x["escape"] and x["blend"] == "idle" for x in turn)
  back = r.run(200, theta=lambda i: max(0.0, 180.0 - 1.0 * i), tau=0.0)
  back += r.run(600, theta=0.0, tau=0.0)
  assert not r.hook.escape
  assert back[-1]["authority"] >= 1.0 and not back[-1]["yielded"]
  auth = [x["authority"] for x in back]
  assert max(abs(b - a) for a, b in itertools.pairwise(auth)) < 0.1
  nxt = r.run(300, theta=5.0, tau=1.2)
  assert any(x["blend"] == "blend" for x in nxt)
  assert not any(x["escape"] for x in nxt)


def test_negative_direction_push_past_cap_escapes():
  r = Rig()
  recs = r.run(200, theta=lambda i: -0.3 * i, tau=-2.5)
  assert any(x["escape"] for x in recs)
  assert recs[-1]["yielded"]


def test_wheel_past_cap_without_driver_push_does_not_escape():
  r = Rig()
  recs = r.run(300, theta=40.0, tau=0.0)
  assert not any(x["escape"] for x in recs)


def test_no_oscillation_at_boundary_while_driver_holds_near_cap():
  r = Rig()
  r.run(150, theta=lambda i: min(20.0, 0.4 * i), tau=2.0)
  assert r.hook.escape
  recs = r.run(500, theta=lambda i: 16.0 + (1.0 if (i // 10) % 2 else -1.0), tau=1.5)
  flips = sum(1 for a, b in itertools.pairwise(recs) if a["escape"] != b["escape"])
  assert flips == 0
  assert all(x["blend"] == "idle" for x in recs)


def test_blinker_turn_yields_to_release_on_deliberate_push_then_bleeds_in():
  r = Rig()
  # Low-speed blinker turn (Dec 30 2:41 PM case): sustained push yields cleanly to Release
  r.run(60, theta=lambda i: 0.4 * i, tau=2.0, blinker_paused=True, v_ego=6.0)
  assert r.hook.escape
  held = r.run(400, theta=-180.0, tau=-3.0, blinker_paused=True, v_ego=3.0)
  assert all(x["yielded"] for x in held)
  after = r.run(1500, theta=0.0, tau=0.0, blinker_paused=False, v_ego=15.0)
  assert not r.hook.escape
  assert after[-1]["authority"] >= 1.0


def test_release_mode_unchanged():
  r = Rig(mode=0)
  recs = r.run(200, theta=lambda i: 0.4 * i, tau=2.5)
  assert not any(x["escape"] for x in recs)
  assert all(x["cmd"] == 0.0 for x in recs)
  assert any(x["yielded"] for x in recs)


def test_handoff_off_unchanged():
  r = Rig(mode=1, handoff=False)
  recs = r.run(200, theta=lambda i: 0.4 * i, tau=2.5)
  assert not any(x["escape"] for x in recs)
  assert all(x["cmd"] == 0.0 for x in recs)
  assert not any(x["yielded"] for x in recs)


def test_disengage_clears_escape():
  r = Rig()
  r.run(150, theta=lambda i: 0.4 * i, tau=2.5)
  assert r.hook.escape
  r.run(5, theta=30.0, tau=0.0, engaged=False)
  assert not r.hook.escape


def test_epas_lag_and_brief_torsion_spike_during_turn_does_not_escape():
  """Reproduces Dec 23 seg 13 & seg 33: openpilot cranking right (-101.7 deg)
  while EPAS lags at -83.1 deg (18.6 deg gap) and a brief torsion spike hits."""
  r = Rig()
  r.theta_op = -101.7
  # 50 ms quiet tracking lag -> 80 ms brief +1.65 Nm torsion spike -> quiet again
  r.run(5, theta=-83.1, tau=0.0)
  r.run(8, theta=-83.1, tau=1.65)
  recs = r.run(20, theta=-83.1, tau=-0.12)
  assert not r.hook.escape
  assert all(not x["yielded"] and x["lat_active"] for x in recs)


def test_light_touch_below_escape_torque_does_not_escape():
  """Light hand (1.0 Nm < 1.50 Nm) even with wheel > 15 deg from theta_op must
  stay in Blend instead of dropping latActive and unwinding the wheel."""
  r = Rig()
  r.theta_op = -60.0
  recs = r.run(200, theta=-40.0, tau=1.0)
  assert not any(x["escape"] or x["yielded"] for x in recs)


def test_deliberate_sustained_takeover_in_turn_still_escapes():
  """Reproduces Dec 23 seg 16: openpilot at -85 deg while driver pulls hard
  (-3.0 Nm sustained) further right past the cap -> escapes cleanly."""
  r = Rig()
  r.theta_op = -85.0
  recs = r.run(120, theta=lambda i: -85.0 - 0.8 * i, tau=-3.0, v_ego=15.0)
  assert any(x["escape"] for x in recs)
  assert recs[-1]["yielded"]


class TurnRig(Rig):
  """Rig with the driver-turn blinker latch wired like controlsd after the
  blinker-turn hotfix: turn_active goes to check_escape / note_handoff, and
  only turn_active (not raw lamps) is passed to apply as blinker."""

  def step(self, theta, tau, *, engaged=True, blinker_paused=False, v_ego=15.0, hands_on=None,
           blinker_turn=False):
    if hands_on is None:
      hands_on = 1 if abs(tau) >= 0.3 else 0
    self.hook.check_escape(SimpleNamespace(steeringTorque=tau, steeringAngleDeg=theta), engaged=engaged,
                           blinker_turn=blinker_turn)
    blend_on = self.hook.suppress_release()
    out = self.lh.update(engaged=engaged, lat_would_be_active=engaged, steering_torque=tau,
                         steering_rate_deg=0.0, blinker_paused=blinker_paused or blinker_turn,
                         hands_on_level=hands_on, v_ego=v_ego, steering_angle_deg=theta,
                         steering_pressed=abs(tau) >= 1.0)
    if self.hook.escape_entered():
      self.lh.force_yield()
      out = self.lh.output()
    elif blend_on:
      self.lh.reset()
      out = self.lh._identity()
    self.hook.note_handoff(engaged=engaged, yielded=out.yielded, authority=out.authority,
                           blinker_turn=blinker_turn)
    lat_active = engaged and not out.yielded
    cmd = self.hook.apply(self.theta_op, SimpleNamespace(steeringTorque=tau, steeringAngleDeg=theta, vEgo=v_ego),
                          engaged=engaged, lat_active=lat_active, lat_authority=out.authority,
                          lat_handoff_paused=out.ui_paused, blinker=blinker_turn)
    rec = {"theta": theta, "tau": tau, "cmd": cmd, "yielded": out.yielded, "authority": out.authority,
           "escape": self.hook.escape, "blend": self.hook.blend.mode, "lat_active": lat_active}
    self.log.append(rec)
    return rec

  def run(self, n, theta, tau, **kw):
    return [self.step(theta(i) if callable(theta) else theta,
                      tau(i) if callable(tau) else tau, **kw) for i in range(n)]


def test_driver_blinker_turn_hands_off_keeps_steering():
  # Blinker turn latched, nobody pushing: openpilot keeps the wheel.
  r = TurnRig()
  recs = r.run(300, theta=5.0, tau=0.1, blinker_turn=True, v_ego=8.0)
  assert not any(x["yielded"] for x in recs)
  assert all(x["lat_active"] and x["authority"] >= 1.0 for x in recs)


def test_driver_blinker_turn_push_frees_wheel_through_release():
  # Low-speed blinker turn, driver pushes against openpilot: Release yields.
  r = TurnRig()
  r.run(100, theta=0.0, tau=0.0, blinker_turn=True, v_ego=6.0)
  recs = r.run(60, theta=lambda i: -0.5 * i, tau=-2.5, blinker_turn=True, v_ego=6.0)
  assert any(x["yielded"] for x in recs)
  first = next(i for i, x in enumerate(recs) if x["yielded"])
  assert first <= 20  # within ~0.2 s of the push
  # stays released while the turn blinker is latched, even after the lamps go dark
  held = r.run(300, theta=-120.0, tau=-2.0, blinker_turn=True, v_ego=6.0)
  assert all(x["yielded"] for x in held)


def test_driver_blinker_turn_release_holds_until_authority_back():
  r = TurnRig()
  r.run(60, theta=lambda i: -0.5 * i, tau=-2.5, blinker_turn=True, v_ego=12.0)
  assert r.log[-1]["yielded"]
  # turn blinker clears, driver lets go, wheel straight: Release bleeds authority back
  back = r.run(1500, theta=0.0, tau=0.0, blinker_turn=False, v_ego=15.0)
  assert back[-1]["authority"] >= 1.0 and not back[-1]["yielded"]
  assert not r.hook.escape
  auth = [x["authority"] for x in back]
  assert max(abs(b - a) for a, b in itertools.pairwise(auth)) < 0.1
  # blend is available again afterwards
  nxt = r.run(300, theta=5.0, tau=1.2)
  assert any(x["blend"] == "blend" for x in nxt)


def test_raw_blinker_lamp_without_turn_latch_keeps_blend():
  # ALC / tip lamps: turn_active is false, so Blend still follows the wheel.
  h = SteerBlendHook(P(mode=1), True, DT)
  h.suppress_release()
  out = 0.0
  for _ in range(80):
    h.check_escape(SimpleNamespace(steeringTorque=1.3, steeringAngleDeg=4.0, vEgo=20.0), engaged=True,
                   blinker_turn=False)
    out = h.apply(0.0, SimpleNamespace(steeringTorque=1.3, steeringAngleDeg=4.0, vEgo=20.0),
                  engaged=True, lat_active=True, lat_authority=1.0, lat_handoff_paused=False, blinker=False)
  assert h.blend.active and out > 0.1
  assert h.suppress_release()  # Release stays suppressed outside a driver turn, as before


def test_past_cap_escape_still_applies_when_turning_above_25mph():
  # Without a blinker turn latch, a firm push past the cap at 30 mph still escapes.
  r = Rig()
  recs = r.run(150, theta=lambda i: -min(40.0, 0.6 * i), tau=-3.5, v_ego=30 * 0.44704)
  assert any(x["escape"] for x in recs) and recs[-1]["yielded"]
  # With a latched driver blinker turn, Release owns the same push at once.
  r = TurnRig()
  recs = r.run(150, theta=lambda i: -min(40.0, 0.6 * i), tau=-3.5, v_ego=30 * 0.44704,
               blinker_turn=True)
  first = next(i for i, x in enumerate(recs) if x["yielded"])
  assert first <= 20
