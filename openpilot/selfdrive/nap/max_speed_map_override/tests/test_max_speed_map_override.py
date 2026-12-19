"""Tests for Max Speed Updates Map Limit (EVMaxSpeedUpdatesMap)."""
from __future__ import annotations

import json

import pytest

from openpilot.common.constants import CV
from openpilot.selfdrive.mapd.constants import MODE_CAP, MODE_DISPLAY, MODE_FOLLOW, MODE_OFF
from openpilot.selfdrive.mapd.limit_source import PARAM_MANUAL, parse_manual
from openpilot.selfdrive.mapd.map_speed_policy import (
  MapCruiseHold, apply_map_speed_kph, decide_map_cruise,
)
from openpilot.selfdrive.nap.max_speed_map_override import max_speed_map_override as m
from openpilot.selfdrive.nap.max_speed_map_override.max_speed_map_override import (
  PARAM_MAX_SPEED_UPDATES_MAP, MaxSpeedMapOverride, limit_mph_for_max, read_enabled,
)

MPH = CV.MPH_TO_KPH
DT = 0.01


def kph(mph):
  return mph * MPH


class Sim:
  """Card-like loop: policy decision + module override, 100 Hz."""

  def __init__(self, mode=MODE_FOLLOW, enabled=True, posted_mph=55, offset_mph=0):
    self.mode = mode
    self.enabled = enabled
    self.posted = kph(posted_mph)
    self.offset = kph(offset_mph)
    self.hold = MapCruiseHold()
    self.mod = MaxSpeedMapOverride()
    self.t = 0.0
    self.raw = None
    self.engaged = True
    self.saves = []
    self.writes = []
    self.prev_pub = None

  @property
  def target(self):
    return self.posted + self.offset

  def step(self, raw_mph=None, engaged=True, enabled=None, posted_mph=-1, long_active=True,
           self_wrote=False, routed=False, take_now=False, dt=DT):
    if enabled is not None:
      self.enabled = enabled
    if posted_mph != -1:
      self.posted = None if posted_mph is None else kph(posted_mph)
    if raw_mph is not None:
      self.raw = kph(raw_mph)
    if self.raw is None:
      self.raw = self.target if self.posted is not None else kph(50)
    posted = None if self.posted is None else self.target
    dec = decide_map_cruise(
      self.hold, engaged=engaged, mode=self.mode, raw_kph=self.raw, posted_kph=posted,
      engage_rising=False, now=self.t, long_active=long_active, self_wrote_pedal=self_wrote,
      take_speed_now=take_now, traveled_kph=self.raw,
    )
    res = self.mod.update(
      enabled=self.enabled, engaged=engaged, mode=self.mode, raw_kph=self.raw,
      raw_posted_kph=self.posted, offset_kph=self.offset, now=self.t, long_active=long_active,
      self_wrote_pedal=self_wrote, stalk_routed_elsewhere=routed, take_speed_now=take_now,
    )
    if dec.seed_kph is not None:
      pub = dec.seed_kph
    else:
      pub = apply_map_speed_kph(dec.driver_kph, posted, mode=self.mode, offset_kph=self.offset,
                                engaged=engaged, op_long_software_cruise=True,
                                driver_override=dec.follow_override)
    if res.hold_kph is not None:
      pub = res.hold_kph
    if res.save_mph is not None:
      self.saves.append((round(self.t, 2), res.save_mph))
    self.t += dt
    self.pub = pub
    return pub, res

  def run(self, seconds, **kw):
    out = None
    for _ in range(int(round(seconds / DT))):
      out = self.step(**kw)
      kw = {k: v for k, v in kw.items() if k not in ("take_now",)}
    return out

  def engage(self, posted_mph=55):
    # take-speed-now seeds MAX to posted
    self.raw = kph(posted_mph) + self.offset
    self.step(engaged=True, take_now=True)
    self.run(1.0)


def mph_of(x):
  return x / MPH


# ---------------------------------------------------------------- toggle Off
@pytest.mark.parametrize("mode", [MODE_FOLLOW, MODE_CAP])
def test_toggle_off_unchanged(mode):
  s = Sim(mode=mode, enabled=False)
  s.engage()
  base = mph_of(s.pub)
  s.step(raw_mph=60)
  pub, res = s.run(15.0)
  assert res.hold_kph is None and res.save_mph is None
  assert s.saves == []
  if mode == MODE_CAP:
    assert mph_of(pub) == pytest.approx(55, abs=0.1)  # capped back to posted
  else:
    assert mph_of(pub) == pytest.approx(60, abs=0.1)  # Follow sticky as before
  assert base == pytest.approx(55, abs=0.1)


def test_toggle_off_matches_policy_exactly():
  a = Sim(mode=MODE_CAP, enabled=False)
  a.engage()
  seq = [56, 57, 60, 55, 50]
  outs_a = []
  for v in seq:
    a.step(raw_mph=v)
    outs_a.append(a.run(3.0)[0])
  # plain policy without module
  hold = MapCruiseHold()
  t = 0.0
  raw = kph(55)
  decide_map_cruise(hold, engaged=True, mode=MODE_CAP, raw_kph=raw, posted_kph=kph(55),
                    engage_rising=False, now=t, take_speed_now=True, traveled_kph=raw)
  outs_b = []
  for v in seq:
    raw = kph(v)
    for _ in range(301):
      dec = decide_map_cruise(hold, engaged=True, mode=MODE_CAP, raw_kph=raw, posted_kph=kph(55),
                              engage_rising=False, now=t, traveled_kph=raw)
      t += DT
    pub = dec.seed_kph if dec.seed_kph is not None else apply_map_speed_kph(
      dec.driver_kph, kph(55), mode=MODE_CAP, engaged=True, op_long_software_cruise=True,
      driver_override=dec.follow_override)
    outs_b.append(pub)
  for x, y in zip(outs_a, outs_b, strict=True):
    assert x == pytest.approx(y)


# ----------------------------------------------------- immediate effect On
def test_on_cap_raise_above_posted_immediate():
  s = Sim(mode=MODE_CAP, enabled=True)
  s.engage()
  pub, res = s.step(raw_mph=60)
  assert res.adjust and res.hold_kph == pytest.approx(kph(60))
  pub, _ = s.run(2.0)
  assert mph_of(pub) == pytest.approx(60, abs=0.1)


def test_on_follow_lower_immediate():
  s = Sim(mode=MODE_FOLLOW, enabled=True)
  s.engage()
  s.step(raw_mph=50)
  pub, _ = s.run(2.0)
  assert mph_of(pub) == pytest.approx(50, abs=0.1)


def test_on_follow_raise_immediate():
  s = Sim(mode=MODE_FOLLOW, enabled=True)
  s.engage()
  s.step(raw_mph=60)
  s.step(raw_mph=65)
  pub, _ = s.run(2.0)
  assert mph_of(pub) == pytest.approx(65, abs=0.1)


def test_tip_steps_1mph():
  s = Sim(mode=MODE_CAP)
  s.engage()
  s.step(raw_mph=56)
  pub, _ = s.run(1.0)
  assert mph_of(pub) == pytest.approx(56, abs=0.1)


# ------------------------------------------------------------- settle timer
def test_save_after_10s_once():
  s = Sim(mode=MODE_CAP)
  s.engage()
  t0 = s.t
  s.step(raw_mph=60)
  s.run(9.9)
  assert s.saves == []
  s.run(0.3)
  assert len(s.saves) == 1
  assert s.saves[0][1] == 60
  assert s.saves[0][0] - t0 == pytest.approx(10.0, abs=0.05)
  s.run(30.0)
  assert len(s.saves) == 1  # never re-written every frame


def test_timer_resets_on_more_clicks():
  s = Sim(mode=MODE_FOLLOW)
  s.engage()
  s.step(raw_mph=60)
  s.run(6.0)
  s.step(raw_mph=65)
  t1 = s.t
  s.run(6.0)
  s.step(raw_mph=70)
  t2 = s.t
  s.run(9.9)
  assert s.saves == []
  s.run(0.3)
  assert [x[1] for x in s.saves] == [70]
  assert s.saves[0][0] - t2 == pytest.approx(10.0, abs=0.05)
  assert t2 > t1


def test_hold_continues_after_save_until_road_changes():
  s = Sim(mode=MODE_CAP)
  s.engage()
  s.step(raw_mph=60)
  pub, _ = s.run(12.0)
  assert len(s.saves) == 1
  assert mph_of(pub) == pytest.approx(60, abs=0.1)


# ------------------------------------------------------------- cancellation
def test_cancel_on_disengage():
  s = Sim(mode=MODE_CAP)
  s.engage()
  s.step(raw_mph=60)
  s.run(5.0)
  s.run(1.0, engaged=False)
  s.run(10.0)
  assert s.saves == []
  assert s.mod.hold_kph is None


def test_cancel_on_toggle_off():
  s = Sim(mode=MODE_CAP)
  s.engage()
  s.step(raw_mph=60)
  s.run(5.0)
  pub, res = s.run(10.0, enabled=False)
  assert s.saves == []
  assert res.hold_kph is None
  assert mph_of(pub) == pytest.approx(55, abs=0.1)  # back to Cap behavior


def test_cancel_on_road_limit_change():
  s = Sim(mode=MODE_FOLLOW)
  s.engage()
  s.step(raw_mph=60)
  s.run(5.0)
  pub, res = s.run(10.0, posted_mph=45)
  assert s.saves == []
  assert res.hold_kph is None
  assert mph_of(pub) == pytest.approx(45, abs=0.1)


def test_no_save_when_limit_drops_out_then_returns_changed():
  s = Sim(mode=MODE_FOLLOW)
  s.engage()
  s.step(raw_mph=60)
  s.run(5.0)
  s.run(8.0, posted_mph=None)  # GPS dropout past the 10 s mark
  assert s.saves == []
  s.run(2.0, posted_mph=40)
  assert s.saves == []


def test_dropout_same_limit_returns_saves_when_valid():
  s = Sim(mode=MODE_FOLLOW)
  s.engage()
  s.step(raw_mph=60)
  s.run(5.0)
  s.run(8.0, posted_mph=None)
  assert s.saves == []
  s.run(0.5, posted_mph=55)
  assert [x[1] for x in s.saves] == [60]


def test_take_speed_now_clears_hold():
  s = Sim(mode=MODE_CAP)
  s.engage()
  s.step(raw_mph=60)
  s.run(3.0)
  _, res = s.step(take_now=True)
  assert res.hold_kph is None
  s.run(12.0)
  assert s.saves == []


# ---------------------------------------------------------- redundant saves
def test_no_save_when_back_to_posted():
  s = Sim(mode=MODE_FOLLOW)
  s.engage()
  s.step(raw_mph=60)
  s.run(2.0)
  s.step(raw_mph=55)
  s.run(12.0)
  assert s.saves == []


def test_no_save_when_rounds_to_posted():
  s = Sim(mode=MODE_FOLLOW)
  s.engage()
  s.step(raw_mph=56)
  s.step(raw_mph=57)
  s.run(12.0)
  assert s.saves == []  # 57 rounds to 55 == posted


# ------------------------------------------------------------------- offset
def test_offset_subtracted_before_save():
  # posted 55, offset +5 -> MAX target 60. Driver raises MAX to 65.
  s = Sim(mode=MODE_FOLLOW, posted_mph=55, offset_mph=5)
  s.engage()
  s.step(raw_mph=65)
  pub, _ = s.run(12.0)
  assert mph_of(pub) == pytest.approx(65, abs=0.1)
  assert [x[1] for x in s.saves] == [60]  # 65 - 5


def test_offset_no_redundant_save_when_equal_effective():
  s = Sim(mode=MODE_FOLLOW, posted_mph=55, offset_mph=5)
  s.engage()
  s.step(raw_mph=65)
  s.run(2.0)
  s.step(raw_mph=60)  # back to posted + offset
  s.run(12.0)
  assert s.saves == []


def test_negative_offset():
  s = Sim(mode=MODE_CAP, posted_mph=55, offset_mph=-5)
  s.engage()
  s.step(raw_mph=55)
  s.run(12.0)
  assert [x[1] for x in s.saves] == [60]


def test_limit_rounding():
  assert limit_mph_for_max(kph(57), 0) == 55
  assert limit_mph_for_max(kph(58), 0) == 60
  assert limit_mph_for_max(kph(62.5), 0) == 65
  assert limit_mph_for_max(kph(2), 0) is None
  assert limit_mph_for_max(kph(90), 0) is None
  assert limit_mph_for_max(kph(65), kph(5)) == 60


# -------------------------------------------------------- ignored changes
def test_self_write_not_adjustment():
  s = Sim(mode=MODE_CAP)
  s.engage()
  _, res = s.step(raw_mph=60, self_wrote=True)
  assert not res.adjust
  s.run(12.0)
  assert s.saves == []


def test_follow_distance_tip_not_adjustment():
  s = Sim(mode=MODE_CAP)
  s.engage()
  _, res = s.step(raw_mph=56, routed=True)
  assert not res.adjust


def test_pause_not_adjustment():
  s = Sim(mode=MODE_FOLLOW)
  s.engage()
  _, res = s.step(raw_mph=50, long_active=False)
  assert not res.adjust


def test_ego_jump_not_adjustment():
  s = Sim(mode=MODE_FOLLOW)
  s.engage()
  _, res = s.step(raw_mph=62)  # 7 mph jump: not a 1/5 mph or kph stalk step
  assert not res.adjust


@pytest.mark.parametrize("mode", [MODE_OFF, MODE_DISPLAY])
def test_maps_off_or_display_ignored(mode):
  s = Sim(mode=mode)
  s.engage()
  s.step(raw_mph=60)
  _, res = s.run(12.0)
  assert s.saves == [] and res.hold_kph is None


def test_no_adjust_without_valid_road():
  s = Sim(mode=MODE_FOLLOW)
  s.engage()
  s.run(1.0, posted_mph=None)
  _, res = s.step(raw_mph=60)
  assert res.hold_kph is None
  s.run(12.0)
  assert s.saves == []


# ------------------------------------------------------------- save path
class FakeParams:
  def __init__(self):
    self.d = {}

  def put(self, k, v):
    self.d[k] = json.dumps(v)

  def get_bool(self, k):
    return self.d.get(k, False)


def test_save_manual_limit_uses_manual_path():
  p = FakeParams()
  anchor = {"way_id": 42, "lat": 45.31, "lon": -95.60, "heading": 90.0}
  assert m.save_manual_limit(60, 123.0, p, anchor=anchor)
  assert parse_manual(p.d[PARAM_MANUAL]) == {
    "mph": 60, "seq": 123.0, "forward_only": True,
    "way_id": 42, "lat": 45.31, "lon": -95.60, "heading": 90.0,
  }
  assert not m.save_manual_limit(57, 124.0, p)  # not a 5 mph step: rejected by validation


def test_stalk_anchors_at_first_bump_not_ten_seconds_later():
  o = MaxSpeedMapOverride()
  a0 = {"way_id": 10, "lat": 45.0, "lon": -95.0, "heading": 90.0}
  a1 = {"way_id": 11, "lat": 45.0, "lon": -94.99, "heading": 90.0}
  a2 = {"way_id": 12, "lat": 45.0, "lon": -94.98, "heading": 90.0}
  posted = 55 * CV.MPH_TO_KPH
  # Steady baseline
  o.update(enabled=True, engaged=True, mode=MODE_FOLLOW, raw_kph=posted, raw_posted_kph=posted, now=0.0, anchor=a0)
  # First bump at t=1.0 -> anchors at a0
  o.update(enabled=True, engaged=True, mode=MODE_FOLLOW, raw_kph=60 * CV.MPH_TO_KPH, raw_posted_kph=posted, now=1.0, anchor=a0)
  # Second bump at t=4.0 at a1 -> keeps first-bump anchor a0, restarts 10 s timer
  o.update(enabled=True, engaged=True, mode=MODE_FOLLOW, raw_kph=65 * CV.MPH_TO_KPH, raw_posted_kph=posted, now=4.0, anchor=a1)
  # Car has moved to a2 when settle fires at t=14.0 -> save_anchor is still a0
  res = o.update(enabled=True, engaged=True, mode=MODE_FOLLOW, raw_kph=65 * CV.MPH_TO_KPH, raw_posted_kph=posted, now=14.0, anchor=a2)
  assert res.save_mph == 65
  assert res.save_anchor == a0


def test_confirmed_sign_immediately_releases_hold_and_cancels_pending_save():
  o = MaxSpeedMapOverride()
  posted = 55 * CV.MPH_TO_KPH
  # Initial steady state with an older already-seen sign seq=1
  o.update(enabled=True, engaged=True, mode=MODE_CAP, raw_kph=posted, raw_posted_kph=posted, now=0.0, sign_confirm_seq=1)
  # Driver bumps stalk up by 5 mph (55 -> 60) -> hold active, 10 s timer running
  r1 = o.update(enabled=True, engaged=True, mode=MODE_CAP, raw_kph=60 * CV.MPH_TO_KPH, raw_posted_kph=posted, now=1.0, sign_confirm_seq=1)
  assert abs(r1.hold_kph - 60 * CV.MPH_TO_KPH) < 1e-6
  assert o.pending is True
  # At t=5.0 driver confirms a speed sign (seq=2), even while raw_posted_kph hasn't changed yet
  r2 = o.update(enabled=True, engaged=True, mode=MODE_CAP, raw_kph=60 * CV.MPH_TO_KPH, raw_posted_kph=posted, now=5.0, sign_confirm_seq=2)
  assert r2.released_by_sign is True
  assert r2.hold_kph is None
  assert o.pending is False
  # Past 10 s: nothing is saved
  r3 = o.update(enabled=True, engaged=True, mode=MODE_CAP, raw_kph=60 * CV.MPH_TO_KPH, raw_posted_kph=posted, now=16.0, sign_confirm_seq=2)
  assert r3.save_mph is None
  assert r3.hold_kph is None


def test_read_sign_confirm_seq():
  class P:
    def __init__(self, v):
      self.v = v

    def get(self, k):
      return self.v
  assert m.read_sign_confirm_seq(P(None)) is None
  assert m.read_sign_confirm_seq(P({"id": 5, "mph": 50, "answered": False})) is None
  assert m.read_sign_confirm_seq(P({"id": 5, "mph": 50, "answered": True, "yes": False, "answer": "no"})) is None
  assert m.read_sign_confirm_seq(P({"id": 5, "mph": 50, "answered": True, "yes": True, "answer": "yes"})) == 5
  assert m.read_sign_confirm_seq(P(json.dumps({"id": 7, "mph": 45, "answered": True, "yes": True}))) == 7


def test_param_key_default_on_and_backed_up():
  from openpilot.selfdrive.ev.settings_backup import backup
  keys = open("openpilot/common/nap_params_keys.h").read()
  line = next(ln for ln in keys.splitlines() if f'"{PARAM_MAX_SPEED_UPDATES_MAP}"' in ln)
  assert 'BOOL, "1"' in line
  assert PARAM_MAX_SPEED_UPDATES_MAP in backup.ALL_BACKED_UP_KEYS
  assert PARAM_MAX_SPEED_UPDATES_MAP in backup._BOOL_KEYS


def test_reset_to_defaults_restores_on():
  src = open("openpilot/selfdrive/ui/layouts/settings/nap_content.py").read()
  assert 'params.put_bool(EV_MAX_SPEED_UPDATES_MAP, True)' in src


def test_read_enabled():
  class P:
    def __init__(self, v):
      self.v = v

    def get_bool(self, k):
      if isinstance(self.v, Exception):
        raise self.v
      return self.v
  assert read_enabled(P(True)) is True
  assert read_enabled(P(False)) is False
  assert read_enabled(P(KeyError("x"))) is False


def test_ui_has_toggle():
  for f in ("openpilot/selfdrive/ui/layouts/settings/map_speed.py",
            "openpilot/selfdrive/ui/mici/layouts/settings/map_speed.py"):
    assert "EV_MAX_SPEED_UPDATES_MAP" in open(f).read()
