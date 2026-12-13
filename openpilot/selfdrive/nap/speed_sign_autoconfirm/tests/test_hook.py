import json
import math
from datetime import datetime, UTC
from types import SimpleNamespace as NS

from openpilot.selfdrive.nap.speed_sign_autoconfirm import daylight
from openpilot.selfdrive.nap.speed_sign_autoconfirm.hook import SpeedSignAutoConfirm, digit_fields, votes_summary
from openpilot.selfdrive.speedsignd.auto_confirm import match_source
from openpilot.selfdrive.speedsignd.confirm import PlateState

LAT, LON = 45.3088, -95.5797
MPH_MS = 0.44704


def _ms(*t):
  return int(datetime(*t, tzinfo=UTC).timestamp() * 1000)


DAY_MS = _ms(2026, 6, 15, 18, 0)       # 1 pm CDT, sun high at LAT / LON
NIGHT_MS = _ms(2026, 6, 16, 5, 0)      # midnight CDT


def tick(h, *a, **kw):
  kw.setdefault("unix_ms", DAY_MS)
  return h.tick(*a, **kw)


def ahead(m, brg=90.0):
  r = math.radians(brg)
  return (LAT + m * math.cos(r) / 111_320.0, LON + m * math.sin(r) / (111_320.0 * math.cos(math.radians(LAT))), brg)


class FakeParams:
  def __init__(self, **kv):
    self.d = dict(kv)

  def get_bool(self, k):
    return bool(self.d.get(k, False))

  def get(self, k):
    return self.d.get(k)

  def put(self, k, v):
    self.d[k] = v


def md(osm=0, tesla=0, limit=None, source="osm", way=1557241351):
  return NS(osmRawMph=osm, teslaBaseMph=tesla, teslaValid=tesla > 0, teslaMppMph=0,
            speedLimitValid=limit is not None, speedLimit=(limit or 0) * MPH_MS,
            source=source, wayId=way, tempActive=False)


def plate(mph=50, conf=0.90, school=False, construction=False, reads=2, ctx=True, digit=None):
  p = PlateState()
  extra = {"reads": reads, "agree_conf": conf, "conflict": False, "ctx_known": ctx,
           "school": school, "construction": construction, "ctx_reads": 2}
  if digit is not None:
    extra["digit_agree"] = digit
  p.propose(mph, conf, way_id=1557241351, heading=90.0, lat=LAT, lon=LON, read_id=("r", 1), now=100.0, extra=extra)
  return p


def hook(tmp_path, **params):
  h = SpeedSignAutoConfirm(log_path=str(tmp_path / "prompts.jsonl"))
  h.refresh(FakeParams(**params), 0.0)
  return h


class Recorder:
  def __init__(self):
    self.override, self.temp = [], []

  def req(self, mph, rec, seq, **kw):
    self.override.append((mph, kw))
    return True

  def tmp(self, mph, rec, **kw):
    self.temp.append((mph, kw))
    return True


def test_default_off_regular_sign_stays_manual(tmp_path):
  h = SpeedSignAutoConfirm(log_path=str(tmp_path / "p.jsonl"))
  h.refresh(FakeParams(), 0.0)   # nothing set -> defaults
  assert not h.enabled and not h.construction_temp and (h.t_high, h.t_low) == (0.95, 0.85)
  pl, rc = plate(conf=0.99), Recorder()
  assert tick(h, pl, md(osm=50), ahead(100), 101.0, request=rc.req, request_temp=rc.tmp) is None
  assert pl.proposal is not None and rc.override == [] and rc.temp == []


def test_enabled_tier1_and_tier2_use_the_override_path(tmp_path):
  h, rc = hook(tmp_path, NAPSpeedSignAutoConfirm=True), Recorder()
  pl = plate(conf=0.96)
  d = tick(h, pl, None, None, 101.0, request=rc.req, request_temp=rc.tmp)
  assert d.tier == 1 and rc.override[0][1]["auto"] == "sign" and pl.proposal is None and pl.confirmed_mph == 50
  pl = plate(conf=0.90)
  assert tick(h, pl, md(osm=52, tesla=52), ahead(30), 101.0, request=rc.req) is None      # not past the sign yet
  d = tick(h, pl, md(osm=52, tesla=52), ahead(100), 102.0, request=rc.req)
  assert d.tier == 2 and rc.override[-1][1]["auto"] == "osm"


def test_school_sign_never_auto_confirms_even_enabled(tmp_path):
  h, rc = hook(tmp_path, NAPSpeedSignAutoConfirm=True, NAPSpeedSignConstructionTemp=True), Recorder()
  for conf in (0.99, 0.90):
    pl = plate(mph=25, conf=conf, school=True)
    for gps in (None, ahead(100)):
      assert tick(h, pl, md(osm=25, tesla=25, limit=25), gps, 101.0, request=rc.req, request_temp=rc.tmp) is None
    assert pl.proposal is not None     # the driver still gets the prompt
  assert rc.override == [] and rc.temp == []


def test_construction_sign_applies_now_but_is_never_persisted(tmp_path):
  from openpilot.selfdrive.mapd import speed_overrides, temp_limit
  params = FakeParams(NAPSpeedSignAutoConfirm=True, NAPSpeedSignConstructionTemp=True)
  h = hook(tmp_path, **params.d)
  persisted = []
  pl = plate(mph=45, conf=0.99, construction=True)

  def no_persist(*a, **k):
    persisted.append(a)
    return True

  def real_temp(mph, rec, **kw):   # the real Temp writer, into fake params
    return temp_limit.request_temp(mph, rec, params=params, **kw)
  d = tick(h, pl, md(osm=55, tesla=55, limit=55), ahead(100), 101.0, request=no_persist, request_temp=real_temp)
  assert d.action == "temp" and pl.temp_mph == 45 and pl.confirmed_mph == 0 and pl.proposal is None
  assert persisted == []                                         # never request_override
  assert speed_overrides.PARAM not in params.d                   # NAPSpeedSignConfirmed untouched
  assert temp_limit.parse_temp(params.d[temp_limit.PARAM])["mph"] == 45   # this-drive Temp only


def test_construction_without_its_param_stays_manual_and_unsaved(tmp_path):
  h, rc = hook(tmp_path, NAPSpeedSignAutoConfirm=True), Recorder()
  pl = plate(mph=45, conf=0.99, construction=True)
  assert tick(h, pl, md(osm=45, limit=55), ahead(100), 101.0, request=rc.req, request_temp=rc.tmp) is None
  assert pl.proposal is not None and rc.override == [] and rc.temp == []


def test_construction_temp_never_raises_the_limit(tmp_path):
  h, rc = hook(tmp_path, NAPSpeedSignConstructionTemp=True), Recorder()
  pl = plate(mph=65, conf=0.99, construction=True)
  assert tick(h, pl, md(limit=55), ahead(100), 101.0, request=rc.req, request_temp=rc.tmp) is None
  assert rc.temp == []


def test_legacy_exact_match_excludes_school_and_construction():
  gps = ahead(100)
  assert match_source(plate(mph=50, conf=0.9).proposal, md(tesla=50), *gps) == "tesla"
  assert match_source(plate(mph=25, conf=0.9, school=True).proposal, md(tesla=25), *gps) is None
  assert match_source(plate(mph=45, conf=0.9, construction=True).proposal, md(osm=45), *gps) is None


def test_bad_threshold_params_fall_back():
  h = SpeedSignAutoConfirm(log_path="/dev/null")
  h.refresh(FakeParams(NAPSpeedSignAutoConfirmHigh=b"0.5", NAPSpeedSignAutoConfirmLow=b"0.9"), 0.0)
  assert (h.t_high, h.t_low) == (0.95, 0.85)
  h._param_t = -1e9
  h.refresh(FakeParams(NAPSpeedSignAutoConfirmHigh=b"0.97", NAPSpeedSignAutoConfirmLow=b"0.8"), 0.0)
  assert (h.t_high, h.t_low) == (0.97, 0.8)


def test_votes_summary():
  v = [(50, 0.91, 40, object(), "agree"), (50, 0.88, 44, object(), "class"), (0, 0.0, 30, None, "none")]
  assert votes_summary(v, 50) == {"reads": 2, "agree_conf": 0.88, "conflict": False}
  assert votes_summary(v + [(60, 0.7, 50, object(), "agree")], 50)["conflict"] is True


def test_prompt_log_records_conf_and_driver_outcome(tmp_path):
  h = hook(tmp_path)
  pl = plate(mph=50, conf=0.9)
  tick(h, pl, md(osm=50, limit=50), None, 100.0)
  pl.answer({"seq": pl.proposal.seq, "mph": 50, "yes": False, "answer": "no"})
  tick(h, pl, md(osm=50), None, 103.0)
  pl.propose(40, 0.88, read_id=("r", 2), now=104.0, extra={"reads": 2, "ctx_known": True})
  tick(h, pl, None, None, 104.0)
  pl.expire(200.0)
  tick(h, pl, None, None, 200.0)
  rows = [json.loads(x) for x in open(tmp_path / "prompts.jsonl")]
  assert [(r["mph"], r["outcome"]) for r in rows] == [(50, "no"), (40, "timeout")]
  assert rows[0]["conf"] == 0.9 and rows[0]["osm"] == 50 and rows[0]["limit"] == 50
  assert rows[0]["decision"] == "before_zone" and rows[0]["enabled"] is False   # shadow decision, nothing applied


def test_window_param(tmp_path):
  from openpilot.selfdrive.nap.speed_sign_autoconfirm.hook import SpeedSignAutoConfirm
  h = SpeedSignAutoConfirm(log_path=str(tmp_path / "p.jsonl"))
  h.refresh(FakeParams(), 0.0)
  assert h.window == 5
  for v, expect in ((b"15", 15), (b"0", 0), (b"3", 3), (b"25", 5), (b"-1", 5), (b"x", 5)):
    h._param_t = -1e9
    h.refresh(FakeParams(NAPSpeedSignAutoConfirmWindowMph=v), 0.0)
    assert h.window == expect, v


def test_tier2_needs_both_maps_to_agree(tmp_path):
  # Justin Dec 9 2026: one map alone, or OSM != Tesla, leaves the prompt to the driver.
  h, rc = hook(tmp_path, NAPSpeedSignAutoConfirm=True), Recorder()
  for m in (md(osm=50), md(tesla=50), md(osm=50, tesla=55), md(osm=55, tesla=50)):
    pl = plate(mph=50, conf=0.90)
    assert tick(h, pl, m, ahead(100), 101.0, request=rc.req) is None
    assert pl.proposal is not None
  assert rc.override == []
  pl = plate(mph=50, conf=0.90)
  d = tick(h, pl, md(osm=50, tesla=50), ahead(100), 102.0, request=rc.req)
  assert d is not None and d.tier == 2 and len(rc.override) == 1


def test_tier2_ten_off_blocked_at_5_allowed_at_15(tmp_path):
  h, rc = hook(tmp_path, NAPSpeedSignAutoConfirm=True), Recorder()
  pl = plate(mph=50, conf=0.90)
  assert tick(h, pl, md(osm=60, tesla=60), ahead(100), 101.0, request=rc.req) is None
  assert pl.proposal is not None and rc.override == []
  h._param_t = -1e9
  h.refresh(FakeParams(NAPSpeedSignAutoConfirm=True, NAPSpeedSignAutoConfirmWindowMph=b"15"), 0.0)
  d = tick(h, pl, md(osm=60, tesla=60), ahead(100), 102.0, request=rc.req)
  assert d is not None and d.tier == 2 and len(rc.override) == 1


# ---- Dec 13 2026: daytime gate, digit reader, already-confirmed suppression
def test_night_and_unknown_clock_stay_manual_even_enabled(tmp_path):
  h, rc = hook(tmp_path, NAPSpeedSignAutoConfirm=True), Recorder()
  for unix_ms in (NIGHT_MS, None):
    for conf, m, gps in ((0.97, None, None), (0.90, md(osm=52, tesla=52), ahead(100))):
      pl = plate(conf=conf)
      assert tick(h, pl, m, gps, 101.0, request=rc.req, unix_ms=unix_ms) is None
      assert pl.proposal is not None          # the driver still gets the prompt
  assert rc.override == []
  pl = plate(conf=0.97)
  assert tick(h, pl, None, None, 101.0, request=rc.req).tier == 1       # same prompt at noon confirms


def test_sun_location_falls_back_to_the_read_position_without_gps(tmp_path):
  h, rc = hook(tmp_path, NAPSpeedSignAutoConfirm=True), Recorder()
  assert tick(h, plate(conf=0.97), None, None, 101.0, request=rc.req, unix_ms=DAY_MS) is not None
  assert tick(h, plate(conf=0.97), None, None, 101.0, request=rc.req, unix_ms=NIGHT_MS) is None


def test_digit_disagree_blocks_and_required_missing_blocks(tmp_path):
  h, rc = hook(tmp_path, NAPSpeedSignAutoConfirm=True), Recorder()
  pl = plate(conf=0.99, digit=False)
  assert tick(h, pl, None, None, 101.0, request=rc.req) is None and pl.proposal is not None
  pl = plate(conf=0.99)                                   # no digit reader on this build: not blocked by default
  assert tick(h, pl, None, None, 101.0, request=rc.req).tier == 1
  h.require_digit_agree = True
  pl = plate(conf=0.99)
  assert tick(h, pl, None, None, 101.0, request=rc.req) is None and pl.proposal is not None
  pl = plate(conf=0.99, digit=True)
  assert tick(h, pl, None, None, 101.0, request=rc.req).tier == 1
  assert len(rc.override) == 2


def test_digit_fields_convention():
  assert digit_fields(None, None, 50) == {}
  assert digit_fields(50, 0.5, 50)["digit_agree"] is True          # agree@0.5 is inclusive
  assert digit_fields(50, 0.49, 50)["digit_agree"] is False
  assert digit_fields(60, 0.99, 50)["digit_agree"] is False
  assert digit_fields(0, 0.0, 50)["digit_agree"] is False          # ran, read nothing
  h = SpeedSignAutoConfirm(log_path="/dev/null")
  out = h.proposal_fields("t", [(50, 0.9, 40, None, "agree")], 50, digit={"digit_mph": 50, "digit_conf": 0.8})
  assert out["digit_agree"] is True and out["reads"] == 1
  out = h.proposal_fields("t", [], 50, digit={"digit_mph": 50, "digit_conf": 0.1, "digit_agree": True})
  assert out["digit_agree"] is True                                # a supplied digit_agree wins
  assert "digit_agree" not in h.proposal_fields("t", [], 50)


def test_already_confirmed_closes_the_prompt_without_storing(tmp_path):
  h, rc = hook(tmp_path, NAPSpeedSignAutoConfirm=True), Recorder()
  for unix_ms in (DAY_MS, NIGHT_MS):                           # day and night alike
    pl = plate(conf=0.90)
    d = tick(h, pl, md(source="sign", limit=50), ahead(100), 101.0, request=rc.req, request_temp=rc.tmp, unix_ms=unix_ms)
    assert d.action == "skip" and d.reason == "already_confirmed"
    assert pl.proposal is None and pl.plate_mph == 0 and pl.last_close == (pl.seq, "already_confirmed")
    assert pl.confirmed_mph == 0                                # nothing was confirmed or stored
    assert pl.propose(50, 0.9, way_id=1, read_id=("r", 1), now=102.0) is None   # same read is not re-asked
  assert rc.override == [] and rc.temp == [] and h.skipped == 2 and h.count == 0
  rows = [json.loads(x) for x in (tmp_path / "prompts.jsonl").read_text().splitlines()]
  assert [r["outcome"] for r in rows] == ["already_confirmed", "already_confirmed"]
  assert rows[0]["decision"] == "already_confirmed" and rows[0]["sun_elev"] > 3 and rows[1]["sun_elev"] < 3


def test_a_different_mph_or_no_override_still_prompts_at_night(tmp_path):
  h, rc = hook(tmp_path, NAPSpeedSignAutoConfirm=True), Recorder()
  for m in (md(source="sign", limit=45), md(source="osm", limit=50), md(source="sign", limit=50, way=9), None):
    pl = plate(conf=0.90)
    assert tick(h, pl, m, ahead(100), 101.0, request=rc.req, unix_ms=NIGHT_MS) is None
    assert pl.proposal is not None
  assert rc.override == [] and h.skipped == 0


def test_already_confirmed_only_acts_when_enabled(tmp_path):
  h, rc = hook(tmp_path), Recorder()                           # default off
  pl = plate(conf=0.90)
  assert tick(h, pl, md(source="sign", limit=50), ahead(100), 101.0, request=rc.req) is None
  assert pl.proposal is not None and h.skipped == 0           # still logged as the shadow decision
  assert h._open["decision"] == "already_confirmed"


def test_default_policy_constants():
  from openpilot.selfdrive.nap.speed_sign_autoconfirm import hook as hk
  assert hk.REQUIRE_DIGIT_AGREE is False and SpeedSignAutoConfirm().require_digit_agree is False
  assert daylight.DAY_SUN_ELEV_MIN_DEG == 3.0


# ---- night toggle
def test_night_param_default_off_and_missing_param_is_off():
  from openpilot.selfdrive.nap.speed_sign_autoconfirm.hook import PARAM_NIGHT
  assert PARAM_NIGHT == "NAPSpeedSignAutoConfirmNight"
  h = SpeedSignAutoConfirm(log_path="/dev/null")
  h.refresh(FakeParams(), 0.0)
  assert h.allow_night is False

  class NoParam:
    def get_bool(self, k):
      if k == PARAM_NIGHT:
        raise Exception("unknown param")
      return False

    def get(self, k):
      return None
  h.refresh(NoParam(), 10.0)
  assert h.allow_night is False


def test_night_param_allows_night_confirm_only_when_set(tmp_path):
  on = {"NAPSpeedSignAutoConfirm": True, "NAPSpeedSignAutoConfirmNight": True}
  h, rc = hook(tmp_path, **on), Recorder()
  assert h.allow_night is True
  for unix_ms in (NIGHT_MS, None):
    pl = plate(conf=0.97)
    d = tick(h, pl, None, None, 101.0, request=rc.req, unix_ms=unix_ms)
    assert d.tier == 1 and pl.proposal is None
    pl = plate(conf=0.90)
    d = tick(h, pl, md(osm=52, tesla=52), ahead(100), 101.0, request=rc.req, unix_ms=unix_ms)
    assert d.tier == 2 and pl.proposal is None
  assert len(rc.override) == 4

  # default off: same night / unknown-clock prompts stay for the driver
  h2, rc2 = hook(tmp_path, NAPSpeedSignAutoConfirm=True), Recorder()
  for unix_ms in (NIGHT_MS, None):
    pl = plate(conf=0.97)
    assert tick(h2, pl, None, None, 101.0, request=rc2.req, unix_ms=unix_ms) is None and pl.proposal is not None
  assert rc2.override == []


def test_night_param_still_honours_school_digit_and_maps(tmp_path):
  h, rc = hook(tmp_path, NAPSpeedSignAutoConfirm=True, NAPSpeedSignAutoConfirmNight=True), Recorder()
  for pl, m in ((plate(mph=25, conf=0.99, school=True), md(osm=25, tesla=25)),
                (plate(conf=0.99, digit=False), None),
                (plate(conf=0.90), md(osm=50, tesla=55))):
    assert tick(h, pl, m, ahead(100), 101.0, request=rc.req, unix_ms=NIGHT_MS) is None
    assert pl.proposal is not None
  assert rc.override == []


def test_night_param_alone_does_nothing(tmp_path):
  h, rc = hook(tmp_path, NAPSpeedSignAutoConfirmNight=True), Recorder()   # master switch still off
  pl = plate(conf=0.97)
  assert tick(h, pl, None, None, 101.0, request=rc.req, unix_ms=NIGHT_MS) is None
  assert pl.proposal is not None and rc.override == []
