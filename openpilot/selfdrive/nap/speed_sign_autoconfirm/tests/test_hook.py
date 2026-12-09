import json
import math
from types import SimpleNamespace as NS

from openpilot.selfdrive.nap.speed_sign_autoconfirm.hook import SpeedSignAutoConfirm, votes_summary
from openpilot.selfdrive.speedsignd.auto_confirm import match_source
from openpilot.selfdrive.speedsignd.confirm import PlateState

LAT, LON = 45.3088, -95.5797
MPH_MS = 0.44704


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


def md(osm=0, tesla=0, limit=None):
  return NS(osmRawMph=osm, teslaBaseMph=tesla, teslaValid=tesla > 0, teslaMppMph=0,
            speedLimitValid=limit is not None, speedLimit=(limit or 0) * MPH_MS)


def plate(mph=50, conf=0.90, school=False, construction=False, reads=2, ctx=True):
  p = PlateState()
  p.propose(mph, conf, way_id=1557241351, heading=90.0, lat=LAT, lon=LON, read_id=("r", 1), now=100.0,
            extra={"reads": reads, "agree_conf": conf, "conflict": False, "ctx_known": ctx,
                   "school": school, "construction": construction, "ctx_reads": 2})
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
  assert h.tick(pl, md(osm=50), ahead(100), 101.0, request=rc.req, request_temp=rc.tmp) is None
  assert pl.proposal is not None and rc.override == [] and rc.temp == []


def test_enabled_tier1_and_tier2_use_the_override_path(tmp_path):
  h, rc = hook(tmp_path, NAPSpeedSignAutoConfirm=True), Recorder()
  pl = plate(conf=0.96)
  d = h.tick(pl, None, None, 101.0, request=rc.req, request_temp=rc.tmp)
  assert d.tier == 1 and rc.override[0][1]["auto"] == "sign" and pl.proposal is None and pl.confirmed_mph == 50
  pl = plate(conf=0.90)
  assert h.tick(pl, md(osm=52, tesla=52), ahead(30), 101.0, request=rc.req) is None      # not past the sign yet
  d = h.tick(pl, md(osm=52, tesla=52), ahead(100), 102.0, request=rc.req)
  assert d.tier == 2 and rc.override[-1][1]["auto"] == "osm"


def test_school_sign_never_auto_confirms_even_enabled(tmp_path):
  h, rc = hook(tmp_path, NAPSpeedSignAutoConfirm=True, NAPSpeedSignConstructionTemp=True), Recorder()
  for conf in (0.99, 0.90):
    pl = plate(mph=25, conf=conf, school=True)
    for gps in (None, ahead(100)):
      assert h.tick(pl, md(osm=25, tesla=25, limit=25), gps, 101.0, request=rc.req, request_temp=rc.tmp) is None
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
  d = h.tick(pl, md(osm=55, tesla=55, limit=55), ahead(100), 101.0, request=no_persist, request_temp=real_temp)
  assert d.action == "temp" and pl.temp_mph == 45 and pl.confirmed_mph == 0 and pl.proposal is None
  assert persisted == []                                         # never request_override
  assert speed_overrides.PARAM not in params.d                   # NAPSpeedSignConfirmed untouched
  assert temp_limit.parse_temp(params.d[temp_limit.PARAM])["mph"] == 45   # this-drive Temp only


def test_construction_without_its_param_stays_manual_and_unsaved(tmp_path):
  h, rc = hook(tmp_path, NAPSpeedSignAutoConfirm=True), Recorder()
  pl = plate(mph=45, conf=0.99, construction=True)
  assert h.tick(pl, md(osm=45, limit=55), ahead(100), 101.0, request=rc.req, request_temp=rc.tmp) is None
  assert pl.proposal is not None and rc.override == [] and rc.temp == []


def test_construction_temp_never_raises_the_limit(tmp_path):
  h, rc = hook(tmp_path, NAPSpeedSignConstructionTemp=True), Recorder()
  pl = plate(mph=65, conf=0.99, construction=True)
  assert h.tick(pl, md(limit=55), ahead(100), 101.0, request=rc.req, request_temp=rc.tmp) is None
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
  h.tick(pl, md(osm=50, limit=50), None, 100.0)
  pl.answer({"seq": pl.proposal.seq, "mph": 50, "yes": False, "answer": "no"})
  h.tick(pl, md(osm=50), None, 103.0)
  pl.propose(40, 0.88, read_id=("r", 2), now=104.0, extra={"reads": 2, "ctx_known": True})
  h.tick(pl, None, None, 104.0)
  pl.expire(200.0)
  h.tick(pl, None, None, 200.0)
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
    assert h.tick(pl, m, ahead(100), 101.0, request=rc.req) is None
    assert pl.proposal is not None
  assert rc.override == []
  pl = plate(mph=50, conf=0.90)
  d = h.tick(pl, md(osm=50, tesla=50), ahead(100), 102.0, request=rc.req)
  assert d is not None and d.tier == 2 and len(rc.override) == 1


def test_tier2_ten_off_blocked_at_5_allowed_at_15(tmp_path):
  h, rc = hook(tmp_path, NAPSpeedSignAutoConfirm=True), Recorder()
  pl = plate(mph=50, conf=0.90)
  assert h.tick(pl, md(osm=60, tesla=60), ahead(100), 101.0, request=rc.req) is None
  assert pl.proposal is not None and rc.override == []
  h._param_t = -1e9
  h.refresh(FakeParams(NAPSpeedSignAutoConfirm=True, NAPSpeedSignAutoConfirmWindowMph=b"15"), 0.0)
  d = h.tick(pl, md(osm=60, tesla=60), ahead(100), 102.0, request=rc.req)
  assert d is not None and d.tier == 2 and len(rc.override) == 1
