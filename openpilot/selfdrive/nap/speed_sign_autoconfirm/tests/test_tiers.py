from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.nap.speed_sign_autoconfirm import tiers as T
from openpilot.selfdrive.speedsignd.confirm import PlateState

MPH_MS = 0.44704


def prop(mph=50, conf=0.90, reads=2, agree=None, conflict=False, ctx=True, school=False, construction=False):
  ps = PlateState()
  return ps.propose(mph, conf, way_id=7, heading=90.0, lat=45.3, lon=-95.6, read_id=("r", 1), now=1.0, extra={
    "reads": reads, "agree_conf": conf if agree is None else agree, "conflict": conflict,
    "ctx_known": ctx, "school": school, "construction": construction})


def md(osm=0, tesla=0, tesla_valid=True, limit=None):
  return NS(osmRawMph=osm, teslaBaseMph=tesla, teslaValid=tesla_valid,
            speedLimitValid=limit is not None, speedLimit=(limit or 0) * MPH_MS)


def d(p, m=None, **kw):
  kw.setdefault("past_sign", True)
  return T.decide(p, m, t_high=0.95, t_low=0.85, **kw)


# ---- tier boundaries
def test_tier1_at_threshold_confirms_on_sign_alone_without_any_map():
  r = d(prop(conf=0.95), None)
  assert (r.action, r.tier, r.source) == (T.CONFIRM, 1, "sign")


def test_tier1_ignores_map_disagreement_and_position():
  r = d(prop(mph=30, conf=0.96), md(osm=65, tesla=65), past_sign=False)
  assert (r.action, r.tier) == (T.CONFIRM, 1)


def test_just_below_t_high_needs_the_map():
  assert d(prop(conf=0.9499), None).reason == "no_map"
  r = d(prop(conf=0.9499), md(osm=50))
  assert (r.action, r.tier, r.source) == (T.CONFIRM, 2, "osm")


def test_t_low_is_inclusive_and_below_is_manual():
  assert d(prop(conf=0.85), md(osm=50)).tier == 2
  assert d(prop(conf=0.8499), md(osm=50)).action == T.MANUAL
  assert d(prop(conf=0.8499), md(osm=50)).reason == "low_conf"


def test_tier_uses_the_weakest_agreeing_read():
  # top read 0.97 but the other agreeing read is 0.88 -> tier 2, not tier 1
  r = d(prop(conf=0.97, agree=0.88), md(tesla=50))
  assert (r.tier, r.source) == (2, "tesla")


# ---- the tier-2 map window (default 5 mph, Justin Dec 9 2026; was 15)
@pytest.mark.parametrize("osm,tesla,valid,expect", [
  (55, 0, True, "osm"),        # OSM only, exactly 5 away -> ok (inclusive)
  (56, 0, True, None),         # OSM only, 6 away
  (0, 45, True, "tesla"),      # Tesla only, 5 away
  (0, 44, True, None),         # Tesla only, 6 away
  (0, 50, False, None),        # Tesla not debounced -> ignored; no OSM -> no map
  (80, 45, True, "tesla"),     # both: OSM off by 30, Tesla within 5 -> ok
  (45, 80, True, "osm"),       # both: OSM within 5
  (60, 60, True, None),        # both off by 10 (would have passed the old 15 window)
  (40, 40, True, None),        # both off by 10
  (0, 0, True, None),          # neither
])
def test_five_mph_window_default(osm, tesla, valid, expect):
  assert T.MAP_WINDOW_MPH == 5
  r = d(prop(mph=50, conf=0.90), md(osm=osm, tesla=tesla, tesla_valid=valid))
  if expect is None:
    assert r.action == T.MANUAL
    assert r.reason in ("map_disagrees", "no_map")
  else:
    assert (r.action, r.tier, r.source) == (T.CONFIRM, 2, expect)


def test_explicit_window_param_widens_and_narrows():
  # The window is a param: 15 restores the old behavior, 0 needs an exact match.
  p = prop(mph=50, conf=0.90)
  assert d(p, md(osm=60), window=5).action == T.MANUAL
  assert d(p, md(osm=60), window=15).tier == 2
  assert d(p, md(osm=65), window=15).tier == 2
  assert d(p, md(osm=66), window=15).action == T.MANUAL
  assert d(p, md(osm=50), window=0).tier == 2
  assert d(p, md(osm=55), window=0).action == T.MANUAL


def test_neither_map_is_no_map():
  assert d(prop(conf=0.90), md()).reason == "no_map"
  assert d(prop(conf=0.90), md(tesla=50, tesla_valid=False)).reason == "no_map"


def test_tier2_waits_until_past_the_sign():
  assert d(prop(conf=0.90), md(osm=50), past_sign=False).action == T.WAIT


# ---- gating
def test_single_read_conflict_and_unknown_context_stay_manual():
  assert d(prop(conf=0.99, reads=1), md(osm=50)).reason == "single_read"
  assert d(prop(conf=0.99, conflict=True), md(osm=50)).reason == "conflict"
  assert d(prop(conf=0.99, ctx=False), md(osm=50)).reason == "no_context"


# ---- school: never, in either tier
@pytest.mark.parametrize("conf", [0.99, 0.95, 0.90, 0.85])
def test_school_never_auto_confirms(conf):
  for m in (None, md(osm=25), md(tesla=25), md(osm=25, tesla=25, limit=25)):
    r = d(prop(mph=25, conf=conf, school=True), m)
    assert r.action == T.MANUAL and r.reason == "school"
    r = d(prop(mph=25, conf=conf, school=True, construction=True), m, construction_temp=True)
    assert r.action == T.MANUAL and r.reason == "school"


# ---- construction: Temp only, never a confirm
def test_construction_never_confirms_and_temp_needs_its_param():
  p = prop(mph=45, conf=0.99, construction=True)
  assert d(p, md(osm=45, limit=55)).reason == "construction"
  assert d(p, md(osm=45, limit=55)).action == T.MANUAL
  r = d(p, md(osm=45, limit=55), construction_temp=True)
  assert (r.action, r.source) == (T.TEMP, "temp")


def test_construction_temp_never_raises_and_needs_a_known_limit():
  assert d(prop(mph=65, conf=0.99, construction=True), md(limit=55), construction_temp=True).reason == "construction_raises"
  assert d(prop(mph=55, conf=0.99, construction=True), md(limit=55), construction_temp=True).action == T.TEMP
  assert d(prop(mph=45, conf=0.99, construction=True), md(), construction_temp=True).reason == "construction_no_limit"
  assert d(prop(mph=45, conf=0.80, construction=True), md(limit=55), construction_temp=True).reason == "construction_weak"
  assert d(prop(mph=45, conf=0.99, reads=1, construction=True), md(limit=55), construction_temp=True).reason == "construction_weak"


# ---- regular signs unchanged by the context flags
def test_regular_sign_follows_tiers_exactly():
  assert d(prop(conf=0.96), None).tier == 1
  assert d(prop(conf=0.90), md(osm=55)).tier == 2
  assert d(prop(conf=0.90), md(osm=70)).action == T.MANUAL


def test_window_inclusive_five_passes_ten_fails():
  # Justin Dec 9 2026: limits change in 5 mph steps; a 5 mph difference passes, 10 does not.
  for sign, lim in ((50, 55), (55, 50), (30, 35), (65, 60)):
    r = d(prop(mph=sign, conf=0.90), md(osm=lim))
    assert (r.action, r.tier) == (T.CONFIRM, 2), (sign, lim)
    r = d(prop(mph=sign, conf=0.90), md(tesla=lim))
    assert (r.action, r.tier) == (T.CONFIRM, 2), (sign, lim)
  for sign, lim in ((50, 60), (60, 50), (25, 35), (55, 65)):
    assert d(prop(mph=sign, conf=0.90), md(osm=lim)).action == T.MANUAL, (sign, lim)
    assert d(prop(mph=sign, conf=0.90), md(tesla=lim)).action == T.MANUAL, (sign, lim)
    assert d(prop(mph=sign, conf=0.90), md(osm=lim, tesla=lim)).reason == "map_disagrees"
