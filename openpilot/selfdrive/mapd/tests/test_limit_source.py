"""PR #391: speed limit source toggle, popup manual entry, > 20 mph Tesla-vs-OSM fallback."""
from openpilot.selfdrive.mapd.limit_source import (FALLBACK_DIFF_MPH, SOURCE_OSM_FALLBACK, choose_current,
                                                    manual_confirmed, parse_manual, step_mph)
from openpilot.selfdrive.mapd.speed_overrides import MANUAL_SOURCE, SpeedOverrides, parse_confirmed
from openpilot.selfdrive.mapd.tesla_limit import MPH_TO_MS
from openpilot.selfdrive.mapd.tests.test_speed_override_sections import limit, mk_db, pt, way_at

MPH = MPH_TO_MS
DEGRAFF = [(0, 500, 60, False), (500, 1000, 60, True), (1000, 1100, 30, True), (1100, 1600, 30, False)]
EB, WB = 90.0, 270.0


def mph(ms):
  return round(ms / MPH)


def test_default_order_unchanged():
  assert choose_current(None, 30, 55 * MPH, None, osm_tagged_mph=45)[1] == "tesla"
  assert choose_current(None, 0, 55 * MPH)[1] is None
  assert choose_current(None, 30, 55 * MPH, 35 * MPH, osm_tagged_mph=45)[1] == "tesla_learned"
  assert choose_current(40 * MPH, 30, 55 * MPH)[1:] == ("sign", False)


def test_prefer_osm_skips_tesla_and_learned_but_not_signs():
  ms, src, fb = choose_current(None, 30, 55 * MPH, 35 * MPH, prefer_osm=True, osm_tagged_mph=55)
  assert mph(ms) == 55 and src is None and not fb
  assert choose_current(40 * MPH, 30, 55 * MPH, prefer_osm=True)[1] == "sign"


def test_fallback_over_20_mph():
  # County Road 31 north of DeGraff: Tesla 30, OSM 55 -> OSM, flagged
  ms, src, fb = choose_current(None, 30, 55 * MPH, osm_tagged_mph=55)
  assert mph(ms) == 55 and src == SOURCE_OSM_FALLBACK and fb
  # exactly 20 is not over the threshold
  assert choose_current(None, 35, 55 * MPH, osm_tagged_mph=55)[1] == "tesla"
  assert FALLBACK_DIFF_MPH == 20
  # learned Tesla is checked the same way
  assert choose_current(None, 0, 55 * MPH, 30 * MPH, osm_tagged_mph=55)[1] == SOURCE_OSM_FALLBACK


def test_fallback_off_or_estimated_osm():
  assert choose_current(None, 30, 55 * MPH, fallback_on=False, osm_tagged_mph=55)[1] == "tesla"
  assert choose_current(None, 30, 55 * MPH, osm_tagged_mph=0)[1] == "tesla"   # estimated OSM: no fallback


def test_parse_manual_and_steps():
  assert parse_manual('{"mph": 55, "seq": 1}') == {"mph": 55, "seq": 1.0}
  assert parse_manual({"mph": 52, "seq": 1}) is None
  assert parse_manual({"mph": 90, "seq": 1}) is None
  assert parse_manual(None) is None
  assert step_mph(30, True) == 35 and step_mph(30, False) == 25
  assert step_mph(32, True) == 35 and step_mph(32, False) == 30
  assert step_mph(85, True) == 85 and step_mph(5, False) == 5


def test_manual_payload_needs_a_matched_way():
  assert manual_confirmed({"mph": 55, "seq": 1}, None, 1.0, 2.0, 90.0) is None
  assert manual_confirmed({"mph": 55, "seq": 1}, 7, None, None, 90.0) is None
  c = manual_confirmed({"mph": 55, "seq": 1}, 7, 1.0, 2.0, 90.0)
  assert c["manual"] and c["sign_lat"] == c["lat"] and c["way_id"] == 7
  assert parse_confirmed(c)["manual"] is True


def test_manual_row_covers_the_whole_map_stretch_both_directions(tmp_path):
  # Oct 27 2026: a manual Save covers the current map-limit stretch, behind the car too
  db = mk_db(tmp_path, DEGRAFF)
  o = SpeedOverrides(str(tmp_path / "o.json"))
  w = way_at(db, 1045)
  lat, lon = pt(1045)
  conf = manual_confirmed({"mph": 45, "seq": 5}, w["way_id"], lat, lon, WB)
  e = o.consume(conf, None, WB, 5.0, way_coords=db.way_coords, db=db)
  assert e is not None and e["source"] == MANUAL_SOURCE and e["sign_at"] == "manual_stretch" and "cut_m" not in e
  assert e["back_m"] > 500.0                # walked back to the 60 -> 30 change behind (x = 1600 end)
  for x in (1010, 1035, 1060, 1080, 1300, 1590):
    assert limit(o, db, x, WB) == 45, x      # ahead of and behind the car, up to each map change
    assert limit(o, db, x, EB) == 45, x
  assert limit(o, db, 900, WB) == 60        # past the next map limit change: untouched
  assert limit(o, db, 900, EB) == 60
  assert o.fix_starts(db) == []             # never moved at load
  gone = o.clear(w["way_id"], WB, *pt(1040), w["coords"])
  assert gone and limit(o, db, 1035, WB) == 30 and limit(o, db, 1300, WB) == 30


def test_manual_stretch_stops_at_the_change_behind(tmp_path):
  # 60 | 30 | 30 | 60: set at 1250 heading east, covers only the 30 stretch
  db = mk_db(tmp_path, [(0, 500, 60, False), (500, 1000, 30, True), (1000, 1500, 30, False), (1500, 2000, 60, False)])
  o = SpeedOverrides(str(tmp_path / "o.json"))
  w = way_at(db, 1250)
  e = o.consume(manual_confirmed({"mph": 40, "seq": 1}, w["way_id"], *pt(1250), EB), None, EB, 1.0,
                way_coords=db.way_coords, db=db)
  assert e is not None and e["sign_at"] == "manual_stretch"
  for x in (520, 900, 1250, 1480):
    assert limit(o, db, x, EB) == 40, x
  assert limit(o, db, 400, EB) == 60 and limit(o, db, 1600, EB) == 60


def test_sign_rows_still_never_behind_the_sign(tmp_path):
  from openpilot.selfdrive.mapd.tests.test_speed_override_sections import yes
  db = mk_db(tmp_path, DEGRAFF)
  o = SpeedOverrides(str(tmp_path / "o.json"))
  yes(o, db, 1300, 45, WB, 1)
  assert limit(o, db, 1290, WB) == 45 and limit(o, db, 1400, WB) == 30


def test_held_yes_beats_source_choice_and_fallback():
  from openpilot.selfdrive.mapd.limit_source import choose_current
  hold = 30 * 0.44704
  # held Yes wins over live Tesla, prefer-OSM and the >20 mph fallback
  assert choose_current(None, 55, 35 * 0.44704, None, hold_ms=hold)[:2] == (hold, "sign")
  assert choose_current(None, 55, 35 * 0.44704, None, prefer_osm=True, hold_ms=hold)[:2] == (hold, "sign")
  # town cap passes through: tagged OSM 35, Tesla 50 -> OSM
  ms, src, _ = choose_current(None, 50, 35 * 0.44704, None, fallback_on=False, osm_estimated=False)
  assert src is None and abs(ms - 35 * 0.44704) < 1e-6


def test_stalk_override_anchors_at_first_bump_and_is_forward_only(tmp_path):
  """Stalk save anchors at first-bump position (not 10 s later), creates a new region mid-stretch,
  never rewrites behind, and stops at the next map speed-limit region."""
  from openpilot.selfdrive.mapd.limit_source import request_manual
  from openpilot.selfdrive.mapd.speed_overrides import STALK_SOURCE

  # 55 mph from 0..2000, then 35 mph from 2000..3000
  db = mk_db(tmp_path, [(0, 1000, 55, False), (1000, 2000, 55, False), (2000, 3000, 35, False)])
  o = SpeedOverrides(str(tmp_path / "o.json"))

  class P:
    def __init__(self):
      self.d = {}
    def put(self, k, v):
      self.d[k] = v

  p = P()
  w_bump = way_at(db, 600)
  lat_bump, lon_bump = pt(600)
  assert request_manual(65, 1.0, p, anchor={"way_id": w_bump["way_id"], "lat": lat_bump, "lon": lon_bump, "heading": EB},
                        forward_only=True)
  # 10 s later the car is at x=1400 on a different way; manual_confirmed must still anchor at x=600
  w_later = way_at(db, 1400)
  conf = manual_confirmed(p.d["NAPSpeedLimitManual"], w_later["way_id"], *pt(1400), EB)
  e = o.consume(conf, None, EB, 1.0, way_coords=db.way_coords, db=db)
  assert e is not None and e["source"] == STALK_SOURCE and e["sign_at"] == "manual_forward" and e["both"] is False
  assert limit(o, db, 400, EB) == 55    # behind first bump: untouched
  assert limit(o, db, 580, EB) == 55    # just behind first bump: untouched
  assert limit(o, db, 620, EB) == 65    # new region starts at first bump
  assert limit(o, db, 1500, EB) == 65   # continues forward across way boundary
  assert limit(o, db, 2100, EB) == 35   # stops at next map limit region


def test_confirmed_sign_overrides_earlier_stalk_and_manual_stretch(tmp_path):
  """Driver hand-confirmed sign (sign_yes) beats earlier manual_stretch and downstream stalk saves
  in the same direction, while a later stalk adjustment after the sign overrides from its anchor forward."""
  from openpilot.selfdrive.mapd.tests.test_speed_override_sections import yes

  db = mk_db(tmp_path, [(0, 1000, 55, False), (1000, 2000, 55, False), (2000, 3000, 55, False)])
  o = SpeedOverrides(str(tmp_path / "o.json"))

  # 1) Earlier whole-stretch manual_stretch (65 mph) + downstream stalk save at x=1800 (70 mph)
  w0 = way_at(db, 500)
  o.consume(manual_confirmed({"mph": 65, "seq": 1.0}, w0["way_id"], *pt(500), EB),
            None, EB, 1.0, way_coords=db.way_coords, db=db)
  w1 = way_at(db, 1800)
  o.consume(manual_confirmed({"mph": 70, "seq": 2.0, "forward_only": True}, w1["way_id"], *pt(1800), EB),
            None, EB, 2.0, way_coords=db.way_coords, db=db)
  assert limit(o, db, 1100, EB) == 65
  assert limit(o, db, 1900, EB) == 70

  # 2) Driver confirms a 50 mph speed sign at x=1200 (heading EB)
  yes(o, db, 1200, 50, EB, 3)
  assert limit(o, db, 1150, EB) == 55   # manual_stretch cleared; approaching sign falls back to OSM
  assert limit(o, db, 1250, EB) == 50   # confirmed sign applies right past the sign
  assert limit(o, db, 1900, EB) == 50   # older downstream stalk at x=1800 was dropped; sign still wins
  assert limit(o, db, 2500, EB) == 50

  # 3) Later stalk adjustment at x=2000 (60 mph, EB) creates a new forward-only region from 2000 onward
  w2 = way_at(db, 2000)
  o.consume(manual_confirmed({"mph": 60, "seq": 4.0, "forward_only": True}, w2["way_id"], *pt(2000), EB),
            None, EB, 4.0, way_coords=db.way_coords, db=db)
  assert limit(o, db, 1500, EB) == 50   # earlier confirmed sign stays intact behind the new stalk anchor
  assert limit(o, db, 2100, EB) == 60   # new stalk override wins from x=2000 forward


def test_directionality_overrides_do_not_overwrite_opposite_direction(tmp_path):
  """Eastbound stalk or sign overrides do not overwrite westbound overrides (and vice versa)."""
  from openpilot.selfdrive.mapd.tests.test_speed_override_sections import yes

  db = mk_db(tmp_path, [(0, 1500, 55, False), (1500, 3000, 55, False)])
  o = SpeedOverrides(str(tmp_path / "o.json"))

  # Eastbound stalk override at x=500 -> 65 mph (EB only)
  w_eb = way_at(db, 500)
  o.consume(manual_confirmed({"mph": 65, "seq": 1.0, "forward_only": True}, w_eb["way_id"], *pt(500), EB),
            None, EB, 1.0, way_coords=db.way_coords, db=db)
  assert limit(o, db, 1000, EB) == 65
  assert limit(o, db, 1000, WB) == 55   # westbound untouched by eastbound stalk override

  # Westbound confirmed sign at x=2500 -> 45 mph (WB)
  yes(o, db, 2500, 45, WB, 2)
  assert limit(o, db, 1000, WB) == 45   # westbound sees its 45 mph sign
  assert limit(o, db, 1000, EB) == 65   # eastbound still sees its 65 mph stalk override (same-direction wins)

  # Eastbound confirmed sign at x=800 -> 50 mph (EB)
  yes(o, db, 800, 50, EB, 3)
  assert limit(o, db, 1000, EB) == 50   # eastbound updated to 50 mph
  assert limit(o, db, 1000, WB) == 45   # westbound 45 mph sign completely untouched
