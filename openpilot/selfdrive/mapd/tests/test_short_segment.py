"""Speed zones shorter than 100 yd are written out, whatever the jump (Justin, Dec 30 2026)."""
import json

import pytest

from openpilot.selfdrive.mapd.short_segment import SHORT_SEG_M, ShortSegmentHold, filter_next, limit_profile
from openpilot.selfdrive.mapd.speed_overrides import MPH_TO_MS, SpeedOverrides
from openpilot.selfdrive.mapd.tests.test_speed_override_sections import mk_db, pt, way_at

EB = 90.0


def mph(ms):
  return round(ms / MPH_TO_MS)


def road(tmp_path, secs):
  """secs: [(x0, x1, mph)] -> one way per section, alternating digitizing direction."""
  return mk_db(tmp_path, [(x0, x1, m, i % 2 == 1) for i, (x0, x1, m) in enumerate(secs)])


def drive(db, x0, x1, entries=(), step=5.0, src=None):
  """Published mph at each x driving east with the OSM / section value as the raw current limit."""
  h, out = ShortSegmentHold(), []
  o = list(entries)
  x = x0
  while x <= x1:
    w = way_at(db, x)
    lat, lon = pt(x)
    prof, walked = limit_profile(o, db, w["way_id"], w["coords"], lat, lon, EB)
    raw = prof[0][1] if prof else w["maxspeed_ms"]
    out.append((x, mph(raw), mph(h.update(raw, src, x, prof, walked))))
    x += step
  return out


def published(trace, x):
  return min(trace, key=lambda r: abs(r[0] - x))[2]


def test_60_m_big_sliver_is_written_out_both_ends(tmp_path):
  db = road(tmp_path, [(0, 500, 30), (500, 560, 60), (560, 1500, 30)])   # DeGraff / Clarkfield shape
  tr = drive(db, 300, 900)
  assert all(p == 30 for _x, _r, p in tr)
  assert any(r == 60 for _x, r, _p in tr)        # the raw value really jumped


def test_big_drop_sliver_with_geometry_is_written_out(tmp_path):
  db = road(tmp_path, [(0, 500, 55), (500, 560, 35), (560, 1500, 55)])
  assert all(p == 55 for _x, _r, p in drive(db, 300, 900))


def test_big_sliver_into_a_new_long_limit_holds_then_takes_it(tmp_path):
  # map 30, a 60 for 60 m, then the road's real 50
  db = road(tmp_path, [(0, 500, 30), (500, 560, 60), (560, 1500, 50)])
  tr = drive(db, 300, 900)
  assert published(tr, 530) == 30 and published(tr, 600) == 50


def test_100_yard_segment_applies(tmp_path):
  db = road(tmp_path, [(0, 500, 30), (500, 500 + SHORT_SEG_M + 15, 60), (500 + SHORT_SEG_M + 15, 1500, 30)])
  assert published(drive(db, 300, 900), 510) == 60


@pytest.mark.parametrize("other", [35, 50, 30])   # small jumps too: any zone under 100 yd is ignored
def test_small_jump_sliver_is_written_out(tmp_path, other):
  db = road(tmp_path, [(0, 500, 45), (500, 560, other), (560, 1500, 45)])
  assert published(drive(db, 300, 900), 530) == 45


def test_small_sliver_goes_straight_to_the_next_real_zone(tmp_path):
  # 55, a 60 for ~40 m, then the real 40 (County Road 41, Dec 30 15:55)
  db = road(tmp_path, [(0, 500, 55), (500, 540, 60), (540, 1500, 40)])
  tr = drive(db, 300, 900)
  assert published(tr, 520) == 55 and published(tr, 560) == 40


def test_consecutive_short_zones_do_not_hide_a_lower_real_zone(tmp_path):
  db = road(tmp_path, [(0, 500, 55), (500, 530, 50), (530, 560, 45), (560, 1500, 35)])
  tr = drive(db, 300, 900)
  assert published(tr, 515) == 55 and published(tr, 545) == 55 and published(tr, 580) == 35


def test_16_mph_sliver_is_written_out(tmp_path):
  db = road(tmp_path, [(0, 500, 45), (500, 560, 29), (560, 1500, 45)])
  assert published(drive(db, 300, 900), 530) == 45


def test_sign_section_counts_as_geometry(tmp_path):
  # map 30 / 55 at A=500; a confirmed 30 section from the sign at B=560 eastbound: 55 lasts 60 m
  db = road(tmp_path, [(0, 500, 30), (500, 1500, 55)])
  o = SpeedOverrides(str(tmp_path / "o.json"))
  w = way_at(db, 560)
  lat, lon = pt(560)
  assert o.consume(json.dumps({"mph": 30, "seq": 1.0, "way_id": w["way_id"], "heading": EB, "lat": lat, "lon": lon}),
                   None, EB, 1.0, way_coords=db.way_coords, db=db) is not None
  tr = drive(db, 300, 900, entries=o.entries, src="sign")
  assert all(p == 30 for _x, _r, p in tr)


def _prof(db, x):
  w = way_at(db, x)
  lat, lon = pt(x)
  return limit_profile([], db, w["way_id"], w["coords"], lat, lon, EB)


def test_lookahead_skips_the_sliver(tmp_path):
  db = road(tmp_path, [(0, 500, 30), (500, 560, 60), (560, 1500, 30)])
  prof, walked = _prof(db, 300)
  assert filter_next(30 * MPH_TO_MS, (60 * MPH_TO_MS, 190.0), prof, walked) is None


def test_lookahead_jumps_to_the_change_after_the_sliver(tmp_path):
  db = road(tmp_path, [(0, 500, 30), (500, 560, 60), (560, 1500, 40)])
  prof, walked = _prof(db, 300)
  ms, dist = filter_next(30 * MPH_TO_MS, (60 * MPH_TO_MS, 190.0), prof, walked)
  assert mph(ms) == 40 and abs(dist - 250.0) <= 6.0   # lead (-10 m) kept


def test_lookahead_small_jump_sliver_is_written_out(tmp_path):
  db = road(tmp_path, [(0, 500, 45), (500, 560, 35), (560, 1500, 45)])
  prof, walked = _prof(db, 300)
  assert filter_next(45 * MPH_TO_MS, (35 * MPH_TO_MS, 190.0), prof, walked) is None


def test_lookahead_long_segment_untouched(tmp_path):
  db = road(tmp_path, [(0, 500, 30), (500, 700, 60), (700, 1500, 30)])
  prof, walked = _prof(db, 300)
  nxt = (60 * MPH_TO_MS, 190.0)
  assert filter_next(30 * MPH_TO_MS, nxt, prof, walked) == nxt


def test_lookahead_publishes_the_lower_zone_after_a_short_one(tmp_path):
  # 55, short 60, then real 40: lookahead should show 40, not 60 and not nothing
  db = road(tmp_path, [(0, 500, 55), (500, 540, 60), (540, 1500, 40)])
  prof, walked = _prof(db, 300)
  ms, dist = filter_next(55 * MPH_TO_MS, (60 * MPH_TO_MS, 190.0), prof, walked)
  assert mph(ms) == 40 and abs(dist - 230.0) <= 8.0


def test_lookahead_consecutive_short_zones_show_the_real_lower_zone(tmp_path):
  db = road(tmp_path, [(0, 500, 55), (500, 530, 50), (530, 560, 45), (560, 1500, 35)])
  prof, walked = _prof(db, 300)
  ms, dist = filter_next(55 * MPH_TO_MS, (50 * MPH_TO_MS, 190.0), prof, walked)
  assert mph(ms) == 35 and abs(dist - 250.0) <= 8.0


def test_lookahead_without_matching_geometry_is_untouched():
  nxt = (60 * MPH_TO_MS, 120.0)
  assert filter_next(30 * MPH_TO_MS, nxt, [], 0.0) == nxt
  prof = [(0.0, 30 * MPH_TO_MS), (300.0, 60 * MPH_TO_MS), (330.0, 30 * MPH_TO_MS)]
  assert filter_next(30 * MPH_TO_MS, nxt, prof, 600.0) == nxt   # different distance: not this change


# --- live Tesla (no geometry) ---

def run(h, seq, src="tesla"):
  return [mph(h.update(m * MPH_TO_MS, src, x)) for x, m in seq]


def test_tesla_short_big_rise_never_published():
  h = ShortSegmentHold()
  seq = [(x, 30) for x in range(0, 100, 10)] + [(x, 60) for x in range(100, 160, 10)] + [(x, 30) for x in range(160, 300, 10)]
  assert set(run(h, seq)) == {30}


def test_tesla_long_big_rise_published_after_100_yd():
  h = ShortSegmentHold()
  seq = [(0, 30)] + [(x, 60) for x in range(100, 400, 10)]
  out = run(h, seq)
  first = seq[out.index(60)][0]
  assert 100 + SHORT_SEG_M <= first <= 100 + SHORT_SEG_M + 10


def test_tesla_big_drop_is_immediate_and_a_sliver_drop_ends_at_once():
  h = ShortSegmentHold()
  seq = [(0, 55), (100, 30), (110, 30), (150, 55), (160, 55)]
  assert run(h, seq) == [55, 30, 30, 55, 55]      # never delayed down; restored without the rise hold


def test_tesla_big_rise_after_a_long_drop_is_held():
  h = ShortSegmentHold()
  seq = [(0, 55), (100, 30), (300, 55), (350, 55), (400, 55)]
  assert run(h, seq) == [55, 30, 30, 30, 55]


def test_tesla_small_changes_are_immediate_without_geometry():
  h = ShortSegmentHold()
  assert run(h, [(0, 45), (10, 55), (20, 40)]) == [45, 55, 40]


def test_tesla_small_change_uses_geometry_when_the_profile_agrees():
  h = ShortSegmentHold()
  m_ = MPH_TO_MS
  out = []
  seq = [(x, 55) for x in range(0, 100, 10)] + [(x, 60) for x in range(100, 140, 10)] + [(x, 40) for x in range(140, 260, 10)]
  for x, m in seq:
    if m == 60:
      prof = [(0.0, 60 * m_), (140 - x, 40 * m_)]
    elif m == 55:
      prof = [(0.0, 55 * m_), (100 - x, 60 * m_), (140 - x, 40 * m_)]
    else:
      prof = [(0.0, 40 * m_)]
    out.append(mph(h.update(m * m_, "tesla", x, prof, 400.0)))
  assert 60 not in out
  assert out[-1] == 40


def test_road_change_reset_on_a_short_zone_takes_the_next_real_zone(tmp_path):
  # Turn onto a road whose saved 45 lasts ~50 m, then the real 65 (County Road 41, Dec 30 15:54).
  db = road(tmp_path, [(0, 500, 70), (500, 550, 45), (550, 1500, 65)])
  h = ShortSegmentHold()
  out = []
  x = 300.0
  while x <= 700:
    w = way_at(db, x)
    lat, lon = pt(x)
    prof, walked = limit_profile([], db, w["way_id"], w["coords"], lat, lon, EB)
    raw = prof[0][1]
    if abs(x - 505.0) < 0.1:
      h.reset()   # road-change reset on the new road: the previous road's 70 is not carried over
    out.append((x, mph(h.update(raw, "sign", x, prof, walked))))
    x += 5.0
  # The next real zone (65) is higher than the short 45, so the raw 45 is kept until the 65 starts.
  assert min(out, key=lambda r: abs(r[0] - 520))[1] == 45
  assert min(out, key=lambda r: abs(r[0] - 600))[1] == 65



def test_lookahead_scans_past_a_real_zone_equal_to_the_held_limit():
  # held 55, short 60 sliver, real 55 again, then the real 40
  m_ = MPH_TO_MS
  prof = [(0.0, 55 * m_), (200.0, 60 * m_), (230.0, 55 * m_), (380.0, 40 * m_)]
  ms, dist = filter_next(55 * m_, (60 * m_, 190.0), prof, 400.0)
  assert mph(ms) == 40 and abs(dist - 370.0) <= 1.0


def test_lookahead_scans_past_the_held_limit_while_inside_the_sliver():
  # inside the short 60 (held 55), 55 comes back, then the real 40
  m_ = MPH_TO_MS
  prof = [(0.0, 60 * m_), (15.0, 55 * m_), (165.0, 40 * m_)]
  ms, dist = filter_next(55 * m_, (55 * m_, 10.0), prof, 400.0)
  assert mph(ms) == 40 and abs(dist - 160.0) <= 1.0


def test_truncated_profile_is_not_a_short_zone():
  # 40 held, raw changes to 45, but the road ahead is not visible (no change seen, short walk)
  m_ = MPH_TO_MS
  h = ShortSegmentHold()
  assert mph(h.update(40 * m_, "sign", 0.0, [(0.0, 40 * m_), (300.0, 45 * m_)], 400.0)) == 40
  assert mph(h.update(45 * m_, "sign", 500.0, [(0.0, 45 * m_)], 28.0)) == 45


def test_road_change_short_zone_before_a_higher_real_zone_uses_raw():
  m_ = MPH_TO_MS
  h = ShortSegmentHold()
  h.update(70 * m_, "sign", 0.0, [(0.0, 70 * m_)], 400.0)
  h.reset()
  # short saved 45, then the real 65: not lower than raw, so publish the raw 45
  assert mph(h.update(45 * m_, "sign", 500.0, [(0.0, 45 * m_), (45.0, 65 * m_)], 400.0)) == 45


def test_road_change_short_zone_before_a_lower_real_zone_takes_it_early():
  m_ = MPH_TO_MS
  h = ShortSegmentHold()
  h.update(70 * m_, "sign", 0.0, [(0.0, 70 * m_)], 400.0)
  h.reset()
  # short 60, then the real 40: lower than raw, so slow early
  assert mph(h.update(60 * m_, "sign", 500.0, [(0.0, 60 * m_), (40.0, 40 * m_)], 400.0)) == 40
