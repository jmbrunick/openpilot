"""Lookahead follows the current-limit priority, and Tesla dropouts hold 10 s (Dec 29 2026)."""
from openpilot.selfdrive.mapd.speed_overrides import MPH_TO_MS, SpeedOverrides, effective_next
from openpilot.selfdrive.mapd.tesla_limit import (
  PRIMARY_HOLD_S, ROAD_CHANGE_HOLD_S, TeslaLimitFusion, TeslaPrimary, next_for_priority,
)
from openpilot.selfdrive.mapd.tests.test_speed_override_sections import mk_db, pt, short_ways, way_at, yes
from openpilot.selfdrive.mapd.tests.test_tesla_learned import _learned_45
from openpilot.selfdrive.mapd.tests.test_tesla_primary import ROAD, feed

M = MPH_TO_MS


def origin_next(db, x, o=None, lt=None, osm_next=None):
  w = way_at(db, x)
  lat, lon = pt(x)
  entries = o.entries if o is not None else []
  sign = o.limit_ms(w["way_id"], 90.0, lat, lon, w["coords"]) if o is not None else None
  cur = sign if sign is not None else w["maxspeed_ms"]
  origin: list = []
  r = effective_next(entries, db, w["way_id"], w["coords"], lat, lon, 90.0, cur, sign is not None, osm_next,
                     learned=lt.limit_ms if lt is not None and lt.has_active() else None, origin=origin)
  return r, (origin[0] if origin else None), sign


def test_osm_only_next_is_tagged_osm(tmp_path):
  db = mk_db(tmp_path, short_ways([(0, 3000, 75)]))
  r, kind, _ = origin_next(db, 1000, osm_next=(65 * M, 400.0))
  assert r == (65 * M, 400.0) and kind == "osm"


def test_confirmed_section_ahead_is_tagged_sign(tmp_path):
  db = mk_db(tmp_path, short_ways([(0, 4000, 60)]))
  o = SpeedOverrides(str(tmp_path / "o.json"))
  yes(o, db, 2000, 50, 90.0, 1)
  r, kind, _ = origin_next(db, 1600, o=o, osm_next=None)
  assert r is not None and round(r[0] / M) == 50 and kind == "sign"


def test_learned_section_ahead_is_tagged_learned(tmp_path):
  db = mk_db(tmp_path, short_ways([(0, 4000, 55)]))
  lt = _learned_45(tmp_path, db)
  r, kind, _ = origin_next(db, 1000, lt=lt)
  assert r is not None and round(r[0] / M) == 45 and kind == "learned"


def test_section_end_back_to_osm_is_tagged_osm(tmp_path):
  db = mk_db(tmp_path, short_ways([(0, 1609, 25), (1609, 4000, 35)], step=100))
  o = SpeedOverrides(str(tmp_path / "o.json"))
  yes(o, db, 200, 30, 90.0, 1)
  r, kind, sign = origin_next(db, 1300, o=o, osm_next=(35 * M, 309.0))
  assert sign is not None and r is not None and round(r[0] / M) == 35 and kind == "osm"


def test_tesla_current_drops_lower_osm_next():
  # Dec 29 13:55: Tesla 75 published, OSM 65 ahead -> no lookahead, MAX stays 75
  assert next_for_priority((65 * M, 476.0), 75 * M, "tesla", "osm") is None
  assert next_for_priority((60 * M, 551.0), 75 * M, "tesla", None) is None
  assert next_for_priority((30 * M, 536.0), 60 * M, "tesla_learned", "osm") is None


def test_sign_current_drops_lower_osm_next():
  # Dec 29 14:55: confirmed 55, OSM 35 ahead, limit later became Tesla 40
  assert next_for_priority((35 * M, 555.0), 55 * M, "sign", "osm") is None


def test_confirmed_or_learned_ahead_kept_under_tesla():
  nxt = (50 * M, 300.0)
  assert next_for_priority(nxt, 75 * M, "tesla", "sign") == nxt
  assert next_for_priority(nxt, 75 * M, "tesla", "learned") == nxt
  assert next_for_priority(nxt, 60 * M, "sign", "sign") == nxt


def test_osm_source_keeps_osm_lookahead():
  nxt = (30 * M, 300.0)
  for src in ("osm", "osm_default", "osm_fallback"):
    assert next_for_priority(nxt, 45 * M, src, "osm") == nxt


def test_higher_osm_next_and_equal_next_unchanged_rules():
  # higher next never eases MAX (decrease-only), left as before
  nxt = (65 * M, 300.0)
  assert next_for_priority(nxt, 50 * M, "tesla", "osm") == nxt
  # equal to published is still dropped
  assert next_for_priority((45 * M, 300.0), 45 * M, "tesla", "osm") is None


def test_dropout_hold_is_10s_same_road_and_road_change():
  assert PRIMARY_HOLD_S == 10.0 and ROAD_CHANGE_HOLD_S == 10.0
  # Dec 29 14:18: Tesla blank ~10 s on the same road: held, no OSM flip
  f, p = TeslaLimitFusion(), TeslaPrimary()
  feed(f, p, 0.0, 4.0, 70)
  out = feed(f, p, 4.0, 13.5, 0, conf=0)
  assert all(m == 70 for _, m in out)
  out = feed(f, p, 13.5, 15.5, 0, conf=0)
  assert out[-1][1] == 0          # a long blank still falls back to OSM
  # Dec 29 14:53:56: blank Tesla while the match moves to an unnamed link
  f, p = TeslaLimitFusion(), TeslaPrimary()
  feed(f, p, 0.0, 4.0, 55)
  out = feed(f, p, 4.0, 12.0, 0, conf=0, road=("", "primary_link"))
  assert all(m == 55 for _, m in out)


def test_new_tesla_value_still_applies_after_debounce():
  f, p = TeslaLimitFusion(), TeslaPrimary()
  feed(f, p, 0.0, 4.0, 75)
  out = feed(f, p, 4.0, 8.0, 60)
  assert out[-1][1] == 60
