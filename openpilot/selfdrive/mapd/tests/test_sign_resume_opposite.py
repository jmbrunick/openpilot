"""Opposite-direction resume (Dec 29 2026).

Driving 65, a confirmed 55 sign: 55 ahead in both directions. Traffic going the other way,
once past that sign, gets 65 on the stretch the car just drove."""
import json

from openpilot.selfdrive.mapd.speed_overrides import SpeedOverrides
from openpilot.selfdrive.mapd.tests.test_speed_override_sections import limit, mk_db, pt, short_ways, way_at

EB, WB = 90.0, 270.0
# OSM: 65 to x=2000, 55 from 2000 on. Posted 55 sign at x=2000.
ROAD = short_ways([(0, 2000, 65), (2000, 6000, 55)])


def confirm(o, db, x, mph, heading, seq, sign_x=None, **extra):
  w = way_at(db, x)
  lat, lon = pt(x)
  conf = {"mph": mph, "seq": float(seq), "way_id": w["way_id"], "heading": heading, "lat": lat, "lon": lon, **extra}
  if sign_x is not None:
    conf["sign_lat"], conf["sign_lon"] = pt(sign_x)
  return o.consume(json.dumps(conf), None, heading, float(seq), way_coords=db.way_coords, db=db)


def resumes(o):
  return [e for e in o.entries if e.get("source") == "resume"]


def test_65_to_55_both_ways(tmp_path):
  db = mk_db(tmp_path, ROAD)
  o = SpeedOverrides(str(tmp_path / "o.json"))
  e = confirm(o, db, 1970, 55, EB, 1, sign_x=2000)
  assert e["source"] == "sign_yes"
  rs = resumes(o)
  assert len(rs) == 1 and rs[0]["mph"] == 65 and rs[0]["both"] is False and rs[0]["prior_source"] == "osm"
  for x in (2100, 3000, 4500):
    assert limit(o, db, x, EB) == 55 and limit(o, db, x, WB) == 55   # ahead of the sign: 55 both ways
  for x in (1990, 1500, 800, 100):
    assert limit(o, db, x, WB) == 65    # other direction, past the sign: the prior 65
    assert limit(o, db, x, EB) == 65    # travel direction before the sign unchanged
  # Survives reload
  o2 = SpeedOverrides(str(tmp_path / "o.json"))
  assert limit(o2, db, 1500, WB) == 65 and len(resumes(o2)) == 1


def test_westbound_sign_resumes_eastbound(tmp_path):
  db = mk_db(tmp_path, short_ways([(0, 3000, 55), (3000, 6000, 65)]))
  o = SpeedOverrides(str(tmp_path / "o.json"))
  confirm(o, db, 3030, 55, WB, 1, sign_x=3000)    # westbound, 65 -> 55 sign at x=3000
  assert limit(o, db, 2900, WB) == 55 and limit(o, db, 2900, EB) == 55
  assert limit(o, db, 3100, EB) == 65             # eastbound past the sign: back to 65
  assert limit(o, db, 4500, EB) == 65


def test_later_confirmed_sign_overrides_resume(tmp_path):
  db = mk_db(tmp_path, ROAD)
  o = SpeedOverrides(str(tmp_path / "o.json"))
  confirm(o, db, 1970, 55, EB, 1, sign_x=2000)
  assert limit(o, db, 1000, WB) == 65
  confirm(o, db, 1530, 45, WB, 2, sign_x=1500)    # westbound 45 sign at x=1500, applies westward
  assert limit(o, db, 1000, WB) == 45
  assert limit(o, db, 1000, EB) == 45             # confirmed signs still apply both ways
  assert limit(o, db, 1800, WB) == 65             # behind that sign the resume still holds


def test_later_stalk_override_overrides_resume(tmp_path):
  db = mk_db(tmp_path, ROAD)
  o = SpeedOverrides(str(tmp_path / "o.json"))
  confirm(o, db, 1970, 55, EB, 1, sign_x=2000)
  confirm(o, db, 1800, 50, WB, 2, manual=True, forward_only=True)   # westbound stalk override
  assert limit(o, db, 1500, WB) == 50


def test_no_resume_when_prior_equals_sign(tmp_path):
  db = mk_db(tmp_path, short_ways([(0, 6000, 55)]))
  o = SpeedOverrides(str(tmp_path / "o.json"))
  confirm(o, db, 2000, 55, EB, 1)
  assert resumes(o) == []


def test_no_resume_from_state_default_estimate(tmp_path):
  db = mk_db(tmp_path, ROAD)
  db._con.execute("UPDATE ways SET estimated = 1 WHERE maxspeed_ms * 2.23694 > 60")
  db._con.commit()
  o = SpeedOverrides(str(tmp_path / "o.json"))
  confirm(o, db, 1970, 55, EB, 1, sign_x=2000)
  assert resumes(o) == []


def test_no_resume_from_temp_limit(tmp_path):
  # A Temp limit is never stored, so the prior comes from the posted map (65), not a temp value.
  db = mk_db(tmp_path, ROAD)
  o = SpeedOverrides(str(tmp_path / "o.json"))
  confirm(o, db, 1970, 55, EB, 1, sign_x=2000)
  assert [r["mph"] for r in resumes(o)] == [65]


def test_manual_popup_does_not_create_resume(tmp_path):
  db = mk_db(tmp_path, ROAD)
  o = SpeedOverrides(str(tmp_path / "o.json"))
  confirm(o, db, 2500, 50, EB, 1, manual=True)
  assert resumes(o) == []


def test_never_extends_past_prior_limit_change(tmp_path):
  # 45 until x=1000, 65 until x=2000, 55 after. Eastbound confirmed 55 at 2000: resume 65 only back to 1000.
  db = mk_db(tmp_path, short_ways([(0, 1000, 45), (1000, 2000, 65), (2000, 6000, 55)]))
  o = SpeedOverrides(str(tmp_path / "o.json"))
  confirm(o, db, 1970, 55, EB, 1, sign_x=2000)
  assert limit(o, db, 1500, WB) == 65
  assert limit(o, db, 900, WB) == 45 and limit(o, db, 500, WB) == 45
  r = resumes(o)[0]
  assert max(max(sp[3], sp[4]) for sp in r["chain"]) < 1100


def test_prior_confirmed_sign_is_the_prior_limit(tmp_path):
  db = mk_db(tmp_path, short_ways([(0, 6000, 60)]))
  o = SpeedOverrides(str(tmp_path / "o.json"))
  confirm(o, db, 500, 65, EB, 1)                  # confirmed 65 from x=500 on
  confirm(o, db, 3000, 55, EB, 2)                 # confirmed 55 at x=3000
  rs = [r for r in resumes(o) if r["resume_of"] == 55]
  assert len(rs) == 1 and rs[0]["mph"] == 65 and rs[0]["prior_source"] == "override"
  assert limit(o, db, 2000, WB) == 65
  assert limit(o, db, 400, WB) == 60              # not past the earlier confirmed sign
  assert limit(o, db, 3500, WB) == 55


def test_short_resume_with_big_jump_is_not_saved(tmp_path):
  # Prior 65 stretch behind the sign is only ~60 m before the map drops to 40.
  db = mk_db(tmp_path, [(0, 940, 40, False), (940, 1000, 65, False), (1000, 3000, 45, True)])
  o = SpeedOverrides(str(tmp_path / "o.json"))
  confirm(o, db, 1000, 45, EB, 1)
  assert resumes(o) == []
