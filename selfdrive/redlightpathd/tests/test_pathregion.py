"""Path region and head picking: synthetic straight and curved paths, zero calibration.

Zero roll / pitch / yaw: camera 1.22 m above the road, looking straight down it,
3X road camera 1928x1208, f = 2648 px. A head 5.3 m above the road at distance
d and lateral y (+ right) lands at u = 964 + 2648 y / d, v = 604 + 2648 (1.22 - 5.3) / d.
"""
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.selfdrive.redlightpathd import pathregion as pr

CAM = pr.camera_for_width(1928)
VIEW = pr.view_from_calib(0.0, 0.0, 0.0)
CAM_H = 1.22


def straight_path(lat=0.0):
  x = np.linspace(0.0, 192.0, 33)
  return pr.path_from_lists(x, np.full(33, lat), np.full(33, CAM_H), CAM_H)


def curved_path(k=0.002):
  x = np.linspace(0.0, 192.0, 33)
  return pr.path_from_lists(x, k * x * x, np.full(33, CAM_H), CAM_H)


def lamp_at(d, y, h=5.3, size=None, **kw):
  u = CAM.cx + CAM.focal * y / d
  v = CAM.cy + CAM.focal * (CAM_H - h) / d
  size = pr.CAMERAS[1928][1] * pr.LENS_M / d if size is None else size
  base = dict(color="red", x=u, y=v, w=size, h=size, px=40, core=10, chroma=90.0, peak=230)
  base.update(kw)
  return SimpleNamespace(size=size, **base)


def test_camera_for_width():
  assert CAM.width == 1928 and CAM.height == 1208 and CAM.focal == 2648.0
  assert pr.camera_for_width(1344).focal == pytest.approx(1141.5)
  assert pr.camera_for_width(0) is None
  assert pr.camera_for_width(100000) is None


def test_path_from_lists_rejects_bad_input():
  x = np.linspace(0, 100, 33)
  assert pr.path_from_lists(x, np.zeros(33), np.full(33, 1.2)) is not None
  assert pr.path_from_lists([0, 1], [0, 0], [1, 1]) is None                     # too short
  assert pr.path_from_lists(x[::-1], np.zeros(33), np.full(33, 1.2)) is None    # not increasing
  assert pr.path_from_lists(np.linspace(0, 8, 33), np.zeros(33), None) is None  # does not reach the region
  bad = x.copy()
  bad[5] = np.nan
  assert pr.path_from_lists(bad, np.zeros(33), None) is not None                # NaN points dropped, rest usable
  assert pr.path_from_lists(x, np.zeros(10), None) is None                      # ragged
  assert pr.path_from_lists("abc", "abc", None) is None


def test_missing_z_falls_back_to_camera_height():
  p = pr.path_from_lists(np.linspace(0, 100, 33), np.zeros(33), None, 1.3)
  assert p.z[0] == pytest.approx(1.3)
  p = pr.path_from_lists(np.linspace(0, 100, 33), np.zeros(33), np.zeros(33), 1.3)
  assert p.z[5] == pytest.approx(1.3)


def test_projection_round_trip_dead_ahead():
  hit = pr.locate_lamp(lamp_at(50.0, 0.0), straight_path(), CAM, VIEW)
  assert hit is not None
  assert hit.dist_m == pytest.approx(50.0, abs=0.5)
  assert hit.lateral_m == pytest.approx(0.0, abs=0.05)
  assert hit.path_m == hit.dist_m
  assert pr.in_path(hit)
  assert hit.size_ratio == pytest.approx(1.0, abs=0.05)


def test_head_height_spread_keeps_dead_ahead_head_in_path():
  # Real heads hang 4.3 to 6.9 m up; a lens 8 in wide reads far.
  for h in (4.3, 5.3, 6.9):
    for d in (30.0, 60.0, 100.0):
      assert pr.in_path(pr.locate_lamp(lamp_at(d, 0.0, h=h), straight_path(), CAM, VIEW)), (h, d)


def test_adjacent_lane_head_is_not_in_path():
  for lat in (3.5, -3.5, 7.0):
    for d in (25.0, 50.0, 90.0):
      hit = pr.locate_lamp(lamp_at(d, lat), straight_path(), CAM, VIEW)
      assert hit is not None and not pr.in_path(hit), (lat, d)


def test_head_over_our_lane_off_centre_still_in_path():
  # Path 0.8 m right of the camera axis (camera not centred in the lane).
  assert pr.in_path(pr.locate_lamp(lamp_at(50.0, 0.8), straight_path(0.8), CAM, VIEW))
  # Mast arm head 1.2 m off the path centre.
  assert pr.in_path(pr.locate_lamp(lamp_at(50.0, 1.2), straight_path(), CAM, VIEW))


def test_curved_path_follows_the_path_not_the_camera_axis():
  path = curved_path()               # 5 m to the right at 50 m
  right = pr.locate_lamp(lamp_at(50.0, 5.0), path, CAM, VIEW)
  ahead = pr.locate_lamp(lamp_at(50.0, 0.0), path, CAM, VIEW)
  assert pr.in_path(right)
  assert not pr.in_path(ahead)


def test_lamp_below_horizon_or_out_of_range_is_ignored():
  assert pr.locate_lamp(lamp_at(50.0, 0.0, h=0.6), straight_path(), CAM, VIEW) is None   # a tail light
  assert pr.locate_lamp(lamp_at(7.0, 0.0), straight_path(), CAM, VIEW) is None           # too close
  short = pr.path_from_lists(np.linspace(0, 60, 33), np.zeros(33), np.full(33, CAM_H), CAM_H)
  assert pr.locate_lamp(lamp_at(120.0, 0.0), short, CAM, VIEW) is None                   # beyond the path


def test_pick_head_prefers_our_lane_over_a_nearer_turn_lane_head():
  ours = lamp_at(80.0, 0.3)
  left_turn = lamp_at(40.0, -3.5)
  right = lamp_at(45.0, 3.5)
  pick, n = pr.pick_head([left_turn, right, ours], straight_path(), CAM, VIEW)
  assert n == 1 and pick.lamp is ours


def test_pick_head_closest_to_path_centre_then_nearest():
  a = lamp_at(60.0, 0.9)
  b = lamp_at(70.0, 0.2)
  pick, n = pr.pick_head([a, b], straight_path(), CAM, VIEW)
  assert n == 2 and pick.lamp is b
  c = lamp_at(40.0, 0.0)
  d = lamp_at(90.0, 0.0)
  pick, n = pr.pick_head([d, c], straight_path(), CAM, VIEW)
  assert n == 2 and pick.lamp is c


def test_pick_head_none_when_nothing_in_region():
  pick, n = pr.pick_head([lamp_at(50.0, 3.6), lamp_at(50.0, -3.6)], straight_path(), CAM, VIEW)
  assert pick is None and n == 0
  assert pr.pick_head([], straight_path(), CAM, VIEW) == (None, 0)


def test_size_ratio_flags_an_inconsistent_lamp():
  # A big bright blob at the height of a head 80 m away: size says 20 m.
  big = lamp_at(80.0, 0.0, size=pr.CAMERAS[1928][1] * pr.LENS_M / 20.0)
  hit = pr.locate_lamp(big, straight_path(), CAM, VIEW)
  assert hit.size_ratio > pr.SIZE_RATIO_OK[1]
  good = pr.locate_lamp(lamp_at(80.0, 0.0), straight_path(), CAM, VIEW)
  assert pr.confidence(hit, 3) < pr.confidence(good, 3)


def test_confidence_grows_with_streak_and_stays_in_range():
  hit = pr.locate_lamp(lamp_at(60.0, 0.0), straight_path(), CAM, VIEW)
  c = [pr.confidence(hit, n) for n in (1, 2, 3, 9)]
  assert c[0] < c[1] < c[2] == c[3]
  assert all(0.0 <= v <= 1.0 for v in c)
  edge = pr.locate_lamp(lamp_at(60.0, 1.8), straight_path(), CAM, VIEW)
  assert pr.confidence(edge, 3) < c[2]


def test_region_boxes_follow_the_path_and_shrink_with_distance():
  boxes = pr.path_region_boxes(straight_path(), CAM, VIEW)
  assert boxes[0][0] == pr.MIN_DIST_M and boxes[-1][0] <= pr.MAX_DIST_M
  assert all(abs(b[1] - CAM.cx) < 1e-6 for b in boxes)           # dead ahead on a straight path
  widths = [b[3] for b in boxes]
  assert widths == sorted(widths, reverse=True)
  # Heads sit above the horizon (row 604 with zero pitch).
  assert all(b[2] < CAM.cy for b in boxes)
  cols = pr.region_columns(boxes)
  assert cols is not None
  lo, hi = cols
  assert lo < CAM.cx < hi
  assert pr.region_columns([]) is None


def test_region_box_contains_the_projected_in_path_lamp():
  path = curved_path()
  boxes = pr.path_region_boxes(path, CAM, VIEW, step_m=1.0)
  lamp = lamp_at(50.0, 5.0)
  assert any(abs(lamp.x - b[1]) <= b[3] and abs(lamp.y - b[2]) <= b[4] for b in boxes)
  off = lamp_at(50.0, 0.0)
  assert not any(abs(off.x - b[1]) <= b[3] and abs(off.y - b[2]) <= b[4] and abs(b[0] - 50.0) < 6 for b in boxes)


def test_pitched_camera_still_finds_the_head():
  # Camera pitched 4 degrees down: heads move up in the frame; the calibration undoes it.
  view = pr.view_from_calib(0.0, 0.07, 0.0)
  path = straight_path()
  # Project the true point with the same view and check it is recovered.
  d, h = 60.0, 5.3
  got = pr.project(CAM, view, (d, 0.0, CAM_H - h))
  lamp = SimpleNamespace(color="red", x=got[0], y=got[1], w=16, h=16, size=16.0, px=40, core=5, chroma=90.0, peak=220)
  hit = pr.locate_lamp(lamp, path, CAM, view)
  assert hit.dist_m == pytest.approx(d, rel=0.02)
  assert abs(hit.lateral_m) < 0.1
