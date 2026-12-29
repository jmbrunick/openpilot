"""Camera stop-sign finder: shape, place and confirmation, on synthetic half-res frames."""
import numpy as np
import pytest

from openpilot.selfdrive.nap_stopsign import detect as SS
from openpilot.selfdrive.nap_stopverify import pathregion as PR
from openpilot.selfdrive.nap_stopverify.verify import CameraVerifier

W, H = 1928, 1208
CAM = PR.camera_for_width(W)
VIEW = PR.view_from_calib(0.0, 0.0, 0.0)
RED = (85, 128 - 6, 128 + 58)
WHITE = (190, 128, 128)   # retro-reflective white by day; Y >= 200 reads as a lamp
SKY = (120, 150, 106)


def straight():
  xs = np.linspace(0.0, 120.0, 33)
  return PR.path_from_lists(xs, np.zeros_like(xs), np.full_like(xs, 1.22))


def blank():
  y = np.full((H // 2, W // 2), SKY[0], np.uint8)
  u = np.full((H // 2, W // 2), SKY[1], np.uint8)
  v = np.full((H // 2, W // 2), SKY[2], np.uint8)
  # Ground with a normal chroma spread (grass, cars, markings) so the frame needs no chroma gain.
  g = slice(H // 2 - 60, H // 2)
  u[g, ::2], u[g, 1::2] = 128 - 30, 128 + 30
  v[g, ::2], v[g, 1::2] = 128 + 30, 128 - 30
  return y, u, v


def paint(planes, m, color):
  for p, c in zip(planes, color, strict=True):
    p[m] = c


def sign_frame(kind="stop", d=30.0, lateral=4.0, height=2.3, planes=None):
  """A sign of SIGN_M at d metres, lateral (+ right of the path), centre height above the road."""
  planes = planes or blank()
  px = PR.project(CAM, VIEW, (d, lateral, 1.22 - height))
  assert px is not None
  cx, cy = px[0] / 2.0, px[1] / 2.0
  r = CAM.focal * SS.SIGN_M / d / 4.0   # half-res half side
  yy, xx = np.mgrid[0:H // 2, 0:W // 2]
  dx, dy = np.abs(xx - cx), np.abs(yy - cy)
  square = (dx <= r) & (dy <= r)
  if kind == "stop":
    face = square & (dx + dy <= r * (2.0 - 0.586))   # regular octagon: corners cut at 29 percent
    paint(planes, face, RED)
    letters = face & (dy <= 0.25 * r) & ((xx - cx + r) % (r / 2.5) < r / 7.0) & (dx <= 0.7 * r)
    paint(planes, letters, WHITE)
  elif kind == "no_entry":
    paint(planes, square, WHITE)
    circle = dx ** 2 + dy ** 2 <= (0.98 * r) ** 2
    paint(planes, circle, RED)
    paint(planes, circle & (dy <= 0.14 * r) & (dx <= 0.75 * r), WHITE)
  elif kind == "rect":
    paint(planes, (dx <= 1.3 * r) & (dy <= r), RED)
  elif kind == "yield":
    tri = (yy - (cy - r) >= 0) & (dx <= r * (1.0 - (yy - (cy - r)) / (2 * r)))
    paint(planes, tri, RED)
    paint(planes, tri & (dx <= 0.6 * r * (1.0 - (yy - (cy - r)) / (2 * r))) & (yy < cy + 0.4 * r), WHITE)
  elif kind == "ahead":   # W3-1 STOP AHEAD: a red octagon on a yellow diamond
    paint(planes, dx + dy <= 2.2 * r, (150, 128 - 60, 128 + 20))
    paint(planes, square & (dx + dy <= r * (2.0 - 0.586)), RED)
  elif kind == "glow":    # a red lamp's bloom at night: dim red halo, a few blown-out px
    paint(planes, (dx <= 1.8 * r) & (dy <= 1.8 * r), (25, 128, 128))
    paint(planes, square & (dx + dy <= r * (2.0 - 0.586)), (42, 128 - 4, 128 + 27))
    paint(planes, (dx <= 0.25 * r) & (dy <= 0.25 * r), (250, 128, 128))
  elif kind == "lamps":   # a pair of lit brake lamps on a car
    for off in (-0.9, 0.9):
      q = PR.project(CAM, VIEW, (d, lateral + off, 1.22 - height))
      paint(planes, (np.abs(xx - q[0] / 2) <= r * 0.25) & (np.abs(yy - q[1] / 2) <= r * 0.18), (235, 118, 200))
  return planes


def found(planes, path=None):
  y, u, v = planes
  return SS.find_stop_signs(y, u, v, CAM, VIEW, path or straight())


@pytest.mark.parametrize("d", [12.0, 25.0, 45.0, 70.0])
def test_stop_sign_on_the_right_is_found_with_its_distance(d):
  s = found(sign_frame("stop", d=d))
  assert len(s) == 1
  assert abs(s[0].dist_m - d) / d < 0.15
  assert 2.5 < s[0].lateral_m < 5.5 and 1.5 < s[0].height_m < 3.1


def test_in_path_sign_counts_left_side_sign_does_not():
  assert found(sign_frame("stop", lateral=0.5))
  assert not found(sign_frame("stop", lateral=-6.0))   # the cross road's sign across the street


def test_too_far_and_too_low_are_ignored():
  assert not found(sign_frame("stop", d=130.0))
  assert not found(sign_frame("stop", d=25.0, height=0.6))   # a red panel at bumper height


@pytest.mark.parametrize("kind", ["no_entry", "rect", "yield", "lamps", "ahead", "glow"])
def test_look_alikes_are_rejected(kind):
  assert not found(sign_frame(kind, d=25.0, height=2.3 if kind != "lamps" else 1.0))


def test_guard_reasons():
  planes = sign_frame("ahead", d=25.0)
  got = SS.find_stop_signs(planes[0], planes[1], planes[2], CAM, VIEW, straight(), debug=True)
  assert got and got[0].why == "yellow_surround"
  planes = sign_frame("glow", d=25.0)
  got = SS.find_stop_signs(planes[0], planes[1], planes[2], CAM, VIEW, straight(), debug=True)
  assert got and got[0].why in ("lamp_glow", "red_surround")


def test_night_look_alikes_by_feature():
  face = {"hole_top": 0.02, "hole_mid": 0.42, "hole_bot": 0.02, "red_y": 65.0, "red_v": 41.0, "red_y90": 96.0,
          "bright": 0.0, "ring_red": 0.0, "ring_yellow": 0.0, "ring_y": 64.0, "hole": 0.32, "ring_v": 2.0}
  assert SS.guard(face) == ""
  # A sunlit face may blow out its letters.
  assert SS.guard({**face, "bright": 0.05, "ring_y": 130.0, "red_v": 55.0}) == ""
  # Brake / tail lamps at dusk: blown-out core against a dim surround.
  assert SS.guard({**face, "bright": 0.05}) == "lamp_glow"
  # An unlit rail-crossing lamp head or brick: red-brown, little chroma for its luma.
  assert SS.guard({**face, "red_y": 72.0, "red_v": 27.0}) == "dull"
  # A red panel or truck: no light legend band across the middle.
  assert SS.guard({**face, "hole_mid": 0.05}) == "no_legend"
  # Light gaps above and below the middle too: a grille, a lit sign box, a lamp bar.
  assert SS.guard({**face, "hole_top": 0.3, "hole_bot": 0.25, "hole_mid": 0.6}) == "no_legend"


def test_red_car_filling_the_view_is_not_a_sign():
  planes = blank()
  planes[0][300:560, 200:760], planes[1][300:560, 200:760], planes[2][300:560, 200:760] = RED
  assert not found(planes)


def test_orange_is_not_red():
  y, u, v = blank()
  m = np.zeros_like(y, bool)
  m[200:240, 600:640] = True
  y[m], u[m], v[m] = 150, 128 - 45, 128 + 40
  assert not SS.red_mask(y, *SS.signed(u, v))[m].any()


def test_washed_out_frame_gets_its_chroma_back():
  y, u, v = blank()
  u[:], v[:] = 128 + ((u.astype(int) - 128) // 4), 128 + ((v.astype(int) - 128) // 4)
  planes = sign_frame("stop", d=25.0, planes=(y, u, v))
  # A dull red (V - 128 = 14, Y 70) as an overcast morning reads it.
  y2, u2, v2 = planes
  m = (v2.astype(int) - 128) > 40
  y2[m], u2[m], v2[m] = 70, 128 - 1, 128 + 14
  assert SS.chroma_gain(u2, v2) > 2.0
  assert found((y2, u2, v2))


def test_normal_frame_keeps_unit_gain():
  _y, u, v = blank()
  assert SS.chroma_gain(u, v) == 1.0


def test_tracker_confirms_after_three_of_four():
  t = SS.StopSignTracker()
  s = found(sign_frame("stop"))
  assert not t.update(s)[0]
  assert not t.update([])[0]
  assert not t.update(s)[0]
  ok, d, conf = t.update(s)
  assert ok and d > 0 and 0 < conf <= 1
  t.reset()
  assert not t.confirmed and not t.hist


def test_verifier_reports_a_camera_stop_sign():
  planes = sign_frame("stop", d=30.0)
  cv = CameraVerifier()
  # Alternating passes: stop signs are scanned on odd frames (1, 3, 5 -> 3 hits by step 6).
  outs = [cv.step(0.2 * k, 9, straight(), (0.0, 0.0, 0.0, 1.22), lambda now: ((planes, W), "")) for k in range(6)]
  assert not outs[3]["stopSign"]
  last = outs[-1]
  assert last["stopSign"] and last["stopSignSource"] == 1 and last["stopSignHits"] == 3
  assert 24.0 < last["stopSignDistM"] < 36.0
  # A new request starts over.
  out = cv.step(2.0, 10, straight(), (0.0, 0.0, 0.0, 1.22), lambda now: ((blank(), W), ""))
  assert not out["stopSign"] and out["stopSignHits"] == 0


def test_backlit_shadowed_stop_sign_is_found():
  # Backlit daytime sign: Y ~ 50, raw V - 128 ~ 9, bright sky keeps chroma_gain near 1.0.
  planes = sign_frame("stop", d=25.0)
  y, u, v = planes
  m = (v.astype(int) - 128) > 40
  y[m], u[m], v[m] = 50, 128 - 1, 128 + 9
  assert SS.chroma_gain(u, v, y) == 1.0
  s = found((y, u, v))
  assert len(s) == 1 and 20.0 < s[0].dist_m < 30.0


def test_tightened_band_excludes_upper_sky_and_far_left():
  b = SS.band(CAM, VIEW, straight())
  assert b is not None
  r0, r1, c0, _c1 = b
  assert r0 > 0 and c0 > 200 and r1 < H - 400


def test_verifier_can_turn_the_camera_finder_off():
  planes = sign_frame("stop", d=30.0)
  cv = CameraVerifier(stop_sign_cam=False)
  outs = [cv.step(0.2 * k, 9, straight(), (0.0, 0.0, 0.0, 1.22), lambda now: ((planes, W), "")) for k in range(4)]
  assert not outs[-1]["stopSign"]
