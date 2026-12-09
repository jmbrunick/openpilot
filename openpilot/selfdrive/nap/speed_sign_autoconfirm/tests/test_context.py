import numpy as np

from openpilot.selfdrive.nap.speed_sign_autoconfirm import context as C

# HSV in OpenCV convention
WHITE = (0, 10, 200)
GREY = (100, 20, 90)
FYG = (35, 200, 160)        # fluorescent yellow-green SCHOOL panel
ORANGE = (12, 220, 180)     # WORK ZONE plate
SUNSET = (12, 160, 150)     # orange sky everywhere
RED = (178, 230, 200)       # brake light


def scene(bg=GREY, up=None, sides=None, border=None):
  hsv = np.zeros((240, 240, 3), np.uint8)
  hsv[:] = bg
  box = (100, 110, 40, 60)   # x, y, w, h
  x, y, w, h = box
  if border is not None:
    hsv[int(y - 0.2 * h):int(y + 1.2 * h), int(x - 0.2 * w):int(x + 1.2 * w)] = border
  if sides is not None:
    hsv[int(y - 0.5 * h):int(y + 0.3 * h), :int(x)] = sides
    hsv[int(y - 0.5 * h):int(y + 0.3 * h), int(x + w):] = sides
  if up is not None:
    hsv[int(y - 0.45 * h):y, x:x + w] = up
  hsv[y:y + h, x:x + w] = WHITE
  return hsv, box


def test_plain_sign_is_neither():
  r = C.classify_hsv(*scene())
  assert not r["school"] and not r["construction"]


def test_school_panel_above_the_sign():
  r = C.classify_hsv(*scene(up=FYG))
  assert r["school"] and not r["construction"]


def test_foliage_everywhere_is_not_a_school_panel():
  r = C.classify_hsv(*scene(bg=FYG, up=FYG))
  assert not r["school"]


def test_work_zone_plate_is_construction():
  r = C.classify_hsv(*scene(up=ORANGE))
  assert r["construction"] and not r["school"]


def test_orange_border_backing_is_construction():
  r = C.classify_hsv(*scene(border=ORANGE))
  assert r["construction"]


def test_sunset_sky_is_not_construction():
  r = C.classify_hsv(*scene(bg=SUNSET, up=SUNSET, sides=SUNSET))
  assert not r["construction"]


def test_brake_lights_are_not_construction():
  assert not C.classify_hsv(*scene(up=RED))["construction"]
  assert not C.classify_hsv(*scene(border=RED))["construction"]


def _nv12_from_rgb(rgb):
  r, g, b = (rgb[..., i].astype(np.float32) for i in range(3))
  y = 16 + 0.257 * r + 0.504 * g + 0.098 * b
  u = 128 - 0.148 * r - 0.291 * g + 0.439 * b
  v = 128 + 0.439 * r - 0.368 * g - 0.071 * b
  Y = np.clip(y, 0, 255).astype(np.uint8)
  U = np.clip(u[::2, ::2], 0, 255).astype(np.uint8)
  V = np.clip(v[::2, ::2], 0, 255).astype(np.uint8)
  uv = np.empty((Y.shape[0] // 2, Y.shape[1]), np.uint8)
  uv[:, 0::2], uv[:, 1::2] = U, V
  return Y, uv


def test_nv12_conversion_keeps_orange_orange():
  rgb = np.zeros((40, 40, 3), np.uint8)
  rgb[:] = (240, 120, 20)   # construction orange
  Y, uv = _nv12_from_rgb(rgb)
  hsv = C.nv12_to_hsv_half(Y, uv)
  h, s = int(np.median(hsv[..., 0])), int(np.median(hsv[..., 1]))
  assert 5 <= h <= 19 and s >= 140


def test_read_context_end_to_end_from_nv12_crop():
  from types import SimpleNamespace as NS
  rgb = np.full((240, 240, 3), (90, 90, 90), np.uint8)
  x, y, w, h = 100, 110, 40, 60
  rgb[int(y - 0.45 * h):y, x:x + w] = (240, 120, 20)
  rgb[y:y + h, x:x + w] = (230, 230, 230)
  Y, uv = _nv12_from_rgb(rgb)
  crop = NS(y=Y, uv=uv, crop=(600, 300, 240, 240))
  r = C.read_context(crop, (600 + x, 300 + y, w, h))
  assert r is not None and r["construction"] and not r["school"]
  assert C.read_context(NS(y=Y, uv=None, crop=(0, 0, 240, 240)), (x, y, w, h)) is None


def test_context_book_any_read_flags_the_track():
  b = C.ContextBook()
  assert b.summary(3)["ctx_known"] is False
  b.add(3, {"school": False, "construction": False})
  b.add(3, {"school": True, "construction": False})
  s = b.summary(3)
  assert s == {"ctx_known": True, "school": True, "construction": False, "ctx_reads": 2}
