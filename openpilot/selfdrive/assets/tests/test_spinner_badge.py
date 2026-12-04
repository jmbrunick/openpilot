"""Cheap render check for the Endless Voyage spinner badge."""
import subprocess
from pathlib import Path

from PIL import Image

ASSETS = Path(__file__).resolve().parents[1]
BADGE = ASSETS / "images" / "spinner_comma.png"
REL = "openpilot/selfdrive/assets/images/spinner_comma.png"


def test_badge_is_real_png_not_lfs_pointer():
  head = BADGE.read_bytes()[:64]
  assert not head.startswith(b"version https://git-lfs"), "badge must be plain git, not an LFS pointer"
  assert head.startswith(b"\x89PNG"), "badge is not a PNG"
  assert BADGE.stat().st_size < 120 * 1024


def test_badge_renders_inside_spinner_ring():
  img = Image.open(BADGE).convert("RGBA")
  w, h = img.size
  assert w == h and 300 <= w <= 848
  a = img.split()[3]
  # opaque centre, transparent corners: a round badge that fits within the rotating track
  assert a.getpixel((w // 2, h // 2)) == 255
  for xy in [(0, 0), (w - 1, 0), (0, h - 1), (w - 1, h - 1)]:
    assert a.getpixel(xy) == 0
  # renders at both device texture sizes (tici 360, mici 140)
  for size in (360, 140):
    assert img.resize((size, size), Image.Resampling.LANCZOS).getbbox() is not None


def test_gitattributes_keeps_badge_out_of_lfs():
  root = ASSETS.parents[2]
  out = subprocess.run(["git", "check-attr", "filter", "--", REL], cwd=root, capture_output=True, text=True).stdout
  if out:  # skipped outside a git checkout
    assert "filter: lfs" not in out
