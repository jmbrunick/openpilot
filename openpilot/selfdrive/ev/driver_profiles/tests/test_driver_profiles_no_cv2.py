"""Regression: the comma 3X runtime has no OpenCV (cv2).

Runs a fresh interpreter with cv2 blocked (sys.modules["cv2"] = None plus an
import hook) and checks that the Settings -> EV visibility filter, face feature
code, driver_profilesd, nap_dash server and the nap_dash Drivers API all import
and work, and that the Tesla Nav QR URL includes nap_dash's real port.
"""
from __future__ import annotations

import os
import subprocess
import sys
import textwrap
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[5]

CHILD = r'''
import importlib.abc
import sys

class _BlockCv2(importlib.abc.MetaPathFinder):
  def find_spec(self, name, path, target=None):
    if name == "cv2" or name.startswith("cv2."):
      raise ModuleNotFoundError("No module named 'cv2' (blocked for test)")
    return None

sys.modules["cv2"] = None
sys.meta_path.insert(0, _BlockCv2())

try:
  import cv2  # noqa: F401
except ImportError:
  pass
else:
  raise AssertionError("cv2 should be blocked")

import numpy as np

# 1. Settings -> EV visibility filter (this import crashed the UI on ev-alpha)
from openpilot.selfdrive.ev.driver_profiles.release_visibility import apply_release_visibility
assert callable(apply_release_visibility)

# 2. face features: extraction, matching, occlusion checks
from openpilot.selfdrive.ev.driver_profiles import face_features as ff

def synth(person, sunglasses=False):
  h, w = 360, 480
  img = np.full((h, w), 135, dtype=np.uint8)
  x0, y0, x1, y1 = 140, 60, 340, 300
  cx, cy = 240, 180
  yy, xx = np.mgrid[0:h, 0:w]
  if person == "A":
    face = ((xx - cx) / 76.0) ** 2 + ((yy - cy) / 102.0) ** 2 <= 1.0
    img[face] = 185
    for ex in (cx - 28, cx + 28):
      img[(yy - (cy - 16)) ** 2 / 49.0 + (xx - ex) ** 2 / 169.0 <= 1.0] = 235
      img[(yy - (cy - 16)) ** 2 + (xx - ex) ** 2 <= 25] = 35
      img[(np.abs(yy - (cy - 30)) <= 2) & (np.abs(xx - ex) <= 18)] = 35
    img[(np.abs(xx - cx) <= 1) & (yy >= cy - 12) & (yy <= cy + 20)] = 120
    mouth = ((xx - cx) / 30.0) ** 2 + ((yy - (cy + 48)) / 10.0) ** 2
    img[(mouth <= 1.0) & (mouth >= 0.45) & (yy >= cy + 48)] = 35
  else:
    img[cy - 92:cy + 92, cx - 72:cx + 72] = 185
    for bx0, bx1 in ((cx - 42, cx - 8), (cx + 8, cx + 42)):
      img[cy - 29:cy - 23, bx0:bx1] = 35
    for ex in (cx - 20, cx + 20):
      img[(yy - (cy - 12)) ** 2 / 36.0 + (xx - ex) ** 2 / 100.0 <= 1.0] = 220
      img[(yy - (cy - 12)) ** 2 + (xx - ex) ** 2 <= 16] = 35
    img[cy - 10:cy + 26, cx - 10:cx + 10] = 120
    img[cy + 39:cy + 45, cx - 26:cx + 26] = 35
    img[cy + 52:cy + 57, cx - 18:cx + 18] = 35
  if sunglasses:
    img[cy - 32:cy + 2, cx - 56:cx - 4] = 12
    img[cy - 32:cy + 2, cx + 4:cx + 56] = 12
  return img, (x0, y0, x1, y1)

descs = {}
for person in "AB":
  for sg in (False, True):
    img, bbox = synth(person, sg)
    d = ff.extract_descriptor(img, bbox, sunglasses_prob=0.9 if sg else 0.0, now=1.0)
    assert isinstance(d, ff.FaceDescriptor), (person, sg, d)
    descs[(person, sg)] = d
img, bbox = synth("A")
color = np.stack([img, img, img], axis=-1)
assert isinstance(ff.extract_descriptor(color, bbox), ff.FaceDescriptor)
same = ff.compare_descriptors(descs[("A", False)], descs[("A", True)])
cross = max(ff.compare_descriptors(descs[("A", s1)], descs[("B", s2)]) for s1 in (False, True) for s2 in (False, True))
assert same > cross + 0.1, (same, cross)
assert 0.0 <= ff.estimate_lower_occlusion(ff.crop_central_face(img, bbox)) <= 1.0

# 3. driver_profilesd
import openpilot.selfdrive.ev.driver_profiles.driver_profilesd as dpd
assert hasattr(dpd, "main")

# 4. nap_dash server + Drivers API
import tempfile
from pathlib import Path
from openpilot.selfdrive.nap_dash import server
from openpilot.selfdrive.nap_dash import driver_profiles_api as api
with tempfile.TemporaryDirectory() as td:
  data = api.read_driver_profiles(base_dir=Path(td))
  assert isinstance(data, dict)
srv = server.bind_http_server("127.0.0.1", 0)
assert srv is not None
bound = srv.server_address[1]
recorded = Path(server.DASH_PORT_FILE).read_text().strip()
assert recorded == str(bound), (recorded, bound)
srv.server_close()

# 5. Tesla Nav QR URL uses the detected port
from openpilot.selfdrive.ev.tesla_nav import setup_flow as flow
assert flow.detect_dash_port() == bound
url = flow.setup_url("10.234.4.183", port=flow.detect_dash_port())
assert url == ("http://10.234.4.183/#tesla-nav" if bound == 80 else f"http://10.234.4.183:{bound}/#tesla-nav"), url
assert "cv2" not in sys.modules or sys.modules["cv2"] is None
print("NO_CV2_OK", bound)
'''


def test_imports_and_features_work_without_cv2(tmp_path: Path):
  env = dict(os.environ)
  paths = [str(REPO_ROOT)]
  # opendbc lives in the opendbc_repo submodule; add it when it is checked out there.
  if (REPO_ROOT / "opendbc_repo" / "opendbc").is_dir():
    paths.append(str(REPO_ROOT / "opendbc_repo"))
  if env.get("PYTHONPATH"):
    paths.append(env["PYTHONPATH"])
  env["PYTHONPATH"] = os.pathsep.join(paths)
  env["NAP_DASH_PORT_FILE"] = str(tmp_path / "nap_dash_port")
  proc = subprocess.run(
    [sys.executable, "-c", textwrap.dedent(CHILD)],
    cwd=str(REPO_ROOT), env=env, capture_output=True, text=True, timeout=120,
  )
  assert proc.returncode == 0, proc.stdout + "\n" + proc.stderr
  assert "NO_CV2_OK" in proc.stdout, proc.stdout


def test_driver_profiles_package_has_no_cv2_import():
  pkg = REPO_ROOT / "openpilot" / "selfdrive" / "ev" / "driver_profiles"
  for path in pkg.glob("*.py"):
    for line in path.read_text().splitlines():
      stripped = line.strip()
      assert not (stripped.startswith(("import cv2", "from cv2"))), path


def test_package_import_is_lightweight():
  code = "\n".join([
    "import sys",
    "import openpilot.selfdrive.ev.driver_profiles.release_visibility",
    "assert 'openpilot.selfdrive.ev.driver_profiles.controller' not in sys.modules",
    "import openpilot.selfdrive.ev.driver_profiles as dp",
    "assert dp.DriverProfileStore is not None",
    "print('LAZY_OK')",
  ])
  env = dict(os.environ)
  env["PYTHONPATH"] = str(REPO_ROOT) + os.pathsep + env.get("PYTHONPATH", "")
  proc = subprocess.run([sys.executable, "-c", code], cwd=str(REPO_ROOT), env=env,
                        capture_output=True, text=True, timeout=60)
  assert proc.returncode == 0 and "LAZY_OK" in proc.stdout, proc.stdout + proc.stderr
