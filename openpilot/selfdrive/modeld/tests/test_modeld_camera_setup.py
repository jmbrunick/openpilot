"""modeld's camera config / warp setup must work against the real DeviceCameraConfig.

Dec 4 2026: modeld still read dc.fcam / dc.ecam (0.11.1 names). 0.11.3 renamed them to
narrow_road / wide_road, so modeld died with AttributeError right after its models loaded and
the car ran with no driving model. This runs the same setup path for every device camera.
"""
import numpy as np
import pytest

from openpilot.common.transformations.camera import DEVICE_CAMERAS, DeviceCameraConfig
from openpilot.selfdrive.modeld.modeld import get_camera_transforms

# (main_wide_camera, use_extra_client): wide main alone, narrow main alone, narrow main + wide extra
STREAM_LAYOUTS = [(True, False), (False, False), (False, True)]


def test_device_camera_config_has_the_names_modeld_uses():
  fields = set(DeviceCameraConfig.__dataclass_fields__)
  assert {"narrow_road", "wide_road"} <= fields
  assert not ({"fcam", "ecam"} & fields)


@pytest.mark.parametrize("device_sensor", sorted(DEVICE_CAMERAS), ids=lambda k: "-".join(k))
@pytest.mark.parametrize("layout", STREAM_LAYOUTS, ids=lambda x: f"wide_main={x[0]},extra={x[1]}")
def test_camera_transforms_for_every_device_camera(device_sensor, layout):
  device_type, sensor = device_sensor
  main_wide_camera, use_extra_client = layout
  dc = DEVICE_CAMERAS[device_sensor]
  if (main_wide_camera or use_extra_client) and getattr(dc.wide_road, "intrinsics", None) is None:
    pytest.skip("device has no wide road camera")
  main, extra = get_camera_transforms(device_type, sensor, np.zeros(3, dtype=np.float32), main_wide_camera, use_extra_client)
  for m in (main, extra):
    assert m.shape == (3, 3)
    assert m.dtype == np.float32
    assert np.isfinite(m).all()


def test_comma_3x_tizi_ox03c10_layouts():
  """The actual car setup: tizi with an OX03C10, narrow main + wide extra."""
  main, extra = get_camera_transforms("tizi", "ox03c10", np.zeros(3, dtype=np.float32), False, True)
  assert not np.allclose(main, extra)  # narrow and wide intrinsics differ
