import pytest


@pytest.fixture(autouse=True)
def _nap_curve_speed_scale_stock():
  """NAPCurveSpeedScale is a process-wide setting that planner code refreshes from Params.

  Every test starts on the stock tables (scale 1.0); a test that wants the NAP default sets it itself.
  """
  from openpilot.selfdrive.nap.curve_speed import scale
  scale.set_scale(1.0)
  yield
  scale.set_scale(1.0)
