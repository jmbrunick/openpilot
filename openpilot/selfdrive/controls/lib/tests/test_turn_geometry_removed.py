"""Turn geometry correction (NAPLatTurnGeom) is gone: steering is the stock 0.11.3 model path.

Dec 4 2026: with the toggle off the car centered at 0.09 m std (route 00000042); with it on it wandered
0.53 m (route 00000040). The feature was removed and these tests pin the toggle-off behavior.
"""
import importlib
import subprocess
from pathlib import Path

import numpy as np
import pytest

from openpilot.cereal import log
from openpilot.common.nap_preap import is_preap_car
from openpilot.selfdrive.mapd.roundabout import (
  RoundaboutHint, roundabout_lateral_curvature_bias, roundabout_outer_curvature_bias, roundabout_outer_path_offset_m,
)
from openpilot.selfdrive.modeld.constants import ModelConstants

ROOT = Path(__file__).resolve().parents[4]
REMOVED_NAMES = ("NAPLatTurnGeom", "lat_turn_geometry", "TurnGeometryCorrection", r"\bplan_curvature\b", "turn_geom", "NAPTurnInDelay",
                 "NAPLatRefOffset", r"self\._ref_offset\b", "_turn_in_delay", "_turn_in_buttons")


def _model_output(k_raw=0.6, with_action=True):
  n = len(ModelConstants.T_IDXS)
  plan = np.zeros((1, n, ModelConstants.PLAN_WIDTH), dtype=np.float32)
  out = {"plan": plan}
  if with_action:
    out["action"] = np.array([[k_raw, 0.1]], dtype=np.float32)
  return out


def test_get_action_uses_the_model_action_head_at_every_speed():
  modeld = pytest.importorskip("openpilot.selfdrive.modeld.modeld")
  prev = log.ModelDataV2.Action()
  for v in (1.0, 3.0, 5.0, 12.0, 30.0):
    a = modeld.get_action_from_model(_model_output(0.6), prev, 0.3, 0.5, v)
    assert a.desiredCurvature == pytest.approx(0.6 / max(2.5, v) ** 2) or v <= modeld.MIN_LAT_CONTROL_SPEED


def test_get_action_has_no_plan_sampling_knobs():
  modeld = pytest.importorskip("openpilot.selfdrive.modeld.modeld")
  import inspect
  params = inspect.signature(modeld.get_action_from_model).parameters
  assert list(params) == ["model_output", "prev_action", "lat_action_t", "long_action_t", "v_ego"]


def test_roundabout_bias_is_the_legacy_outer_bias():
  # same value controlsd produced with the toggle off (turn_geometry_active=False)
  h = RoundaboutHint(on_roundabout=True, approaching=False, distance_m=0.0)
  for rhd in (False, True):
    expected = roundabout_outer_curvature_bias(roundabout_outer_path_offset_m(
      on_roundabout=True, approaching=False, distance_m=0.0, is_rhd=rhd))
    assert expected != 0.0
    assert roundabout_lateral_curvature_bias(h, is_rhd=rhd) == expected
  assert roundabout_lateral_curvature_bias(None) == 0.0
  import inspect
  assert "turn_geometry_active" not in inspect.signature(roundabout_lateral_curvature_bias).parameters


def test_is_preap_car():
  class CP:
    brand = "tesla"
    carFingerprint = "TESLA_MODEL_S_PREAP"
  assert is_preap_car(CP)
  CP.carFingerprint = "TESLA_MODEL_S"
  assert not is_preap_car(CP)


def test_module_and_ui_are_gone():
  with pytest.raises(ImportError):
    importlib.import_module("openpilot.selfdrive.controls.lib.lat_turn_geometry")
  nap_lateral = importlib.import_module("openpilot.selfdrive.ui.layouts.settings.nap_lateral")
  for name in ("NAP_LAT_TURN_GEOM", "NAP_LAT_REF_OFFSET", "NAP_TURN_IN_DELAY", "LAT_TURN_GEOM_DESCRIPTION"):
    assert not hasattr(nap_lateral, name)


def test_no_source_references_remain():
  out = subprocess.run(["git", "grep", "-l", "-E", "|".join(REMOVED_NAMES), "--", "openpilot", ":!openpilot/tools/cabana",
                        ":!openpilot/selfdrive/controls/lib/tests/test_turn_geometry_removed.py",
                        ":!openpilot/common/tests/test_nap_settings_migration.py",
                        ":!openpilot/selfdrive/controls/lib/tests/test_lat_low_visibility.py"],
                       cwd=ROOT.parent, capture_output=True, text=True)
  assert out.stdout.strip() == "", out.stdout
