"""NAP settings audit migration: removed keys must not break boot.

manager_init's first clear_all unlinks any saved param whose key is no
longer declared, so values saved by older nap-alpha builds are dropped.
"""
import os

from openpilot.common.params import Params, ParamKeyFlag

REMOVED_KEYS = (
  "NAPDmSimulateLooking",
  "NAPDmFalseAlertIgnore",
  "TermsVersion",
  "TrainingVersion",
  "ExperimentalMode",
  "ExperimentalModeConfirmed",
  "IsOnroad",
  "UsbGpuPresent",
  "UsbGpuCompiled",
  # Turn geometry correction removed Dec 4 2026 (steering uses the stock model action head).
  "NAPLatTurnGeom",
  "NAPLatRefOffset",
  "NAPTurnInDelay",
)


def test_removed_keys_are_undeclared():
  params = Params()
  declared = {k.decode() if isinstance(k, bytes) else k for k in params.all_keys()}
  for key in REMOVED_KEYS:
    assert key not in declared, key


def test_old_saved_values_are_cleared_at_manager_start():
  params = Params()
  path = params.get_param_path()
  for key in REMOVED_KEYS:
    with open(os.path.join(path, key), "wb") as f:
      f.write(b"1")
  params.clear_all(ParamKeyFlag.CLEAR_ON_MANAGER_START)
  for key in REMOVED_KEYS:
    assert not os.path.exists(os.path.join(path, key)), key
  # Kept NAP settings survive the migration.
  params.put_bool("NAPConeLineLog", True, block=True)
  params.clear_all(ParamKeyFlag.CLEAR_ON_MANAGER_START)
  assert params.get_bool("NAPConeLineLog") is True


def test_legacy_vision_check_is_copied_before_clear_all():
  """A saved legacy value is copied to NAPVisionCheck, then the old file is dropped."""
  from openpilot.selfdrive.monitoring.nap_vision_check import (
    PARAM_VISION_CHECK,
    migrate_vision_check_param,
  )

  params = Params()
  path = params.get_param_path()
  # Off was an explicit user choice: must survive, not be replaced by the default On.
  with open(os.path.join(path, "NAPDmSimulateLooking"), "wb") as f:
    f.write(b"0")
  params.remove(PARAM_VISION_CHECK)
  migrate_vision_check_param(params)
  assert params.get_bool(PARAM_VISION_CHECK) is False
  assert not os.path.exists(os.path.join(path, "NAPDmSimulateLooking"))

  # Already-set NAPVisionCheck is not overwritten, and the legacy file is still dropped.
  params.put_bool(PARAM_VISION_CHECK, True, block=True)
  with open(os.path.join(path, "NAPDmSimulateLooking"), "wb") as f:
    f.write(b"0")
  migrate_vision_check_param(params)
  assert params.get_bool(PARAM_VISION_CHECK) is True
  assert not os.path.exists(os.path.join(path, "NAPDmSimulateLooking"))

  # clear_all after the migration leaves NAPVisionCheck in place.
  params.clear_all(ParamKeyFlag.CLEAR_ON_MANAGER_START)
  assert params.get_bool(PARAM_VISION_CHECK) is True


def test_old_training_completion_carries_over_to_current_version():
  """hardwared gates start on CompletedTrainingVersion == training_version; upstream 0.11.3
  changed it from "0.2.0" to "2", which left a finished driver stuck offroad."""
  from openpilot.common.version import training_version
  from openpilot.system.manager.nap_training_migration import PARAM_TRAINING, migrate_training_version

  params = Params()
  params.put(PARAM_TRAINING, "0.2.0", block=True)
  assert migrate_training_version(params) is True
  assert params.get(PARAM_TRAINING) == training_version

  # Already current: nothing to write.
  assert migrate_training_version(params) is False
  assert params.get(PARAM_TRAINING) == training_version

  # Never trained ("0" default or missing): the guide must still be shown.
  params.put(PARAM_TRAINING, "0", block=True)
  assert migrate_training_version(params) is False
  assert params.get(PARAM_TRAINING) == "0"
  params.remove(PARAM_TRAINING)
  assert migrate_training_version(params) is False
  assert params.get(PARAM_TRAINING) in (None, "0")


def test_manager_init_runs_training_migration_before_clear_all():
  import inspect

  from openpilot.system.manager import manager

  src = inspect.getsource(manager.manager_init)
  assert src.index("migrate_training_version(params)") < src.index("params.clear_all(")
