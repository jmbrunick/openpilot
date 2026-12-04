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
