#!/usr/bin/env python3

import os
import tempfile
import unittest

from openpilot.common.test import OpenpilotTestCase
from openpilot.common.params import Params
import openpilot.system.manager.manager as manager
from openpilot.system.manager.process_config import managed_processes, procs
from openpilot.common.hardware import HARDWARE

os.environ['FAKEUPLOAD'] = "1"


class TestManager(OpenpilotTestCase):
  def setup_method(self):
    HARDWARE.set_power_save(False)

    # ensure clean CarParams
    params = Params()
    params.clear_all()

  def teardown_method(self):
    manager.manager_cleanup()

  def test_duplicate_procs(self):
    assert len(procs) == len(managed_processes), "Duplicate process names"

  def test_set_params_with_default_value(self):
    params = Params()
    params.clear_all()

    # The EV settings backup lives outside the per-test params prefix, so
    # another test can leave non-default values there. Point this test at an
    # empty backup so manager_init fills defaults instead of restoring leftovers.
    previous_backup = os.environ.get('EV_SETTINGS_BACKUP_PATH')
    with tempfile.TemporaryDirectory() as tmp:
      os.environ['EV_SETTINGS_BACKUP_PATH'] = os.path.join(tmp, 'settings_backup.json')
      os.environ['PREPAREONLY'] = '1'
      try:
        manager.main()
      finally:
        if previous_backup is None:
          os.environ.pop('EV_SETTINGS_BACKUP_PATH', None)
        else:
          os.environ['EV_SETTINGS_BACKUP_PATH'] = previous_backup
    for k in params.all_keys():
      default_value = params.get_default_value(k)
      if default_value is not None:
        value = params.get(k)
        # Params.get() returns None for a stored empty string, so an empty
        # default cannot be read back as "". Treat that as matching the default.
        if default_value == "" and value is None:
          continue
        assert value == default_value, (k, value, default_value)
    assert params.get("OpenpilotEnabledToggle")
    assert params.get("RouteCount") == 0


if __name__ == "__main__":
  unittest.main()
