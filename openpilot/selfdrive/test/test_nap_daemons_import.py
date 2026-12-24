"""Every managed process must import and expose its entry point.

A leftover 0.11.1 name inside a daemon only shows up when the daemon runs on the car. Importing
each module catches renamed or removed names that are used at import time, and checks that the
entry point the manager calls still exists.
"""
import importlib
import os

import pytest

from openpilot.system.manager.process_config import managed_processes
from openpilot.system.manager.process import PythonProcess

# processes disabled on this platform (webcam, on-device sensors) need hardware or optional libs
PYTHON_PROCESSES = sorted((n, p.module) for n, p in managed_processes.items() if isinstance(p, PythonProcess) and p.enabled)


def test_every_python_process_is_listed():
  assert len(PYTHON_PROCESSES) > 20
  assert ("modeld", "openpilot.selfdrive.modeld.modeld") in PYTHON_PROCESSES


@pytest.mark.parametrize("name,module", PYTHON_PROCESSES, ids=[n for n, _ in PYTHON_PROCESSES])
def test_daemon_module_imports_and_has_main(name, module):
  if name == "ui" and not (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY") or os.environ.get("CI")):
    pytest.skip("ui needs a display or the CI software renderer")
  mod = importlib.import_module(module)
  assert callable(getattr(mod, "main", None)) or name in {"ui"}, f"{module} has no main()"
