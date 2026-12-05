"""hardwared must only call what the hardware classes have, and must be able to start.

Dec 4 2026: the rebase onto 0.11.3 kept a NAP `HARDWARE.booted()` latch, but upstream
removed `booted()`. The sysfs read raised AttributeError forever, the `device_booted`
startup condition never went true, and the car never went onroad (ignition was fine).
"""
import ast
import os
from pathlib import Path

from openpilot.common.basedir import BASEDIR
from openpilot.system.hardware import hardwared
from openpilot.system.hardware import sysfs_reader as sr
from openpilot.system.hardware.sysfs_reader import SysReadCache, read_once

ROOT = Path(BASEDIR) / "openpilot"
HW = ROOT / "common" / "hardware"


def _class_members(path: Path, cls: str) -> set[str]:
  out: set[str] = set()
  for n in ast.walk(ast.parse(path.read_text())):
    if isinstance(n, ast.ClassDef) and n.name == cls:
      for b in n.body:
        if isinstance(b, (ast.FunctionDef, ast.AsyncFunctionDef)):
          out.add(b.name)
        elif isinstance(b, ast.Assign):
          out.update(t.id for t in b.targets if isinstance(t, ast.Name))
        elif isinstance(b, ast.AnnAssign) and isinstance(b.target, ast.Name):
          out.add(b.target.id)
  return out


def _hardware_attrs_used(paths) -> dict[str, list[str]]:
  used: dict[str, list[str]] = {}
  for p in paths:
    try:
      tree = ast.parse(p.read_text())
    except (SyntaxError, UnicodeDecodeError):
      continue
    for n in ast.walk(tree):
      if isinstance(n, ast.Attribute) and isinstance(n.value, ast.Name) and n.value.id == "HARDWARE":
        used.setdefault(n.attr, []).append(f"{p.relative_to(ROOT)}:{n.lineno}")
  return used


def test_every_hardware_call_in_the_tree_exists_on_the_real_classes():
  base = _class_members(HW / "base.py", "HardwareBase")
  comma = base | _class_members(HW / "comma" / "hardware.py", "HardwareComma")
  pc = base | _class_members(HW / "pc" / "hardware.py", "HardwarePc")
  paths = [p for p in ROOT.rglob("*.py") if "tests" not in p.parts and "tinygrad" not in str(p)]
  used = _hardware_attrs_used(paths)
  assert "get_device_type" in used  # the scan really found HARDWARE.<attr> uses
  missing = {a: (where[:3], [n for n, s in (("base", base), ("comma", comma), ("pc", pc)) if a not in s])
             for a, where in used.items() if a not in base or a not in comma or a not in pc}
  assert not missing, f"HARDWARE attributes missing on a hardware class: {missing}"


def test_booted_is_gone_from_hardwared_and_not_called():
  code = "\n".join(line for line in Path(hardwared.__file__).read_text().splitlines() if not line.lstrip().startswith("#"))
  assert "HARDWARE.booted" not in code
  assert "device_booted" not in code


def _sys_reader_names() -> set[str]:
  """Every HARDWARE.<name> the sysfs readers in hardware_thread hand to the reader thread."""
  tree = ast.parse(Path(hardwared.__file__).read_text())
  fn = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == "hardware_thread")
  out: set[str] = set()
  for n in ast.walk(fn):
    if isinstance(n, ast.Assign) and any(isinstance(t, ast.Name) and t.id == "sys_readers" for t in n.targets):
      for a in ast.walk(n.value):
        if isinstance(a, ast.Attribute) and isinstance(a.value, ast.Name) and a.value.id == "HARDWARE":
          out.add(a.attr)
  return out


def test_sysfs_readers_run_clean_against_the_hardware_interface(monkeypatch):
  names = _sys_reader_names()
  assert {"get_gpu_usage_percent", "get_screen_brightness", "get_current_power_draw", "get_som_power_draw"} <= names
  from openpilot.common.hardware.base import HardwareBase
  from openpilot.common.hardware.comma.hardware import HardwareComma
  from openpilot.common.hardware.pc.hardware import HardwarePc
  for cls in (HardwareBase, HardwareComma, HardwarePc):
    for name in names:
      assert hasattr(cls, name), f"{cls.__name__} has no {name}"

  errors = []
  monkeypatch.setattr(sr.cloudlog, "exception", lambda *a, **k: errors.append(a))
  hw = HardwarePc()
  readers = {n: getattr(hw, n) for n in names}
  cache = SysReadCache(dict.fromkeys(names, 0))
  read_once(readers, cache)
  assert not errors, errors


def test_startup_conditions_can_all_become_true():
  """Each startup condition is derived from something that can be true on a stock device."""
  tree = ast.parse(Path(hardwared.__file__).read_text())
  fn = next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == "hardware_thread")
  keys: set[str] = set()
  sys_cache_gets: set[str] = set()
  for n in ast.walk(fn):
    if (isinstance(n, ast.Subscript) and isinstance(n.value, ast.Name) and n.value.id == "startup_conditions"
        and isinstance(n.slice, ast.Constant) and isinstance(n.slice.value, str)):
      keys.add(n.slice.value)
    if (isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute) and n.func.attr == "get"
        and isinstance(n.func.value, ast.Name) and n.func.value.id == "sys_cache" and n.args
        and isinstance(n.args[0], ast.Constant) and isinstance(n.args[0].value, str)):
      sys_cache_gets.add(n.args[0].value)
  assert "completed_training" in keys and "not_flashing_chestnut" in keys
  # every sys_cache value the conditions read must be one a reader actually fills
  readers = {"free_space", "memory", "gpu", "cpu", "screen_brightness", "power_draw", "som_power_draw"}
  assert sys_cache_gets <= readers, sys_cache_gets - readers

  # and the pure decision turns true once every condition is true
  from openpilot.system.hardware.nap_force_offroad import should_start_now
  startup = dict.fromkeys(keys, True)
  onroad = {"ignition": True, "not_force_offroad": True, "device_temp_good": True, "not_onroad_cycle": True}
  assert should_start_now(onroad, startup, already_started=False) is True
  assert os.path.exists(hardwared.__file__)
