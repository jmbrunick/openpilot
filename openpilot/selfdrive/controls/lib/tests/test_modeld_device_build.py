"""Pin that the comma device build compiles tinygrad models for the QCOM GPU.

Regression: #416 ported comma master's modeld SConscript, which keys the QCOM flags on
arch == 'comma_arm64'. NAP's SConstruct then named the device arch 'larch64', so the device
silently compiled CPU:LLVM models (~8.9 s per modeld frame, 30%+ frame drops, DM starved).
"""
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[4]  # the openpilot/ package dir
REPO = ROOT.parent


def _sconstruct_device_arch() -> str:
  src = (REPO / 'SConstruct').read_text()
  m = re.search(r'elif arch == "aarch64" and COMMA_HARDWARE:\s*\n\s*arch = "(\w+)"', src)
  assert m, 'could not find the device arch assignment in SConstruct'
  return m.group(1)


def _modeld_device_arches() -> tuple[str, ...]:
  src = (ROOT / 'selfdrive/modeld/SConscript').read_text()
  m = re.search(r'DEVICE_ARCHES = \(([^)]*)\)', src)
  assert m, 'modeld SConscript must define DEVICE_ARCHES'
  return tuple(re.findall(r"'(\w+)'", m.group(1)))


def test_device_arch_selects_qcom_flags():
  arch = _sconstruct_device_arch()
  assert arch in _modeld_device_arches()
  src = (ROOT / 'selfdrive/modeld/SConscript').read_text()
  assert re.search(r"if arch in DEVICE_ARCHES:\n  tg_flags = 'DEV=QCOM ", src)


def test_no_bare_comma_arm64_checks():
  src = (ROOT / 'selfdrive/modeld/SConscript').read_text()
  assert "arch == 'comma_arm64'" not in src
  assert "arch == \"comma_arm64\"" not in src
