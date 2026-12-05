"""camerad's core (6) must not be shared with realtime work beyond card.

camerad is not realtime, so any FIFO process on its core preempts it. With plannerd and radard
also on core 6 (0.11.3 rebase) it skipped frame ids all drive and modeld reported 50-70% frames
dropped. See common/nap_core_map.py.
"""
import ast
import re
from pathlib import Path

from openpilot.common import nap_core_map as cores

ROOT = Path(__file__).resolve().parents[2]  # .../openpilot

# FIFO priority and CPU share (percent of one core) measured from route 0000003f, Dec 4 2026
REALTIME_LOAD_PCT = {"card": 62, "plannerd": 13, "radard": 2, "modeld": 13}
CORE_OF = {"card": cores.CARD_CORE, "plannerd": cores.PLANNERD_CORE, "radard": cores.RADARD_CORE, "modeld": cores.MODELD_CORE}


def _realtime_core_arg(path: str):
  """The first argument of config_realtime_process() in main(), as source text."""
  tree = ast.parse((ROOT / path).read_text())
  for node in ast.walk(tree):
    if isinstance(node, ast.Call) and getattr(node.func, "id", None) == "config_realtime_process":
      return ast.unparse(node.args[0])
  raise AssertionError(f"{path} has no config_realtime_process call")


def test_camerad_core_matches_the_c_code():
  src = (ROOT / "system/camerad/main.cc").read_text()
  m = re.search(r"set_core_affinity\(\{(\d+)\}\)", src)
  assert m and int(m.group(1)) == cores.CAMERAD_CORE


def test_modeld_core_matches_the_python_code():
  assert _realtime_core_arg("selfdrive/modeld/modeld.py") == str(cores.MODELD_CORE)


def test_processes_use_the_core_map():
  assert _realtime_core_arg("selfdrive/car/card.py") == "CARD_CORE"
  assert _realtime_core_arg("selfdrive/controls/plannerd.py") == "PLANNERD_CORE"
  assert _realtime_core_arg("selfdrive/controls/radard.py") == "RADARD_CORE"


def test_only_card_shares_camerads_core():
  sharing = {n for n, c in CORE_OF.items() if c == cores.CAMERAD_CORE}
  assert sharing == {"card"}


def test_camerad_core_realtime_load_leaves_room():
  """camerad needs ~10% of its core; keep realtime load there well under the 77% that starved it."""
  load = sum(REALTIME_LOAD_PCT[n] for n, c in CORE_OF.items() if c == cores.CAMERAD_CORE)
  assert load <= 65


def test_core_7_is_not_overloaded():
  load = sum(REALTIME_LOAD_PCT[n] for n, c in CORE_OF.items() if c == cores.MODELD_CORE) + 6  # + dmonitoringmodeld
  assert load <= 60
