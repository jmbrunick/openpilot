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

# CPU share (percent of one core) measured while engaged, route 00000040, Dec 4 2026 (8:32 PM CT).
# plannerd was 16-21% engaged on 0.11.1 and is 32-41% now; modeld 20% -> 26%.
REALTIME_LOAD_PCT = {"card": 68, "plannerd": 41, "radard": 6, "modeld": 26, "dmonitoringmodeld": 11}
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
  assert _realtime_core_arg("selfdrive/modeld/dmonitoringmodeld.py") == "DMONITORINGMODELD_CORES"


def test_only_card_shares_camerads_core():
  sharing = {n for n, c in CORE_OF.items() if c == cores.CAMERAD_CORE}
  assert sharing == {"card"}


def test_camerad_core_realtime_load_leaves_room():
  """camerad needs ~10% of its core; it starved at 77% realtime load (card 62 + plannerd 13 + radard 2)
  and was clean with card alone at 65-68% engaged (route 00000040: zero camerad errors)."""
  load = sum(REALTIME_LOAD_PCT[n] for n, c in CORE_OF.items() if c == cores.CAMERAD_CORE)
  assert load <= 70


def test_dmonitoringmodeld_is_off_the_busy_core():
  """core 7 at 92-98% starved it (FIFO 5, lowest there): 17 ms -> 79 ms per run, 20 -> 11 Hz,
  driverMonitoringState failed selfdrived's freq check -> commIssueAvgFreq."""
  assert cores.MODELD_CORE not in cores.DMONITORINGMODELD_CORES
  assert cores.CAMERAD_CORE not in cores.DMONITORINGMODELD_CORES
  assert set(cores.DMONITORINGMODELD_CORES) <= {0, 1, 2, 3}


def test_core_7_keeps_headroom():
  load = sum(REALTIME_LOAD_PCT[n] for n, c in CORE_OF.items() if c == cores.MODELD_CORE)
  assert load <= 80  # 73% now; the 84% with dmonitoringmodeld on it ran the core at 92-98%
  assert load + REALTIME_LOAD_PCT["dmonitoringmodeld"] > 80
