"""redlightpathd plumbing: message slot, service, param, process, UI, and the no-control guarantee."""
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
DIR = ROOT / "selfdrive/redlightpathd"


def text(rel):
  return (ROOT / rel).read_text(encoding="utf-8")


def code(path):
  """Python source without docstrings and comments."""
  src = re.sub(r'""".*?"""', "", Path(path).read_text(encoding="utf-8"), flags=re.S)
  return re.sub(r"#.*", "", src)


def test_message_reuses_the_reserved_slot_and_adds_no_ordinal():
  log = text("cereal/log.capnp")
  assert len(re.findall(r"redLightPathNAP @114 :Custom\.RedLightPathNAP;", log)) == 1
  assert "customReserved7" not in log
  # Every Event ordinal stays unique (no collision with comma's or another NAP event).
  event = log.split("struct Event {", 1)[1].split("\n}\n", 1)[0]
  ords = re.findall(r"@(\d+)\s*:", event)
  assert len(ords) == len(set(ords))
  custom = text("cereal/custom.capnp")
  assert "struct CustomReserved7" not in custom
  assert "struct RedLightPathNAP @0xb86e6369214c01c8" in custom      # the old empty struct's id
  body = custom.split("struct RedLightPathNAP", 1)[1].split("\n}", 1)[0]
  ords = [int(n) for n in re.findall(r"^  \w+ @(\d+) :", body, re.M)]
  assert ords == list(range(len(ords)))
  gate = body.split("enum GateState {", 1)[1].split("}", 1)[0]
  assert re.findall(r"(\w+) @(\d+);", gate) == [("checked", "0"), ("skippedSpeed", "1"), ("skippedNoMapSignal", "2"), ("noData", "3")]
  assert '"redLightPathNAP": (True, 0., 1)' in text("cereal/services.py")


def test_param_defaults_on_with_a_speed_cap_of_70():
  keys = text("common/nap_params_keys.h")
  assert '{"NAPRedLightPathExp", {PERSISTENT, BOOL, "1"}}' in keys
  assert '{"NAPRedLightPathExpDefaultOnMigrated", {PERSISTENT, BOOL, "0"}}' in keys
  assert '{"NAPRedLightPathMaxMph", {PERSISTENT, INT, "70"}}' in keys
  manager = text("system/manager/manager.py")
  assert "migrate_red_light_path_exp_default_on(params)" in manager


def test_process_is_optional_onroad_and_param_gated():
  procs = text("system/manager/process_config.py")
  line = next(ln for ln in procs.splitlines() if '"redlightpathd"' in ln)
  assert "selfdrive.redlightpathd.redlightpathd" in line
  assert "only_onroad" in line and 'get_bool("NAPRedLightPathExp")' in line and "optional=True" in line
  assert '"redlightpathd"' in text("system/manager/optional_procs.py")


def test_ui_toggle_and_factory_reset():
  content = text("selfdrive/ui/layouts/settings/nap_content.py")
  assert 'NAP_RED_LIGHT_PATH_EXP = "NAPRedLightPathExp"' in content
  assert "params.put_bool(NAP_RED_LIGHT_PATH_EXP, True)" in content
  assert "Experiment, default On on nap-dev" in content and "never brakes, steers, or changes engagement" in content
  assert "NAP_RED_LIGHT_PATH_EXP" in text("selfdrive/ui/layouts/settings/driving_mannerisms.py")
  assert "NAP_RED_LIGHT_PATH_EXP" in text("selfdrive/ui/mici/layouts/settings/driving_mannerisms.py")


def test_cheap_readers_only():
  src = code(DIR / "redlightpathd.py")
  for service in ("modelV2", "livePose"):
    assert f'sub_sock("{service}", conflate=True)' in src
  assert "get_gps_location_service(params)" in src
  # carState and liveCalibration are at the msgq reader cap.
  assert "carState" not in src and '"liveCalibration"' not in src and "sub_sock(" in src
  assert src.count("sub_sock(") == 3 and "SubMaster" not in src
  assert "nice" in src.lower() and "set_core_affinity" in src and "HZ = 1.0" in src


def test_ui_and_soundd_subscribe_for_the_chip_and_ding():
  assert '"redLightPathNAP"' in text("selfdrive/ui/ui_state.py")
  assert '"stoplightNAP"' in text("selfdrive/ui/ui_state.py")
  sound = text("selfdrive/ui/soundd.py")
  assert "'redLightPathNAP'" in sound and "PathDing" in sound
  assert 'STOPLIGHT_CHIME_FILE = "light_green.wav"' in text("selfdrive/ui/stoplight_chime.py")
  chip = text("selfdrive/ui/onroad/stoplight_chip.py")
  assert "PATH_HOLD_S" in chip and "redInPath" in chip


def test_observe_only_nothing_reaches_control():
  for path in sorted(DIR.glob("*.py")):
    src = code(path)
    for banned in ("sendcan", "carControl", "longitudinalPlan", "controlsState", "selfdriveState", "PubMaster([\"car",
                   "put_bool(", "Params().put", "params.put", "carcontroller", "selfdrive.controls", "selfdrive.car"):
      assert banned not in src, (path.name, banned)
  assert code(DIR / "redlightpathd.py").count('PubMaster(["redLightPathNAP"])') == 1
  # Only the HUD and soundd may read it. No control-path readers.
  allowed = {
    "selfdrive/ui/ui_state.py",
    "selfdrive/ui/soundd.py",
    "selfdrive/ui/onroad/stoplight_chip.py",
    "selfdrive/ui/stoplight_chime.py",
  }
  readers = []
  for rel in ("selfdrive", "system"):
    for path in (ROOT / rel).rglob("*.py"):
      if "redlightpathd" in path.parts or "tests" in path.parts or "debug" in path.parts:
        continue
      if re.search(r"""["']redLightPathNAP["']""", path.read_text(encoding="utf-8", errors="ignore")):
        readers.append(str(path.relative_to(ROOT)))
  assert set(readers) <= allowed
  for ban in ("selfdrive/controls", "selfdrive/selfdrived", "selfdrive/car", "system/manager"):
    assert not any(r.startswith(ban) for r in readers)


def test_gates_run_before_the_camera():
  src = code(DIR / "redlightpathd.py")
  step = src.split("def step(", 1)[1].split("def _reds", 1)[0]
  assert step.index("speed_gate(") < step.index("map_fn()") < step.index("frame_fn(")
