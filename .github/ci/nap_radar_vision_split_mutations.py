"""NAP radar/vision split mutations (selfdrive/nap/radar_vision_split) for the Tesla Pre-AP gate.

Same rules as tesla_preap_lane_change_mutations.py (reuses the parent's HistoricalMutation / apply /
pytest / JUnit helpers): a mutation is KILLED only by assertion failures, sources are restored
byte-identically, and any survivor or invalid run fails the job.
"""
import importlib.util
import sys
import tempfile
from pathlib import Path


_PARENT_PATH = Path(__file__).resolve().parent / "tesla_preap_longitudinal_mutations.py"
_spec = importlib.util.spec_from_file_location("tesla_preap_longitudinal_mutations", _PARENT_PATH)
assert _spec is not None and _spec.loader is not None
parent = importlib.util.module_from_spec(_spec)
sys.modules[_spec.name] = parent
_spec.loader.exec_module(parent)

HistoricalMutation = parent.HistoricalMutation
T = "openpilot/selfdrive/nap/radar_vision_split/tests/test_split.py"
SP = "openpilot/selfdrive/nap/radar_vision_split/split.py"
RD = "openpilot/selfdrive/controls/radard.py"
EXPECTED_COUNT = 9


def _m(name, path, original, replacement, *tests):
  return HistoricalMutation(name=name, source_path=path, original=original, replacement=replacement,
                            test_nodes=tuple(f"{T}::{t}" for t in tests))


MUTATIONS = (
  _m("split-hook-removed", RD,
     b"      tracks = self.split.filter(", b"      _unused = self.split.filter(",
     "test_logged_drive_with_the_fix_releases_the_overhead_track_well_before_the_fcw"),
  _m("split-ignores-gap", SP,
     b"    if not float(track.dRel) + MIN_GAP_M <= x <= MAX_VISION_D_M:\n", b"    if not float(track.dRel) <= x <= MAX_VISION_D_M:\n",
     "test_stopped_car_the_camera_also_sees_is_never_released"),
  _m("split-ignores-stationary", SP,
     b"    if abs(v_track) > MAX_TRACK_SPEED_MS:\n      return False\n", b"",
     "test_moving_track_never_released"),
  _m("split-ignores-camera-speed", SP,
     b"    return float(lead.v[0]) - v_track >= MIN_SPEED_DIFF_MS\n", b"    return True\n",
     "test_camera_lead_that_is_not_faster_is_not_a_split"),
  _m("split-ignores-camera-confidence", SP,
     b"float(lead.prob) < MIN_VISION_PROB", b"False",
     "test_low_camera_confidence_never_releases"),
  _m("split-ignores-camera-lateral", SP,
     b"    if abs(float(lead.y[0])) > MAX_VISION_LAT_M:\n      return False\n", b"",
     "test_camera_lead_far_off_our_path_never_releases"),
  _m("split-no-persist", SP,
     b"      if float(t) - self._since >= PERSIST_S - 1e-6:\n", b"      if True:\n",
     "test_short_disagreement_blip_does_not_release"),
  _m("split-no-clear-hold", SP,
     b"        if float(t) - self._clear_since >= CLEAR_S - 1e-6:\n", b"        if True:\n",
     "test_released_track_stays_out_then_returns_after_the_clear_time"),
  _m("split-param-ignored", SP,
     b"    if not self.enabled or not ready or lead is None:\n", b"    if not ready or lead is None:\n",
     "test_disabled_never_releases"),

)


def main() -> int:
  if len(MUTATIONS) != EXPECTED_COUNT:
    print(f"INVALID: expected {EXPECTED_COUNT} split mutations, found {len(MUTATIONS)}")
    return 1
  with tempfile.TemporaryDirectory(prefix="nap-lc-split-mutation-") as temp_dir:
    temp_root = Path(temp_dir)
    baseline_xml = temp_root / "baseline.xml"
    baseline = parent.run_pytest((T,), baseline_xml)
    if baseline.returncode != 0:
      print("BASELINE FAILED: split tests did not pass")
      print(baseline.stdout)
      return 1
    try:
      baseline_testcases = parent.junit_testcases(baseline_xml)
    except parent.JUnitReportError as exc:
      print(f"BASELINE INVALID: {exc}")
      return 1
    print(f"BASELINE PASS: {len(baseline_testcases)} split tests")

    survivors = []
    for mutation in MUTATIONS:
      source_path = None
      original_source = None
      mutation_result = None
      mutation_error = None
      restored = False
      mutation_xml = temp_root / f"{mutation.name}.xml"
      try:
        source_path, original_source = parent.apply_mutation(mutation)
        mutation_result = parent.run_pytest(mutation.test_nodes, mutation_xml)
      except Exception as exc:  # pragma: no cover - failure reporting path
        mutation_error = exc
      finally:
        if source_path is not None and original_source is not None:
          source_path.write_bytes(original_source)
          restored = source_path.read_bytes() == original_source

      if not restored:
        print(f"INVALID: {mutation.name} source restoration was not byte-identical")
        return 1
      if mutation_error is not None:
        print(f"INVALID: {mutation.name} could not run: {mutation_error}")
        return 1
      if mutation_result is None:
        print(f"INVALID: {mutation.name} produced no pytest result")
        return 1
      try:
        mutation_testcases = parent.junit_testcases(mutation_xml)
      except parent.JUnitReportError as exc:
        print(f"INVALID: {mutation.name} {exc}")
        return 1
      if mutation_result.returncode == 1 and parent.has_only_assertion_failures(mutation_testcases):
        print(f"KILLED: {mutation.name} [{', '.join(mutation.test_nodes)}]")
      elif mutation_result.returncode == 0:
        survivors.append(mutation.name)
        print(f"SURVIVED: {mutation.name} [{', '.join(mutation.test_nodes)}]")
      else:
        print(f"INVALID: {mutation.name} exited without assertion-only test failures "
              + f"(pytest status {mutation_result.returncode})")
        print(mutation_result.stdout)
        return 1

    if survivors:
      print(f"Radar/vision split mutations survived: {', '.join(survivors)}")
      return 1
    print(f"ALL KILLED: {len(MUTATIONS)} split mutations")
    print("RESTORED: every mutated source is byte-identical")
    return 0


if __name__ == "__main__":
  raise SystemExit(main())
