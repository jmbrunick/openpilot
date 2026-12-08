"""NAP lane-change fade hold mutations (selfdrive/nap/lc_fade_hold) for the Tesla Pre-AP gate.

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
T = "openpilot/selfdrive/nap/lc_fade_hold/tests/test_fade_hold.py"
FH = "openpilot/selfdrive/nap/lc_fade_hold/fade_hold.py"
DH = "openpilot/selfdrive/controls/lib/desire_helper.py"
EXPECTED_COUNT = 10


def _m(name, path, original, replacement, *tests):
  return HistoricalMutation(name=name, source_path=path, original=original, replacement=replacement,
                            test_nodes=tuple(f"{T}::{t}" for t in tests))


MUTATIONS = (
  _m("fade-hold-hook-removed", DH,
     b"(self.target.low_confidence and not fade_hold)", b"self.target.low_confidence",
     "test_fade_events_are_held_past_the_old_cancel"),
  _m("fade-hold-ignores-min-move", FH,
     b"\n                        and self.moved_m >= HOLD_MIN_MOVE_M - 1e-9 and", b"\n                        and",
     "test_fade_after_1m_is_held_and_fade_before_is_cancelled_at_1s"),
  _m("fade-hold-no-ceiling", FH,
     b" and target.age_s < HOLD_CEILING_S)", b")",
     "test_hold_ends_at_the_six_second_ceiling_if_lines_never_return"),
  _m("fade-hold-ignores-lat-drop", FH,
     b"      self._lat_ok = False\n", b"      pass\n",
     "test_lat_drop_since_lock_means_no_hold"),
  _m("fade-hold-ignores-opposing-torque", FH,
     b"      self._opposed = True\n", b"      pass\n",
     "test_any_opposing_torque_since_lock_means_no_hold"),
  _m("fade-hold-no-faint-line-follow", FH,
     b"      target.line_y = self._soft_y\n", b"      pass\n",
     "test_dec05_1830_hold_reaches_within_a_metre_of_the_line",
     "test_hold_through_the_crossing_follows_the_crossed_line_on_every_logged_change"),
  _m("fade-hold-faint-line-gate-removed", FH,
     b"      if abs(near - self._soft_y) <= SOFT_GATE_M:\n", b"      if True:\n",
     "test_a_faint_line_jump_past_the_gate_is_not_followed"),
  _m("fade-hold-param-ignored", FH,
     b"self.holding = bool(self.enabled and ", b"self.holding = bool(True and ",
     "test_disabled_is_identical_to_the_original_cancel",
     "test_successes_and_early_reversals_are_frame_identical"),
  _m("fade-hold-repulse-guard-removed", DH,
     b"pulse_gap = self._update_locked(suspended) and not self._fade_hold.blocks_repulse\n",
     b"pulse_gap = self._update_locked(suspended)\n",
     "test_no_repulse_inside_a_hold_once_the_car_has_crossed",
     "test_no_repulse_inside_a_hold_when_the_faint_line_is_lost"),
  _m("fade-hold-repulse-guard-ignores-stale-line", FH,
     b"    return self._target.crossed or self._soft_stale_s > SOFT_FRESH_S + 1e-9\n",
     b"    return self._target.crossed\n",
     "test_no_repulse_inside_a_hold_when_the_faint_line_is_lost"),
)


def main() -> int:
  if len(MUTATIONS) != EXPECTED_COUNT:
    print(f"INVALID: expected {EXPECTED_COUNT} fade-hold mutations, found {len(MUTATIONS)}")
    return 1
  with tempfile.TemporaryDirectory(prefix="nap-lc-fade-hold-mutation-") as temp_dir:
    temp_root = Path(temp_dir)
    baseline_xml = temp_root / "baseline.xml"
    baseline = parent.run_pytest((T,), baseline_xml)
    if baseline.returncode != 0:
      print("BASELINE FAILED: fade-hold tests did not pass")
      print(baseline.stdout)
      return 1
    try:
      baseline_testcases = parent.junit_testcases(baseline_xml)
    except parent.JUnitReportError as exc:
      print(f"BASELINE INVALID: {exc}")
      return 1
    print(f"BASELINE PASS: {len(baseline_testcases)} fade-hold tests")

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
      print(f"Fade-hold mutations survived: {', '.join(survivors)}")
      return 1
    print(f"ALL KILLED: {len(MUTATIONS)} fade-hold mutations")
    print("RESTORED: every mutated source is byte-identical")
    return 0


if __name__ == "__main__":
  raise SystemExit(main())
