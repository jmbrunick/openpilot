"""NAP lane-change early reversal mutations (selfdrive/nap/lc_early_reversal) for the Tesla Pre-AP gate.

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
T = "openpilot/selfdrive/nap/lc_early_reversal/tests/test_early_reversal.py"
ER = "openpilot/selfdrive/nap/lc_early_reversal/early_reversal.py"
AL = "openpilot/selfdrive/nap/lc_early_reversal/alert.py"
DH = "openpilot/selfdrive/controls/lib/desire_helper.py"
SD = "openpilot/selfdrive/selfdrived/selfdrived.py"
EXPECTED_COUNT = 12


def _m(name, path, original, replacement, *tests):
  return HistoricalMutation(name=name, source_path=path, original=original, replacement=replacement,
                            test_nodes=tuple(f"{T}::{t}" for t in tests))


MUTATIONS = (
  _m("reversal-hook-removed", DH,
     b"    self._early_reversal.step(self, carstate, lateral_active, engaged, model, offsets, torque_nm)\n", b"",
     "test_logged_early_reversals_end_about_1s_after_the_start"),
  _m("reversal-no-sustain", ER,
     b"      if self._run >= REVERSAL_SUSTAIN_S - 1e-9:\n", b"      if self._run > 0.0:\n",
     "test_away_curvature_must_last_0p3s"),
  _m("reversal-no-min-lc-time", ER,
     b" and self._age >= MIN_LC_S - 1e-9", b"",
     "test_not_in_the_first_half_second"),
  _m("reversal-ignores-progress", ER,
     b"              and self.moved_m < MAX_PROGRESS_M and", b"              and",
     "test_not_once_the_car_is_half_a_metre_over"),
  _m("reversal-absolute-sign-not-road-relative", ER,
     b"toward - base < -REVERSAL_K", b"toward < -REVERSAL_K",
     "test_measured_against_the_road_curve_not_zero"),
  _m("reversal-ignores-lat", ER,
     b"toward is not None and lateral_active and", b"toward is not None and",
     "test_not_while_lat_is_down"),
  _m("reversal-no-notice", ER,
     b"        dh.signals_remaining = CANCEL_NOTICE_SIGNAL\n", b"        pass\n",
     "test_abort_is_clean_notice_lasts_2s_and_blinker_released",
     "test_logged_early_reversals_end_about_1s_after_the_start"),
  _m("reversal-retry-ignores-lamp", ER,
     b"    if not (lamp and not other and engaged", b"    if not (True and not other and engaged",
     "test_no_retry_without_a_clean_signal"),
  _m("reversal-retry-ignores-held-stalk", ER,
     b" and int(carstate.turnSignalStalkState) == 0\n", b"\n",
     "test_no_retry_without_a_clean_signal"),
  _m("reversal-retries-forever", ER,
     b"    if self._is_retry:\n      self._retry_s = -1.0\n", b"    if False:\n      self._retry_s = -1.0\n",
     "test_second_reversal_ends_it_for_good"),
  _m("reversal-alert-not-raised", SD,
     b"    elif early_reversal_notice(self.sm['modelV2'].meta):\n", b"    elif False:\n",
     "test_hooks_and_param"),
  _m("reversal-alert-text-dropped", AL,
     b"        return CANCELLED_ALERT\n", b"        pass\n",
     "test_cancel_alert_text_and_stock_text"),
)


def main() -> int:
  if len(MUTATIONS) != EXPECTED_COUNT:
    print(f"INVALID: expected {EXPECTED_COUNT} early-reversal mutations, found {len(MUTATIONS)}")
    return 1
  with tempfile.TemporaryDirectory(prefix="nap-lc-early-reversal-mutation-") as temp_dir:
    temp_root = Path(temp_dir)
    baseline_xml = temp_root / "baseline.xml"
    baseline = parent.run_pytest((T,), baseline_xml)
    if baseline.returncode != 0:
      print("BASELINE FAILED: early-reversal tests did not pass")
      print(baseline.stdout)
      return 1
    try:
      baseline_testcases = parent.junit_testcases(baseline_xml)
    except parent.JUnitReportError as exc:
      print(f"BASELINE INVALID: {exc}")
      return 1
    print(f"BASELINE PASS: {len(baseline_testcases)} early-reversal tests")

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
      print(f"Early-reversal mutations survived: {', '.join(survivors)}")
      return 1
    print(f"ALL KILLED: {len(MUTATIONS)} early-reversal mutations")
    print("RESTORED: every mutated source is byte-identical")
    return 0


if __name__ == "__main__":
  raise SystemExit(main())
