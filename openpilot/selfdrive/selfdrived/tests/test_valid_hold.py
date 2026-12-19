"""One-frame valid=False blips (modeld skipped a frame) must not raise commIssue / locationdTemporaryError."""
from pathlib import Path

from openpilot.selfdrive.selfdrived.housekeeping_comm import classify_comm_issue
from openpilot.selfdrive.selfdrived.valid_hold import VALID_HOLD_S, InvalidHold

DT = 0.01
SELFDRIVED = (Path(__file__).resolve().parents[1] / "selfdrived.py").read_text()


def _run(hold, pattern):
  """pattern: list of (seconds, all_valid). Returns the first time commIssue would fire, or None."""
  t = 0.0
  for dur, valid in pattern:
    for _ in range(round(dur / DT)):
      ok = not hold.update(not valid, t)
      kind = classify_comm_issue(all_alive=True, all_freq_ok=True, all_valid=ok, housekeeping_silent=[])
      if kind is not None:
        return t
      t += DT
  return None


def test_hold_needs_a_continuous_run():
  h = InvalidHold(1.0)
  assert not h.update(True, 0.0)
  assert not h.update(True, 0.99)
  assert h.update(True, 1.0)
  assert not h.update(False, 1.1)       # cleared: timer resets
  assert not h.update(True, 1.2)
  assert not h.update(True, 2.1)
  assert h.update(True, 2.2)


def test_dec5_5_05_blip_is_swallowed():
  # route 00000044: locationd inputsOK False for ~0.2 s
  assert _run(InvalidHold(), [(5.0, True), (0.2, False), (5.0, True)]) is None


def test_dec5_5_10_cascade_is_swallowed():
  # invalid flags rippled for ~0.5 s across extrinsics/params/lagd/torqued/dmonitoringd/driverAssistance
  assert _run(InvalidHold(), [(5.0, True), (0.5, False), (5.0, True)]) is None


def test_repeated_blips_do_not_add_up():
  assert _run(InvalidHold(), [(1.0, True), (0.6, False), (0.3, True)] * 20) is None


def test_a_real_invalid_still_alerts_after_the_hold():
  t = _run(InvalidHold(), [(2.0, True), (5.0, False)])
  assert t is not None
  assert 2.0 + VALID_HOLD_S - 0.02 <= t <= 2.0 + VALID_HOLD_S + 0.02


def test_not_alive_and_low_frequency_are_never_held():
  assert classify_comm_issue(all_alive=False, all_freq_ok=True, all_valid=True, housekeeping_silent=[]) == "commIssue"
  assert classify_comm_issue(all_alive=True, all_freq_ok=False, all_valid=True, housekeeping_silent=[]) == "commIssueAvgFreq"
  assert classify_comm_issue(all_alive=True, all_freq_ok=True, all_valid=True, housekeeping_silent=["deviceState"]) == "commIssue"


def test_selfdrived_is_wired_to_the_holds():
  assert "self._valid_hold = InvalidHold()" in SELFDRIVED
  assert "self._locationd_hold = InvalidHold()" in SELFDRIVED
  # the valid timer runs every cycle (before the no_system_errors gate), and only all_valid is held
  i_upd = SELFDRIVED.index("valid_ok = not self._valid_hold.update(not self.sm.all_valid()")
  i_gate = SELFDRIVED.index("if no_system_errors and not big_model_settling:")
  assert i_upd < i_gate
  assert "all_alive=self.sm.all_alive()," in SELFDRIVED
  assert "all_freq_ok=self.sm.all_freq_ok()," in SELFDRIVED
  assert "all_valid=valid_ok," in SELFDRIVED
  assert "self._locationd_hold.update(bool(locationd_bad), self.sm.frame * DT_CTRL)" in SELFDRIVED
