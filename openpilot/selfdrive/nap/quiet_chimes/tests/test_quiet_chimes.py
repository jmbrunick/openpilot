import math
from pathlib import Path

from openpilot.selfdrive.nap.quiet_chimes.quiet_chimes import (
  CRITICAL_ALERT_IDS,
  CRITICAL_MAX,
  DM_CRITICAL_MAX,
  PARAM_ENABLED,
  QUIET_FLOOR,
  QUIET_SCALE,
  QuietChimes,
  WARNING_IMMEDIATE_SYSTEM,
  WARNING_IMMEDIATE_USER,
  WARNING_SOFT,
  is_critical,
  scale_volume,
)

# Everyday sounds (AudibleAlert / NAP chime ids)
ENGAGE = 1
PROMPT = 6
PROMPT_DISTRACTED = 8
PRE_ALERT = 9
OBSTACLE_CHIME_ID = -113
STOPLIGHT_CHIME_ID = -201
EVERYDAY = (ENGAGE, PROMPT, PROMPT_DISTRACTED, PRE_ALERT, OBSTACLE_CHIME_ID, STOPLIGHT_CHIME_ID)
CRITICAL = (WARNING_SOFT, WARNING_IMMEDIATE_SYSTEM, WARNING_IMMEDIATE_USER, CRITICAL_MAX, DM_CRITICAL_MAX)


class FakeParams:
  def __init__(self, value=True):
    self.value = value
    self.reads = 0

  def get_bool(self, key):
    assert key == PARAM_ENABLED
    self.reads += 1
    return self.value


def test_param_name_and_defaults():
  assert PARAM_ENABLED == "NAPQuietChimes"
  assert QUIET_SCALE == 0.30
  assert QUIET_FLOOR == 0.05
  # Default On, same as the other ev-alpha experiments.
  qc = QuietChimes(params=FakeParams())
  assert qc.enabled is True


def test_non_critical_scaled_to_30_percent():
  for alert in EVERYDAY:
    assert math.isclose(scale_volume(1.0, alert, True), 0.30)
    assert math.isclose(scale_volume(0.8, alert, True), 0.24)
    # 0.2 * 0.3 = 0.06, above the floor
    assert math.isclose(scale_volume(0.2, alert, True), 0.06)


def test_floor_keeps_quiet_sounds_audible():
  # 0.1 * 0.3 = 0.03 would be below the floor
  assert scale_volume(0.1, PROMPT, True) == QUIET_FLOOR
  assert scale_volume(0.01, PROMPT, True) == QUIET_FLOOR


def test_zero_and_invalid_volume():
  assert scale_volume(0.0, PROMPT, True) == 0.0
  assert scale_volume(None, PROMPT, True) == 0.0
  assert scale_volume("bad", PROMPT, True) == 0.0
  assert scale_volume(math.nan, PROMPT, True) == 0.0
  assert scale_volume(math.inf, PROMPT, True) == 0.0
  # Negative input is not a playing sound; do not invent a floor.
  assert scale_volume(-0.2, PROMPT, True) == -0.2


def test_critical_alerts_stay_full_volume():
  for alert in CRITICAL:
    assert is_critical(alert)
    assert scale_volume(1.0, alert, True) == 1.0
    assert scale_volume(0.42, alert, True) == 0.42
    assert scale_volume(0.1, alert, True) == 0.1


def test_disabled_leaves_volume_unchanged():
  assert scale_volume(1.0, PROMPT, False) == 1.0
  assert scale_volume(0.1, PROMPT, False) == 0.1
  assert scale_volume(1.0, WARNING_SOFT, False) == 1.0


def test_unknown_alert_is_not_critical_and_is_quieted():
  assert not is_critical(PROMPT)
  assert not is_critical("nope")
  assert not is_critical(None)
  assert math.isclose(scale_volume(1.0, "nope", True), 0.30)
  assert math.isclose(scale_volume(1.0, None, True), 0.30)


def test_param_is_read_periodically_not_every_call():
  params = FakeParams(True)
  qc = QuietChimes(params=params, period_s=1.0)
  assert math.isclose(qc.scale(PROMPT, 1.0, now=10.0), 0.30)
  assert params.reads == 1
  # Same period: no reread
  assert math.isclose(qc.scale(PROMPT, 1.0, now=10.4), 0.30)
  assert math.isclose(qc.scale(PROMPT, 1.0, now=10.99), 0.30)
  assert params.reads == 1
  # Flip the toggle; it is picked up only after the period
  params.value = False
  assert math.isclose(qc.scale(PROMPT, 1.0, now=10.99), 0.30)
  assert params.reads == 1
  assert qc.scale(PROMPT, 1.0, now=11.0) == 1.0
  assert params.reads == 2
  # And back on at the next period
  params.value = True
  assert qc.scale(PROMPT, 1.0, now=11.5) == 1.0
  assert math.isclose(qc.scale(PROMPT, 1.0, now=12.0), 0.30)
  assert params.reads == 3


def test_critical_ids_match_capnp_and_soundd():
  """Pin the numeric ids to cereal and soundd so a rename cannot silently drop the exemption."""
  repo = Path(__file__).resolve().parents[5]
  capnp = (repo / "openpilot/cereal/log.capnp").read_text()
  assert "warningSoft @4;" in capnp
  assert "warningImmediateSystem @5;" in capnp
  assert "warningImmediateUser @11;" in capnp
  soundd = (repo / "openpilot/selfdrive/ui/soundd.py").read_text()
  assert "CRITICAL_MAX = -1" in soundd
  assert "DM_CRITICAL_MAX = -2" in soundd
  assert CRITICAL_ALERT_IDS == frozenset({
    WARNING_SOFT, WARNING_IMMEDIATE_SYSTEM, WARNING_IMMEDIATE_USER, CRITICAL_MAX, DM_CRITICAL_MAX,
  })


def test_wired_into_settings_params_soundd_and_ci():
  repo = Path(__file__).resolve().parents[5]
  keys = (repo / "openpilot/common/nap_params_keys.h").read_text()
  assert '{"NAPQuietChimes", {PERSISTENT, BOOL, "1"}}' in keys
  content = (repo / "openpilot/selfdrive/ui/layouts/settings/nap_content.py").read_text()
  assert 'NAP_QUIET_CHIMES = "NAPQuietChimes"' in content
  assert "Joe Mode" in content
  tici = (repo / "openpilot/selfdrive/ui/layouts/settings/driving_mannerisms.py").read_text()
  assert '"Quiet Chimes"' in tici and "NAP_QUIET_CHIMES" in tici
  mici = (repo / "openpilot/selfdrive/ui/mici/layouts/settings/driving_mannerisms.py").read_text()
  assert "NAP_QUIET_CHIMES" in mici
  soundd = (repo / "openpilot/selfdrive/ui/soundd.py").read_text()
  assert "self._quiet_chimes.scale(" in soundd
  # Hook lives in the 20 Hz loop, not the audio callback.
  callback = soundd.split("def callback(")[1].split("def update_alert(")[0]
  assert "_quiet_chimes" not in callback
  yaml = (repo / ".github/workflows/tests.yaml").read_text()
  assert "openpilot/selfdrive/nap/quiet_chimes/tests/test_quiet_chimes.py" in yaml
