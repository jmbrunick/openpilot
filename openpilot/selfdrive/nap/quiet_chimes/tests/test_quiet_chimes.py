import math
from pathlib import Path

from openpilot.selfdrive.nap.quiet_chimes.quiet_chimes import (
  CRITICAL_MAX,
  COLLISION_EVENT_NAMES,
  DM_CRITICAL_MAX,
  IMMEDIATE_ALERT_IDS,
  PARAM_ENABLED,
  QUIET_FLOOR,
  QUIET_SCALE,
  QuietChimes,
  WARNING_IMMEDIATE_SYSTEM,
  WARNING_IMMEDIATE_USER,
  WARNING_SOFT,
  collision_alert,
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
IMMEDIATE = (WARNING_IMMEDIATE_SYSTEM, WARNING_IMMEDIATE_USER)
SOFT_DISABLE_TYPE = "commIssue/softDisable"
FCW_TYPE = "fcw/permanent"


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
  qc = QuietChimes(params=FakeParams())
  assert qc.enabled is True


def test_non_critical_scaled_to_30_percent():
  for alert in EVERYDAY:
    assert math.isclose(scale_volume(1.0, alert, True), 0.30)
    assert math.isclose(scale_volume(0.8, alert, True), 0.24)
    assert math.isclose(scale_volume(0.2, alert, True), 0.06)


def test_floor_keeps_quiet_sounds_audible():
  assert scale_volume(0.1, PROMPT, True) == QUIET_FLOOR
  assert scale_volume(0.01, PROMPT, True) == QUIET_FLOOR


def test_zero_and_invalid_volume():
  assert scale_volume(0.0, PROMPT, True) == 0.0
  assert scale_volume(None, PROMPT, True) == 0.0
  assert scale_volume("bad", PROMPT, True) == 0.0
  assert scale_volume(math.nan, PROMPT, True) == 0.0
  assert scale_volume(math.inf, PROMPT, True) == 0.0
  assert scale_volume(-0.2, PROMPT, True) == -0.2


def test_take_control_immediately_stays_full_volume():
  for alert in IMMEDIATE:
    assert is_critical(alert)
    assert scale_volume(1.0, alert, True) == 1.0
    assert scale_volume(0.42, alert, True) == 0.42
    assert scale_volume(0.1, alert, True) == 0.1
  # Escalated max sounds of those immediate warnings
  assert is_critical(WARNING_IMMEDIATE_SYSTEM, sound_id=CRITICAL_MAX)
  assert scale_volume(1.0, WARNING_IMMEDIATE_SYSTEM, True, sound_id=CRITICAL_MAX) == 1.0
  assert is_critical(WARNING_IMMEDIATE_USER, sound_id=DM_CRITICAL_MAX)
  assert scale_volume(1.0, WARNING_IMMEDIATE_USER, True, sound_id=DM_CRITICAL_MAX) == 1.0
  assert is_critical(DM_CRITICAL_MAX)
  assert scale_volume(1.0, DM_CRITICAL_MAX, True) == 1.0


def test_fcw_and_collision_alerts_stay_full_volume():
  for typ in ("fcw/permanent", "aeb/permanent", "stockAeb/permanent", "stockFcw/permanent", "fcw/warning"):
    assert collision_alert(typ)
    assert is_critical(WARNING_SOFT, alert_type=typ)
    assert scale_volume(1.0, WARNING_SOFT, True, alert_type=typ) == 1.0
    # FCW uses warningSoft, which can later escalate to CRITICAL_MAX
    assert is_critical(WARNING_SOFT, sound_id=CRITICAL_MAX, alert_type=typ)
    assert scale_volume(1.0, WARNING_SOFT, True, sound_id=CRITICAL_MAX, alert_type=typ) == 1.0
  assert COLLISION_EVENT_NAMES == frozenset({"fcw", "aeb", "stockAeb", "stockFcw"})
  assert not collision_alert("commIssue/softDisable")
  assert not collision_alert("fcwSomething/permanent")  # only the event name, not a prefix of another name
  assert not collision_alert("")


def test_other_soft_disable_is_quieted_when_type_is_known():
  assert not is_critical(WARNING_SOFT, alert_type=SOFT_DISABLE_TYPE)
  assert math.isclose(scale_volume(1.0, WARNING_SOFT, True, alert_type=SOFT_DISABLE_TYPE), 0.30)
  assert scale_volume(0.1, WARNING_SOFT, True, alert_type="locationdTemporaryError/softDisable") == QUIET_FLOOR
  # Escalated soft-disable (same CRITICAL_MAX sound as escalated FCW) is quiet only with a known non-collision type
  assert not is_critical(WARNING_SOFT, sound_id=CRITICAL_MAX, alert_type=SOFT_DISABLE_TYPE)
  assert math.isclose(scale_volume(1.0, WARNING_SOFT, True, sound_id=CRITICAL_MAX, alert_type=SOFT_DISABLE_TYPE), 0.30)


def test_unclassified_warning_soft_stays_loud():
  # warningSoft is shared by FCW and soft-disable. With no alert type we cannot tell them apart, so fail safe.
  assert is_critical(WARNING_SOFT)
  assert scale_volume(1.0, WARNING_SOFT, True) == 1.0
  assert is_critical(WARNING_SOFT, sound_id=CRITICAL_MAX)
  assert scale_volume(1.0, WARNING_SOFT, True, sound_id=CRITICAL_MAX) == 1.0
  assert is_critical(CRITICAL_MAX)
  assert scale_volume(1.0, CRITICAL_MAX, True) == 1.0


def test_disabled_leaves_volume_unchanged():
  assert scale_volume(1.0, PROMPT, False) == 1.0
  assert scale_volume(0.1, PROMPT, False) == 0.1
  assert scale_volume(1.0, WARNING_SOFT, False, alert_type=SOFT_DISABLE_TYPE) == 1.0
  assert scale_volume(1.0, WARNING_IMMEDIATE_SYSTEM, False) == 1.0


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
  assert math.isclose(qc.scale(PROMPT, 1.0, now=10.4), 0.30)
  assert math.isclose(qc.scale(PROMPT, 1.0, now=10.99), 0.30)
  assert params.reads == 1
  params.value = False
  assert math.isclose(qc.scale(PROMPT, 1.0, now=10.99), 0.30)
  assert params.reads == 1
  assert qc.scale(PROMPT, 1.0, now=11.0) == 1.0
  assert params.reads == 2
  params.value = True
  assert qc.scale(PROMPT, 1.0, now=11.5) == 1.0
  assert math.isclose(qc.scale(PROMPT, 1.0, now=12.0), 0.30)
  assert params.reads == 3


def test_scale_forwards_alert_type_and_sound_id():
  params = FakeParams(True)
  qc = QuietChimes(params=params, period_s=1.0)
  assert qc.scale(WARNING_SOFT, 1.0, now=1.0, alert_type=FCW_TYPE) == 1.0
  assert math.isclose(qc.scale(WARNING_SOFT, 1.0, now=1.0, alert_type=SOFT_DISABLE_TYPE), 0.30)


def test_immediate_and_collision_ids_match_capnp_and_soundd():
  repo = Path(__file__).resolve().parents[5]
  capnp = (repo / "openpilot/cereal/log.capnp").read_text()
  assert "warningSoft @4;" in capnp
  assert "warningImmediateSystem @5;" in capnp
  assert "warningImmediateUser @11;" in capnp
  assert "fcw @65;" in capnp
  assert "aeb @92;" in capnp
  assert "stockAeb @52;" in capnp
  assert "stockFcw @59;" in capnp
  soundd = (repo / "openpilot/selfdrive/ui/soundd.py").read_text()
  assert "CRITICAL_MAX = -1" in soundd
  assert "DM_CRITICAL_MAX = -2" in soundd
  # Hook passes alertType so FCW can be told apart from other warningSoft
  assert "alertType" in soundd
  assert IMMEDIATE_ALERT_IDS == frozenset({WARNING_IMMEDIATE_SYSTEM, WARNING_IMMEDIATE_USER})
  assert WARNING_SOFT not in IMMEDIATE_ALERT_IDS


def test_wired_into_settings_params_soundd_and_ci():
  repo = Path(__file__).resolve().parents[5]
  keys = (repo / "openpilot/common/nap_params_keys.h").read_text()
  assert '{"NAPQuietChimes", {PERSISTENT, BOOL, "1"}}' in keys
  content = (repo / "openpilot/selfdrive/ui/layouts/settings/nap_content.py").read_text()
  assert 'NAP_QUIET_CHIMES = "NAPQuietChimes"' in content
  assert "Joe Mode" in content
  assert "collision" in content.lower() or "Brake" in content
  tici = (repo / "openpilot/selfdrive/ui/layouts/settings/driving_mannerisms.py").read_text()
  assert '"Quiet Chimes"' in tici and "NAP_QUIET_CHIMES" in tici
  mici = (repo / "openpilot/selfdrive/ui/mici/layouts/settings/driving_mannerisms.py").read_text()
  assert "NAP_QUIET_CHIMES" in mici
  soundd = (repo / "openpilot/selfdrive/ui/soundd.py").read_text()
  assert "self._quiet_chimes.scale(" in soundd
  callback = soundd.split("def callback(")[1].split("def update_alert(")[0]
  assert "_quiet_chimes" not in callback
  yaml = (repo / ".github/workflows/tests.yaml").read_text()
  assert "openpilot/selfdrive/nap/quiet_chimes/tests/test_quiet_chimes.py" in yaml
