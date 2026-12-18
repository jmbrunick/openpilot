import math
from pathlib import Path

from openpilot.selfdrive.nap.quiet_chimes.quiet_chimes import (
  CRITICAL_MAX,
  COLLISION_EVENT_NAMES,
  DM_CRITICAL_MAX,
  IMMEDIATE_ALERT_IDS,
  DEFAULT_LEVEL,
  PARAM_ENABLED,
  PARAM_LEVEL,
  PRESET_LABELS,
  PRESET_SCALES,
  QUIET_FLOOR,
  QUIET_SCALE,
  QuietChimes,
  WARNING_IMMEDIATE_SYSTEM,
  WARNING_IMMEDIATE_USER,
  WARNING_SOFT,
  collision_alert,
  is_critical,
  level_scale,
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
  def __init__(self, value=True, level=None):
    self.value = value
    self.level = level  # None = unset, so the INT default (Whisper) applies
    self.reads = 0

  def get_bool(self, key):
    assert key == PARAM_ENABLED
    self.reads += 1
    return self.value

  def get(self, key, return_default=False):
    assert key == PARAM_LEVEL
    if self.level is None:
      return DEFAULT_LEVEL if return_default else None
    return self.level


def test_param_name_and_defaults():
  assert PARAM_ENABLED == "NAPQuietChimes"
  assert QUIET_SCALE == 0.35
  assert PARAM_LEVEL == "NAPQuietChimesLevel"
  assert PRESET_SCALES == (0.15, 0.35, 0.55, 0.75)
  assert PRESET_LABELS == ("Ninja", "Whisper", "Polite", "Nag")
  assert DEFAULT_LEVEL == 1
  assert QUIET_FLOOR == 0.05
  qc = QuietChimes(params=FakeParams())
  assert qc.enabled is True


def test_non_critical_scaled_to_default_whisper_35_percent():
  for alert in EVERYDAY:
    assert math.isclose(scale_volume(1.0, alert, True), 0.35)
    assert math.isclose(scale_volume(0.8, alert, True), 0.28)
    assert math.isclose(scale_volume(0.2, alert, True), 0.07)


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
  assert math.isclose(scale_volume(1.0, WARNING_SOFT, True, alert_type=SOFT_DISABLE_TYPE), 0.35)
  assert scale_volume(0.1, WARNING_SOFT, True, alert_type="locationdTemporaryError/softDisable") == QUIET_FLOOR
  # Escalated soft-disable (same CRITICAL_MAX sound as escalated FCW) is quiet only with a known non-collision type
  assert not is_critical(WARNING_SOFT, sound_id=CRITICAL_MAX, alert_type=SOFT_DISABLE_TYPE)
  assert math.isclose(scale_volume(1.0, WARNING_SOFT, True, sound_id=CRITICAL_MAX, alert_type=SOFT_DISABLE_TYPE), 0.35)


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
  assert math.isclose(scale_volume(1.0, "nope", True), 0.35)
  assert math.isclose(scale_volume(1.0, None, True), 0.35)


def test_param_is_read_periodically_not_every_call():
  params = FakeParams(True)
  qc = QuietChimes(params=params, period_s=1.0)
  assert math.isclose(qc.scale(PROMPT, 1.0, now=10.0), 0.35)
  assert params.reads == 1
  assert math.isclose(qc.scale(PROMPT, 1.0, now=10.4), 0.35)
  assert math.isclose(qc.scale(PROMPT, 1.0, now=10.99), 0.35)
  assert params.reads == 1
  params.value = False
  assert math.isclose(qc.scale(PROMPT, 1.0, now=10.99), 0.35)
  assert params.reads == 1
  assert qc.scale(PROMPT, 1.0, now=11.0) == 1.0
  assert params.reads == 2
  params.value = True
  assert qc.scale(PROMPT, 1.0, now=11.5) == 1.0
  assert math.isclose(qc.scale(PROMPT, 1.0, now=12.0), 0.35)
  assert params.reads == 3


def test_scale_forwards_alert_type_and_sound_id():
  params = FakeParams(True)
  qc = QuietChimes(params=params, period_s=1.0)
  assert qc.scale(WARNING_SOFT, 1.0, now=1.0, alert_type=FCW_TYPE) == 1.0
  assert math.isclose(qc.scale(WARNING_SOFT, 1.0, now=1.0, alert_type=SOFT_DISABLE_TYPE), 0.35)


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


PRESETS = ((0, 0.15), (1, 0.35), (2, 0.55), (3, 0.75))


def test_level_scale_maps_each_preset_and_falls_back_to_whisper():
  for level, scale in PRESETS:
    assert level_scale(level) == scale
    assert level_scale(str(level)) == scale
  for bad in (None, "", "loud", -1, 4, 99, True, False):
    assert level_scale(bad) == 0.35, bad


def test_each_preset_scales_everyday_chimes():
  for _, scale in PRESETS:
    for alert in EVERYDAY:
      assert math.isclose(scale_volume(1.0, alert, True, quiet_scale=scale), scale)
      assert math.isclose(scale_volume(0.9, alert, True, quiet_scale=scale), 0.9 * scale)


def test_ninja_floor_keeps_quiet_sounds_barely_audible():
  # 0.2 * 0.15 = 0.03, below the floor, so Ninja still plays at the 0.05 floor
  assert scale_volume(0.2, PROMPT, True, quiet_scale=0.15) == QUIET_FLOOR
  assert scale_volume(0.1, PROMPT, True, quiet_scale=0.15) == QUIET_FLOOR
  # a true zero stays zero on every preset
  for _, scale in PRESETS:
    assert scale_volume(0.0, PROMPT, True, quiet_scale=scale) == 0.0


def test_invalid_quiet_scale_falls_back_to_whisper():
  for bad in (None, "x", 0.0, -0.5, 1.5, math.nan, math.inf):
    assert math.isclose(scale_volume(1.0, PROMPT, True, quiet_scale=bad), 0.35)


def test_critical_alerts_stay_full_volume_on_every_preset():
  for _, scale in PRESETS:
    for alert in IMMEDIATE:
      assert scale_volume(1.0, alert, True, quiet_scale=scale) == 1.0
    assert scale_volume(1.0, WARNING_IMMEDIATE_SYSTEM, True, sound_id=CRITICAL_MAX, quiet_scale=scale) == 1.0
    assert scale_volume(1.0, DM_CRITICAL_MAX, True, quiet_scale=scale) == 1.0
    for typ in ("fcw/permanent", "aeb/permanent", "stockAeb/permanent", "stockFcw/permanent"):
      assert scale_volume(1.0, WARNING_SOFT, True, alert_type=typ, quiet_scale=scale) == 1.0
    assert scale_volume(1.0, WARNING_SOFT, True, quiet_scale=scale) == 1.0  # unclassified warningSoft fails safe
    # Off path is unchanged on every preset
    assert scale_volume(1.0, PROMPT, False, quiet_scale=scale) == 1.0


def test_quiet_chimes_reads_level_param():
  for level, scale in PRESETS:
    qc = QuietChimes(params=FakeParams(True, level=level))
    assert math.isclose(qc.scale(PROMPT, 1.0, now=1.0), scale)
    assert qc.scale_factor == scale
    for alert in IMMEDIATE:
      assert qc.scale(alert, 1.0, now=1.0) == 1.0
    assert qc.scale(WARNING_SOFT, 1.0, now=1.0, alert_type=FCW_TYPE) == 1.0


def test_quiet_chimes_unset_or_invalid_level_uses_whisper():
  for level in (None, "", "loud", -1, 4, "9"):
    qc = QuietChimes(params=FakeParams(True, level=level))
    assert math.isclose(qc.scale(PROMPT, 1.0, now=1.0), 0.35), level


def test_quiet_chimes_level_change_picked_up_on_next_periodic_read():
  params = FakeParams(True, level=0)
  qc = QuietChimes(params=params, period_s=1.0)
  assert math.isclose(qc.scale(PROMPT, 1.0, now=10.0), 0.15)
  params.level = 3
  assert math.isclose(qc.scale(PROMPT, 1.0, now=10.5), 0.15)
  assert math.isclose(qc.scale(PROMPT, 1.0, now=11.0), 0.75)


def test_level_param_and_preset_row_wired_into_settings():
  repo = Path(__file__).resolve().parents[5]
  keys = (repo / "openpilot/common/nap_params_keys.h").read_text()
  assert '{"NAPQuietChimesLevel", {PERSISTENT, INT, "1"}}' in keys
  content = (repo / "openpilot/selfdrive/ui/layouts/settings/nap_content.py").read_text()
  assert 'NAP_QUIET_CHIMES_LEVEL = "NAPQuietChimesLevel"' in content
  assert 'QUIET_CHIMES_LEVEL_LABELS = ["Ninja", "Whisper", "Polite", "Nag"]' in content
  for pct in ("15%", "35%", "55%", "75%"):
    assert pct in content
  assert "30%" not in content.split("QUIET_CHIMES_DESCRIPTION")[1].split("SCREEN_MUTING_DESCRIPTION")[0]
  tici = (repo / "openpilot/selfdrive/ui/layouts/settings/driving_mannerisms.py").read_text()
  quiet_at = tici.index("self._all_items.append(self._quiet_chimes)\n")
  level_at = tici.index("self._all_items.append(self._quiet_chimes_level)")
  muting_at = tici.index("self._all_items.append(self._screen_muting)")
  assert quiet_at < level_at < muting_at
  assert "buttons=QUIET_CHIMES_LEVEL_LABELS" in tici
  assert "self._quiet_chimes_level.set_visible(lambda: self._params.get_bool(NAP_QUIET_CHIMES))" in tici
  mici = (repo / "openpilot/selfdrive/ui/mici/layouts/settings/driving_mannerisms.py").read_text()
  assert "NAP_QUIET_CHIMES_LEVEL" in mici
  assert "quiet_chimes_level.set_visible(lambda: self._params.get_bool(NAP_QUIET_CHIMES))" in mici
