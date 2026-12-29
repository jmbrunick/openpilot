"""Vision Check: suppresses distraction alerts, leaves sleep warnings alone."""
from openpilot.common.realtime import DT_DMON
from openpilot.selfdrive.monitoring.nap_vision_check import (
  bind_vision_check,
)
from openpilot.selfdrive.monitoring.policy import DRIVER_MONITOR_SETTINGS, DriverMonitoring
from openpilot.selfdrive.monitoring.test_monitoring import (
  TEST_TIMESPAN,
  always_distracted,
  always_false,
  always_true,
  make_msg,
  msg_ATTENTIVE_UNCERTAIN,
  msg_DISTRACTED,
  msg_NO_FACE_DETECTED,
)

dm_settings = DRIVER_MONITOR_SETTINGS()
DISTRACTED_SECONDS_TO_RED = dm_settings._VISION_POLICY_ALERT_3_TIMEOUT + 1


def _run(msgs, interaction, engaged, lowspeed, *, enabled, rng_seed=0):
  DM = DriverMonitoring()
  bind_vision_check(DM, enabled=enabled, rng_seed=rng_seed)
  alert_lvls = []
  sleep_alert_frames = []
  for idx in range(len(msgs)):
    DM._update_states(msgs[idx], [0, 0, 0], 0, engaged[idx], lowspeed[idx])
    DM._update_events(interaction[idx], engaged[idx], lowspeed[idx], 0)
    alert_lvls.append(DM.alert_level)
    if DM.always_on_sleep_filter.warning:
      sleep_alert_frames.append(idx)
  return alert_lvls, DM, sleep_alert_frames


def test_on_suppresses_distraction_alerts():
  """On and engaged: the 1–3 s looking-path wipe stops distracted escalation."""
  # Seed 0 fires at 1.0 + (1-random())*2, well before the 5 s orange / 11 s red.
  levels, _dm, _ = _run(always_distracted, always_false, always_true, always_false,
                       enabled=True, rng_seed=0)
  # Cadence can restart after a full recover, so awareness may be mid-drain
  # at the end of the run. Orange (alert 2) and red (alert 3) must never fire.
  after_first_fire = int(3.0 / DT_DMON)
  assert after_first_fire < len(levels)
  assert max(levels) < 2
  assert levels[after_first_fire:].count(0) > len(levels[after_first_fire:]) * 0.5


def test_off_equals_upstream_behavior():
  """Off matches comma's stock distracted-alert timing."""
  levels, d_status, _ = _run(always_distracted, always_false, always_true, always_false,
                             enabled=False)
  s = d_status.settings
  assert levels[int(s._VISION_POLICY_ALERT_1_TIMEOUT / 2 / DT_DMON)] == 0
  assert levels[int((s._VISION_POLICY_ALERT_1_TIMEOUT +
                     (s._VISION_POLICY_ALERT_2_TIMEOUT - s._VISION_POLICY_ALERT_1_TIMEOUT) / 2) / DT_DMON)] == 1
  assert levels[int((s._VISION_POLICY_ALERT_2_TIMEOUT +
                     (s._VISION_POLICY_ALERT_3_TIMEOUT - s._VISION_POLICY_ALERT_2_TIMEOUT) / 2) / DT_DMON)] == 2
  assert levels[int((s._VISION_POLICY_ALERT_3_TIMEOUT +
                     (TEST_TIMESPAN - 10 - s._VISION_POLICY_ALERT_3_TIMEOUT) / 2) / DT_DMON)] == 3


def test_sleep_warnings_still_fire_when_on():
  """Sleep warnings still fire with Vision Check on; sleepProb is left alone."""
  sleep = make_msg(True)
  sleep.leftDriverData.sleepProb = .9
  frames = 401
  engaged = [True] * frames
  levels, dm, sleep_frames = _run([sleep] * frames, always_false, engaged, always_false,
                                  enabled=True, rng_seed=0)
  assert abs(dm.sleep_prob - .9) < 1e-6
  assert 200 in sleep_frames
  msg = dm.get_state_packet().driverMonitoringState
  # A warning was issued on a prior frame; the packet still carries sleep state.
  assert msg.visionPolicyState.distractedTypes.sleep is True
  # SL now steps aside, so the engaged escalation runs to red like stock.
  assert max(levels) == 3
  # The always-on sleep filter kept counting on the stock path.
  assert dm.always_on_sleep_filter.frames > 0
  assert dm.always_on_sleep_filter.warning_count >= 1


def test_sleep_warnings_match_stock_when_not_engaged():
  """Not engaged: Vision Check is idle, so sleep timing matches stock."""
  sleep = make_msg(True)
  sleep.leftDriverData.sleepProb = .9
  frames = 401
  inactive = [False] * frames
  _, _, on_frames = _run([sleep] * frames, inactive, inactive, inactive, enabled=True)
  _, _, off_frames = _run([sleep] * frames, inactive, inactive, inactive, enabled=False)
  assert on_frames == off_frames == [200]


def _trace(msgs, *, enabled, rng_seed=0, engaged=True):
  """Engaged run that also records awareness and whether Vision Check is holding."""
  DM = DriverMonitoring()
  vc = bind_vision_check(DM, enabled=enabled, rng_seed=rng_seed)
  levels, awareness, holding, sleep_frames = [], [], [], []
  for idx, msg in enumerate(msgs):
    DM._update_states(msg, [0, 0, 0], 0, engaged, False)
    DM._update_events(False, engaged, False, 0)
    levels.append(DM.alert_level)
    awareness.append(DM.awareness)
    holding.append(vc._holding)
    if DM.always_on_sleep_filter.warning:
      sleep_frames.append(idx)
  return levels, awareness, holding, DM, sleep_frames


def _sleep_msg():
  msg = make_msg(True)
  msg.leftDriverData.sleepProb = .9
  return msg


def _phone_msg():
  msg = make_msg(True)
  msg.leftDriverData.phoneProb = .9
  return msg


def _pose_msg():
  msg = make_msg(True)
  msg.leftDriverData.faceOrientation = [0., 0.8, 0.]
  return msg


def test_engaged_sl_escalates_like_stock():
  """On and engaged: SL drains awareness and escalates 1 -> 2 -> 3 exactly like stock."""
  frames = 401
  on = _trace([_sleep_msg()] * frames, enabled=True)
  off = _trace([_sleep_msg()] * frames, enabled=False)
  levels, awareness, holding, dm, sleep_frames = on
  assert levels == off[0]
  assert awareness == off[1]
  assert not any(holding)
  first = {lvl: levels.index(lvl) for lvl in (1, 2, 3) if lvl in levels}
  assert set(first) == {1, 2, 3}
  assert first[1] < first[2] < first[3]
  assert awareness[-1] <= 0.
  assert dm.sleep_alert_1_cnt == off[3].sleep_alert_1_cnt == 1
  # Always-on SL warning still fires on the stock frame.
  assert sleep_frames == off[4] == [200]


def test_sl_mid_hold_ends_hold_and_lets_awareness_drain():
  """Look-away starts a hold; SL during that hold ends it at once and awareness drains."""
  DM = DriverMonitoring()
  vc = bind_vision_check(DM, enabled=True, rng_seed=0)
  # Look away until Vision Check starts a hold (fires 1-3 s after drain starts).
  for _ in range(int(4.0 / DT_DMON)):
    DM._update_states(msg_DISTRACTED, [0, 0, 0], 0, True, False)
    DM._update_events(False, True, False, 0)
    if vc._holding:
      break
  assert vc._holding
  held_awareness = DM.awareness

  levels = []
  for idx in range(320):
    DM._update_states(_sleep_msg(), [0, 0, 0], 0, True, False)
    DM._update_events(False, True, False, 0)
    if idx == 0:
      assert not vc._holding
      assert DM.driver_distracted
    assert not vc._holding
    levels.append(DM.alert_level)
  assert 2 in levels and 3 in levels
  assert DM.awareness <= 0.
  assert held_awareness < 1.0


def test_non_sl_flags_still_mitigated():
  """Eye, phone, pose, no-face and model-uncertain flags are still wiped while engaged."""
  cases = {
    "eye": msg_DISTRACTED,
    "phone": _phone_msg(),
    "pose": _pose_msg(),
    "no_face": msg_NO_FACE_DETECTED,
    "uncertain": msg_ATTENTIVE_UNCERTAIN,
  }
  frames = int(TEST_TIMESPAN / DT_DMON)
  for name, msg in cases.items():
    levels, _awareness, holding, _dm, _ = _trace([msg] * frames, enabled=True)
    _off_levels, _off_aw, _, _, _ = _trace([msg] * frames, enabled=False)
    assert max(_off_levels) == 3, name  # stock would escalate
    assert max(levels) < 2, name
    assert any(holding), name
