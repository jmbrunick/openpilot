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
)

dm_settings = DRIVER_MONITOR_SETTINGS()
DISTRACTED_SECONDS_TO_RED = dm_settings._VISION_POLICY_ALERT_3_TIMEOUT + 1


# Above the 2 mph look-away gate so Vision Check tests are not masked by it.
TEST_MOVING_MS = 5.0


def _run(msgs, interaction, engaged, lowspeed, *, enabled, rng_seed=0, car_speed=TEST_MOVING_MS):
  DM = DriverMonitoring()
  bind_vision_check(DM, enabled=enabled, rng_seed=rng_seed)
  alert_lvls = []
  sleep_alert_frames = []
  for idx in range(len(msgs)):
    DM._update_states(msgs[idx], [0, 0, 0], car_speed, engaged[idx], lowspeed[idx])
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
  # Distracted look-away escalation does not run to red.
  assert max(levels) < 3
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
