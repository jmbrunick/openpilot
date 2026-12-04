"""NAP 2 mph look-away gate: pauses distraction alerts below 2 mph only."""
from openpilot.common.realtime import DT_DMON
from openpilot.selfdrive.monitoring.nap_lookaway_gate import (
  LOOKAWAY_GATE_MS,
  bind_lookaway_gate,
  lookaway_alerts_paused,
)
from openpilot.selfdrive.monitoring.nap_vision_check import bind_vision_check
from openpilot.selfdrive.monitoring.policy import DRIVER_MONITOR_SETTINGS, DriverMonitoring
from openpilot.selfdrive.monitoring.test_monitoring import (
  TEST_TIMESPAN,
  always_distracted,
  always_false,
  always_no_face,
  always_true,
  make_msg,
)

dm_settings = DRIVER_MONITOR_SETTINGS()
TEST_MOVING_MS = 5.0          # ~11 mph, above both the 2 mph gate and comma's 10 km/h
TEST_CREEP_MS = LOOKAWAY_GATE_MS * 0.5  # 1 mph
TEST_ABOVE_GATE_MS = LOOKAWAY_GATE_MS + 0.05  # just above 2 mph
# In the 2 mph–10 km/h band, comma would still pause; nap-alpha must not.
TEST_BETWEEN_MS = 2.0  # ~4.5 mph


def _run(msgs, interaction, engaged, lowspeed, *, car_speed, standstill=False,
         vision_check=False, rng_seed=0, lookaway=True):
  DM = DriverMonitoring()
  bind_vision_check(DM, enabled=vision_check, rng_seed=rng_seed)
  bind_lookaway_gate(DM, enabled=lookaway)
  DM.standstill = bool(standstill)
  speeds = [float(car_speed)] * len(msgs) if isinstance(car_speed, (int, float)) else list(car_speed)
  stands = [bool(standstill)] * len(msgs) if isinstance(standstill, bool) else list(standstill)
  alert_lvls = []
  sleep_alert_frames = []
  for idx in range(len(msgs)):
    DM.standstill = stands[idx]
    DM._update_states(msgs[idx], [0, 0, 0], speeds[idx], engaged[idx], lowspeed[idx])
    DM._update_events(interaction[idx], engaged[idx], lowspeed[idx], 0)
    alert_lvls.append(DM.alert_level)
    if DM.always_on_sleep_filter.warning:
      sleep_alert_frames.append(idx)
  return alert_lvls, DM, sleep_alert_frames


def test_lookaway_gate_helper():
  """2 mph is the gate: strictly below pauses; standstill still pauses at any vEgo."""
  assert lookaway_alerts_paused(False, 0.0)
  assert lookaway_alerts_paused(False, TEST_CREEP_MS)
  assert lookaway_alerts_paused(False, LOOKAWAY_GATE_MS - 1e-6)
  assert not lookaway_alerts_paused(False, LOOKAWAY_GATE_MS)
  assert not lookaway_alerts_paused(False, TEST_ABOVE_GATE_MS)
  assert not lookaway_alerts_paused(False, TEST_MOVING_MS)
  assert lookaway_alerts_paused(True, 20.0)
  # Backward drift at 1 mph is still below the gate.
  assert lookaway_alerts_paused(False, -TEST_CREEP_MS)


def test_below_2mph_never_reaches_green():
  """1 mph, not standstill: no looking-away / distraction alert."""
  levels, _, _ = _run(always_distracted, always_false, always_true, always_false,
                      car_speed=TEST_CREEP_MS)
  assert all(a == 0 for a in levels)


def test_no_face_below_2mph_never_reaches_green():
  levels, _, _ = _run(always_no_face, always_false, always_true, always_false,
                      car_speed=TEST_CREEP_MS)
  assert all(a == 0 for a in levels)


def test_backward_drift_below_2mph_pauses():
  levels, _, _ = _run(always_distracted, always_false, always_true, always_false,
                      car_speed=-TEST_CREEP_MS)
  assert all(a == 0 for a in levels)


def test_above_2mph_stock_still_reaches_green():
  """Just above 2 mph, Vision Check off: stock first prompt still fires."""
  levels, d_status, _ = _run(always_distracted, always_false, always_true, always_false,
                             car_speed=TEST_ABOVE_GATE_MS, vision_check=False)
  s = d_status.settings
  assert levels[int((s._VISION_POLICY_ALERT_1_TIMEOUT + 0.4) / DT_DMON)] == 1
  assert levels[int((s._VISION_POLICY_ALERT_2_TIMEOUT + 0.4) / DT_DMON)] == 2


def test_between_2mph_and_10kph_alerts_still_fire():
  """~4.5 mph is below comma's 10 km/h exemption but above the NAP 2 mph gate."""
  levels, d_status, _ = _run(always_distracted, always_false, always_true, always_false,
                             car_speed=TEST_BETWEEN_MS, vision_check=False)
  s = d_status.settings
  assert levels[int((s._VISION_POLICY_ALERT_1_TIMEOUT + 0.4) / DT_DMON)] == 1


def test_standstill_pauses_at_any_reported_speed():
  levels, _, _ = _run(always_distracted, always_false, always_true, always_false,
                      car_speed=TEST_MOVING_MS, standstill=True)
  assert all(a == 0 for a in levels)


def test_creeping_then_launch_continues_countdown():
  """Creeping 1 mph stays quiet; rolling out above 2 mph resumes the stock timer."""
  redlight_time = 60
  n = int(TEST_TIMESPAN / DT_DMON)
  i_go = int(redlight_time / DT_DMON)
  speeds = [TEST_CREEP_MS] * i_go + [TEST_MOVING_MS] * (n - i_go)
  levels, d_status, _ = _run(always_distracted, always_false, always_true, always_false,
                             car_speed=speeds, vision_check=False)
  s = d_status.settings
  assert levels[int((redlight_time - 0.1) / DT_DMON)] == 0
  alert_1_to_2 = s._VISION_POLICY_ALERT_2_TIMEOUT - s._VISION_POLICY_ALERT_1_TIMEOUT
  assert levels[int((redlight_time + 0.5) / DT_DMON)] == 1
  assert levels[int((redlight_time + alert_1_to_2 + 0.5) / DT_DMON)] == 2


def test_sleep_warnings_unaffected_below_2mph():
  """Sleep keeps comma's own low-speed path; the 2 mph gate does not mute it."""
  sleep = make_msg(True)
  sleep.leftDriverData.sleepProb = .9
  frames = 401
  engaged = [True] * frames
  # lowspeed=False so comma's ~6 mph sleep gate still counts; car_speed is 1 mph.
  levels, dm, sleep_frames = _run(
    [sleep] * frames, always_false, engaged, always_false,
    car_speed=TEST_CREEP_MS, vision_check=False,
  )
  assert 200 in sleep_frames
  assert dm.always_on_sleep_filter.warning_count >= 1
  # Look-away alerts themselves stay paused at 1 mph.
  assert all(a == 0 for a in levels)


def test_vision_check_still_works_above_2mph():
  """Above 2 mph, Vision Check still stops distracted escalation."""
  levels, _, _ = _run(always_distracted, always_false, always_true, always_false,
                      car_speed=TEST_MOVING_MS, vision_check=True, rng_seed=0)
  after_first_fire = int(3.0 / DT_DMON)
  assert after_first_fire < len(levels)
  assert max(levels) < 2
