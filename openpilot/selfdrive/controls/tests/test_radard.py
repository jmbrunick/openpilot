import pytest

from openpilot.cereal import messaging
from openpilot.selfdrive.controls.lib.radar_path_gate import (
  CURVE_OUTSIDE_PATH_X,
  CURVE_OUTSIDE_PATH_Y,
  CURVE_OUTSIDE_TWO_LANES_M,
  CURVE_OUTSIDE_X_M,
  ATLANTIC_LEFT_PATH_X,
  ATLANTIC_LEFT_PATH_Y,
  LEFT_TURN_PATH_X,
  LEFT_TURN_PATH_Y,
  LEFT_TURN_X_M,
  RADAR_TO_CAMERA_M,
  ROUNDABOUT_EXIT_PATH_X,
  ROUNDABOUT_EXIT_PATH_Y,
  ROUNDABOUT_EXIT_X_M,
  path_y_at_x,
)
from openpilot.selfdrive.controls.radard import KalmanParams, RADAR_TO_CAMERA, RadarD, Track


MAX_RADAR_MEASUREMENT_AGE = 0.5


class RadarScenario:
  def __init__(self, v_ego: float = 20.0):
    services = ["modelV2", "carState", "radarTracks"]
    self.sm = messaging.SubMaster(services, ignore_alive=services, ignore_avg_freq=services)
    self.radar = RadarD()
    # Stock-fusion tests stay Off unless a case opts into Radar Enabled.
    # Prefer-without-Auto tests call set_radar_enabled(True).
    self.radar.rain_gate.set_enabled_override(False)
    self.v_ego = v_ego
    self.frame = 0

  def step(self, time_s: float, vision_d_rel: float, radar_points: list[tuple[int, float, float, float]] | None = None,
           vision_v: float | None = None, vision_prob: float | None = None,
           vision_y: float | None = None,
           path_x: list[float] | None = None, path_y: list[float] | None = None,
           lane_probs: list[float] | None = None):
    messages = [self._model_message(time_s, vision_d_rel, vision_v, vision_prob,
                                    vision_y, path_x, path_y, lane_probs)]
    if self.frame == 0:
      messages.append(self._car_state_message(time_s))
    if radar_points is not None:
      messages.append(self._radar_message(time_s, radar_points))

    self.sm.update_msgs(time_s, [message.as_reader() for message in messages])
    self.radar.update(self.sm, self.sm["radarTracks"])
    self.frame += 1
    return self.radar.radar_state.leadOne

  def set_rain_hold(self, raining: bool | None):
    self.radar.rain_gate.set_override(raining)

  def set_radar_enabled(self, enabled: bool | None):
    self.radar.rain_gate.set_enabled_override(enabled)

  def set_radar_reliable(self, healthy: bool | None):
    self.radar.reliability.set_override(healthy)

  def _model_message(self, time_s: float, vision_d_rel: float, vision_v: float | None,
                     vision_prob: float | None, vision_y: float | None = None,
                     path_x: list[float] | None = None, path_y: list[float] | None = None,
                     lane_probs: list[float] | None = None):
    message = messaging.new_message("modelV2")
    message.logMonoTime = int(time_s * 1e9)
    message.modelV2.velocity.x = [self.v_ego]
    if path_x is not None and path_y is not None:
      message.modelV2.position.x = list(path_x)
      message.modelV2.position.y = list(path_y)
    if lane_probs is not None:
      message.modelV2.laneLineProbs = list(lane_probs)
    leads = message.modelV2.init("leadsV3", 2)
    for lead in leads:
      lead.prob = 0.9 if vision_prob is None else vision_prob
      lead.x = [vision_d_rel + RADAR_TO_CAMERA]
      lead.xStd = [3.0]
      lead.y = [0.0 if vision_y is None else vision_y]
      lead.yStd = [1.0]
      lead.v = [self.v_ego if vision_v is None else vision_v]
      lead.vStd = [2.0]
      lead.a = [0.0]
    return message

  def _car_state_message(self, time_s: float):
    message = messaging.new_message("carState")
    message.logMonoTime = int(time_s * 1e9)
    message.carState.vEgo = self.v_ego
    return message

  @staticmethod
  def _radar_message(time_s: float, radar_points: list[tuple[int, float, float, float]]):
    message = messaging.new_message("radarTracks")
    message.logMonoTime = int(time_s * 1e9)
    points = message.radarTracks.init("points", len(radar_points))
    for point, (track_id, d_rel, y_rel, v_rel) in zip(points, radar_points, strict=True):
      point.trackId = track_id
      point.dRel = d_rel
      point.yRel = y_rel
      point.vRel = v_rel
      point.measured = True
    return message


def test_radar_silence_falls_back_to_current_vision_lead():
  scenario = RadarScenario()
  lead = scenario.step(1.0, vision_d_rel=30.0, radar_points=[(7, 30.0, 0.0, 0.0)])
  assert lead.radar

  model_dt = 0.05
  expiration_frame = int(MAX_RADAR_MEASUREMENT_AGE / model_dt) + 1
  for frame in range(1, expiration_frame):
    lead = scenario.step(1.0 + frame * model_dt, vision_d_rel=36.0)
  assert lead.radar

  lead = scenario.step(1.0 + expiration_frame * model_dt, vision_d_rel=36.0)

  assert not lead.radar
  assert lead.dRel == pytest.approx(36.0)


def test_association_rejects_distance_outlier():
  scenario = RadarScenario()
  lead = scenario.step(1.0, vision_d_rel=100.0, radar_points=[(7, 120.0, 0.0, 0.0)])

  assert not lead.radar
  assert lead.dRel == pytest.approx(100.0)


def test_association_rejects_velocity_outlier():
  scenario = RadarScenario()
  lead = scenario.step(1.0, vision_d_rel=50.0, radar_points=[(7, 50.0, 0.0, 15.0)])

  assert not lead.radar
  assert lead.vLead == pytest.approx(20.0)


def test_association_requires_minimum_score():
  scenario = RadarScenario()
  # Each residual remains inside its independent 3-sigma gate, while their
  # combined likelihood is below the score floor.
  lead = scenario.step(1.0, vision_d_rel=50.0, radar_points=[(7, 58.0, 2.9, 5.5)])

  assert not lead.radar


def test_association_retains_incumbent_until_challenger_wins():
  scenario = RadarScenario()
  two_tracks = [(81, 70.0, 0.0, 0.0), (82, 72.0, 0.0, 0.0)]
  vision_distances = [70.8, 71.2, 70.8, 71.2, 70.8, 71.2, 72.0, 70.8]

  selected_ids = [
    scenario.step(1.0 + frame * 0.1, vision_d_rel=vision_d_rel, radar_points=two_tracks).radarTrackId
    for frame, vision_d_rel in enumerate(vision_distances)
  ]
  selected_ids.append(scenario.step(1.8, vision_d_rel=70.0, radar_points=[two_tracks[0]]).radarTrackId)

  assert selected_ids == [81, 81, 81, 81, 81, 81, 82, 82, 81]


def test_unmeasured_track_does_not_update_kalman_state():
  track = Track(identifier=7, v_lead=20.0, kalman_params=KalmanParams(0.1))
  track.update(d_rel=30.0, y_rel=0.0, v_rel=0.0, v_lead=20.0, measured=True)
  track.update(d_rel=30.0, y_rel=0.0, v_rel=1.0, v_lead=21.0, measured=True)
  measured_state = (track.vLeadK, track.aLeadK)

  track.update(d_rel=30.0, y_rel=0.0, v_rel=10.0, v_lead=30.0, measured=False)

  assert (track.vLeadK, track.aLeadK) == pytest.approx(measured_state)


def test_kalman_uses_observed_radar_interval():
  scenario = RadarScenario()
  scenario.step(1.0, vision_d_rel=30.0, radar_points=[(7, 30.0, 0.0, 0.0)])

  scenario.step(1.08, vision_d_rel=30.0, radar_points=[(7, 30.0, 0.0, 0.0)])

  assert scenario.radar.tracks[7].K_A[0][1] == pytest.approx(0.08)


# Evening rain dig (1c95345a3286a5db|000000df--467073c363, 19:39:05 CT):
# radar track 806 at 93.8 m, vision jumps to 61.6 m with modelProb 0.978.
DIG_RADAR_ID = 806
DIG_RADAR_DREL = 93.8
DIG_VISION_WRONG_DREL = 61.6
DIG_VISION_PROB = 0.978


def _dig_radar_point(d_rel: float = DIG_RADAR_DREL):
  return (DIG_RADAR_ID, d_rel, 0.0, 0.0)


def test_stock_fusion_drops_to_vision_when_prefer_off():
  """Radar Enabled Off / explicit stock: high modelProb does not keep a mismatched track."""
  scenario = RadarScenario()
  scenario.set_radar_enabled(False)
  scenario.set_rain_hold(False)
  lead = scenario.step(1.0, vision_d_rel=DIG_RADAR_DREL, radar_points=[_dig_radar_point()],
                       vision_prob=DIG_VISION_PROB)
  assert lead.radar
  assert lead.radarTrackId == DIG_RADAR_ID

  lead = scenario.step(1.1, vision_d_rel=DIG_VISION_WRONG_DREL, radar_points=[_dig_radar_point()],
                       vision_prob=DIG_VISION_PROB)
  assert not lead.radar
  assert lead.dRel == pytest.approx(DIG_VISION_WRONG_DREL)
  assert lead.modelProb == pytest.approx(DIG_VISION_PROB)


def test_prefer_without_auto_holds_radar_through_vision_confident_wrong_range():
  """Default prefer (no Auto wiper): keep track 806 through the −32 m vision jump."""
  scenario = RadarScenario()
  scenario.set_radar_enabled(True)
  # No set_rain_hold(True) — prefer is Radar Enabled, not Auto wipers.
  lead = scenario.step(1.0, vision_d_rel=DIG_RADAR_DREL, radar_points=[_dig_radar_point()],
                       vision_prob=DIG_VISION_PROB)
  assert lead.radar
  assert lead.radarTrackId == DIG_RADAR_ID

  for frame, vision_d_rel in enumerate((61.6, 89.0, 65.5, 68.3, 49.4), start=1):
    lead = scenario.step(1.0 + frame * 0.05, vision_d_rel=vision_d_rel,
                         radar_points=[_dig_radar_point()], vision_prob=DIG_VISION_PROB)
    assert lead.radar, f"frame {frame} dropped radar at vision {vision_d_rel}"
    assert lead.radarTrackId == DIG_RADAR_ID
    assert lead.dRel == pytest.approx(DIG_RADAR_DREL)


def test_rain_holds_radar_through_vision_confident_wrong_range():
  """On rain gate: keep track 806 through the dig's −32 m vision jump at modelProb 0.978."""
  scenario = RadarScenario()
  scenario.set_rain_hold(True)
  lead = scenario.step(1.0, vision_d_rel=DIG_RADAR_DREL, radar_points=[_dig_radar_point()],
                       vision_prob=DIG_VISION_PROB)
  assert lead.radar
  assert lead.radarTrackId == DIG_RADAR_ID

  for frame, vision_d_rel in enumerate((61.6, 89.0, 65.5, 68.3, 49.4), start=1):
    lead = scenario.step(1.0 + frame * 0.05, vision_d_rel=vision_d_rel,
                         radar_points=[_dig_radar_point()], vision_prob=DIG_VISION_PROB)
    assert lead.radar, f"frame {frame} dropped radar at vision {vision_d_rel}"
    assert lead.radarTrackId == DIG_RADAR_ID
    assert lead.dRel == pytest.approx(DIG_RADAR_DREL)


def test_rain_raises_vision_only_modelprob_bar():
  scenario = RadarScenario()
  scenario.set_rain_hold(True)
  lead = scenario.step(1.0, vision_d_rel=40.0, vision_prob=0.60)
  assert not lead.present

  lead = scenario.step(1.05, vision_d_rel=40.0, vision_prob=0.91)
  assert lead.present
  assert not lead.radar
  assert lead.dRel == pytest.approx(40.0)


def test_stock_fusion_vision_only_modelprob_bar_unchanged():
  scenario = RadarScenario()
  scenario.set_radar_enabled(False)
  scenario.set_rain_hold(False)
  lead = scenario.step(1.0, vision_d_rel=40.0, vision_prob=0.60)
  assert lead.present
  assert not lead.radar
  assert lead.dRel == pytest.approx(40.0)


def test_unhealthy_radar_uses_stock_fusion_and_sets_fallback():
  """Enabled but erratic/faulted radar → stock fusion + radarPreferFallback."""
  scenario = RadarScenario()
  scenario.set_radar_enabled(True)
  scenario.set_radar_reliable(False)
  lead = scenario.step(1.0, vision_d_rel=DIG_RADAR_DREL, radar_points=[_dig_radar_point()],
                       vision_prob=DIG_VISION_PROB)
  assert lead.radar
  lead = scenario.step(1.1, vision_d_rel=DIG_VISION_WRONG_DREL, radar_points=[_dig_radar_point()],
                       vision_prob=DIG_VISION_PROB)
  assert not lead.radar
  assert lead.dRel == pytest.approx(DIG_VISION_WRONG_DREL)
  assert scenario.radar.radar_state.radarPreferFallback
  assert scenario.radar.radar_state.radarPreferReason == "override"


def test_crawl_empty_table_does_not_set_fallback_alert():
  """e3 gravel: empty table at ~5 m/s must not flash Radar Unreliable."""
  scenario = RadarScenario(v_ego=5.35)
  scenario.set_radar_enabled(True)
  scenario.step(1.0, vision_d_rel=20.0, radar_points=[(1, 20.0, 0.0, 0.0)])
  for frame in range(1, 9):
    scenario.step(1.0 + frame * 0.05, vision_d_rel=20.0, radar_points=[])
    assert not scenario.radar.radar_state.radarPreferFallback
  assert scenario.radar.reliability.healthy
  assert scenario.radar.radar_state.radarPreferReason == "dropout"


def test_highway_empty_table_trips_prefer_without_hud():
  """Pavement empty-table above 8 m/s drops prefer; no Radar Unreliable."""
  scenario = RadarScenario(v_ego=16.0)
  scenario.set_radar_enabled(True)
  scenario.step(1.0, vision_d_rel=40.0, radar_points=[(1, 40.0, 0.0, 0.0)])
  for frame in range(1, 12):
    scenario.step(1.0 + frame * 0.05, vision_d_rel=40.0, radar_points=[])
    assert not scenario.radar.radar_state.radarPreferFallback
  assert not scenario.radar.reliability.healthy
  assert scenario.radar.radar_state.radarPreferReason == "dropout"
  assert not scenario.radar.rain_gate.update()


def test_erratic_clutter_with_path_lead_does_not_set_fallback():
  """Signs / opposing jumps trip reliability; path lead stays, no HUD."""
  scenario = RadarScenario(v_ego=16.0)
  scenario.set_radar_enabled(True)
  lead = scenario.step(1.0, vision_d_rel=40.0,
                       radar_points=[(1, 40.0, 0.0, 0.0), (7, 50.0, 0.2, -32.0)])
  assert lead.radar
  y = 5.0
  for frame in range(1, 12):
    lead = scenario.step(
      1.0 + frame * 0.05, vision_d_rel=40.0,
      radar_points=[(1, 40.0, 0.0, 0.0), (7, 50.0, y, -32.0)])
    y += 5.0
    assert not scenario.radar.radar_state.radarPreferFallback
  assert not scenario.radar.reliability.healthy
  assert scenario.radar.radar_state.radarPreferReason == "erratic"
  assert lead.radar
  assert lead.radarTrackId == 1


def test_radar_disabled_does_not_set_fallback_alert():
  scenario = RadarScenario()
  scenario.set_radar_enabled(False)
  scenario.set_radar_reliable(False)
  scenario.step(1.0, vision_d_rel=40.0, radar_points=[(7, 40.0, 0.0, 0.0)])
  assert not scenario.radar.radar_state.radarPreferFallback


def test_rain_hold_survives_many_mismatch_frames_while_radar_lives():
  scenario = RadarScenario()
  scenario.set_rain_hold(True)
  scenario.step(1.0, vision_d_rel=DIG_RADAR_DREL, radar_points=[_dig_radar_point()],
                vision_prob=DIG_VISION_PROB)
  for frame in range(1, 21):
    lead = scenario.step(1.0 + frame * 0.05, vision_d_rel=DIG_VISION_WRONG_DREL,
                         radar_points=[_dig_radar_point()], vision_prob=DIG_VISION_PROB)
    assert lead.radarTrackId == DIG_RADAR_ID
    assert lead.dRel == pytest.approx(DIG_RADAR_DREL)


def test_rain_holds_cached_radar_then_allows_vision_after_track_lost():
  from openpilot.selfdrive.controls.lib.rain_radar_hold import RAIN_RADAR_LOST_HOLD_FRAMES

  scenario = RadarScenario()
  scenario.set_rain_hold(True)
  lead = scenario.step(1.0, vision_d_rel=30.0, radar_points=[(7, 30.0, 0.0, 0.0)])
  assert lead.radarTrackId == 7

  for frame in range(1, RAIN_RADAR_LOST_HOLD_FRAMES + 1):
    lead = scenario.step(1.0 + frame * 0.05, vision_d_rel=36.0, radar_points=[], vision_prob=0.95)
    assert lead.radar, f"lost-hold dropped at frame {frame}"
    assert lead.radarTrackId == 7
    assert lead.dRel == pytest.approx(30.0)

  lead = scenario.step(1.0 + (RAIN_RADAR_LOST_HOLD_FRAMES + 1) * 0.05, vision_d_rel=36.0,
                       radar_points=[], vision_prob=0.95)
  assert not lead.radar
  assert lead.dRel == pytest.approx(36.0)


# Left roadside sign / opposing traffic — Fri 2026-09-18 ~20:49 CT intersection regen.
LEFT_SIGN_YREL = 3.2
ONCOMING_VREL = -38.0  # v_ego 20 → vLead −18
IN_PATH = (11, 40.0, 0.3, -0.4)


def test_dry_off_path_lateral_does_not_become_radar_lead():
  """yRel 2.8 is inside the old 3-sigma vision gate; path gate must still reject."""
  scenario = RadarScenario()
  lead = scenario.step(1.0, vision_d_rel=40.0, radar_points=[(3, 40.0, 2.8, 0.0)])
  assert not lead.radar


def test_rain_does_not_hold_left_roadside_sign():
  scenario = RadarScenario()
  scenario.set_rain_hold(True)
  # No confident vision lead — rain used to pick closest |yRel|≤2.5 / hold ≤4.0.
  lead = scenario.step(1.0, vision_d_rel=48.0, radar_points=[(44, 48.0, LEFT_SIGN_YREL, -20.0)],
                       vision_prob=0.40)
  assert not lead.present or not lead.radar
  lead = scenario.step(1.1, vision_d_rel=48.0, radar_points=[(44, 48.0, LEFT_SIGN_YREL, -20.0)],
                       vision_prob=0.40)
  assert not lead.radar


def test_rain_does_not_latch_oncoming_as_follow_lead():
  scenario = RadarScenario()
  scenario.set_rain_hold(True)
  pts = [(9, 55.0, -1.5, ONCOMING_VREL)]
  lead = scenario.step(1.0, vision_d_rel=55.0, radar_points=pts, vision_prob=0.40,
                       vision_v=-18.0)
  assert not lead.radar
  assert not lead.present
  # Live reject must not keep a phantom cache either.
  lead = scenario.step(1.1, vision_d_rel=55.0, radar_points=pts, vision_prob=0.40,
                       vision_v=-18.0)
  assert not lead.radar
  assert not lead.present


def test_dry_oncoming_does_not_associate_as_radar_lead():
  scenario = RadarScenario()
  lead = scenario.step(1.0, vision_d_rel=50.0, radar_points=[(9, 50.0, -1.2, ONCOMING_VREL)],
                       vision_v=-18.0)
  assert not lead.radar
  assert not lead.present


def test_straight_opposing_passers_stay_ignored_dry_and_rain():
  """~20:58 CT: multiple opposing-lane vehicles, no leadOne / no regen.

  Path-gating must not FOV-pick them. An in-path lead still associates
  while they pass.
  """
  v_ego = 20.0
  passers = [
    (1, 80.0, 3.1, -(v_ego + 22.0)),
    (2, 50.0, 2.9, -(v_ego + 18.0)),
    (3, 28.0, 3.4, -(v_ego + 20.0)),
  ]
  for raining in (False, True):
    scenario = RadarScenario(v_ego=v_ego)
    scenario.set_rain_hold(raining)
    lead = scenario.step(1.0, vision_d_rel=70.0, radar_points=passers,
                         vision_prob=0.40, vision_v=-(v_ego + 20.0))
    assert not lead.radar, f"rain={raining} latched a 20:58 passer"
    assert not lead.present, f"rain={raining} published opposing as leadOne"

  scenario = RadarScenario(v_ego=v_ego)
  scenario.set_rain_hold(True)
  lead = scenario.step(1.0, vision_d_rel=40.0, radar_points=[IN_PATH, *passers])
  assert lead.radar
  assert lead.radarTrackId == 11


def test_on_path_stationary_still_acquired_dry_and_rain():
  """Stopped in-path vehicle must stay a radar lead. Not a blanket STAT reject."""
  v_ego = 12.0
  stopped = (11, 28.0, 0.2, -v_ego)
  for raining in (False, True):
    scenario = RadarScenario(v_ego=v_ego)
    scenario.set_rain_hold(raining)
    lead = scenario.step(1.0, vision_d_rel=28.0, radar_points=[stopped], vision_v=0.0)
    assert lead.radar, f"rain={raining} dropped on-path stationary"
    assert lead.radarTrackId == 11


def test_prefer_without_auto_path_oncoming_stationary():
  """Binding: prefer (no Auto) — path on/off, oncoming reject, on-path STAT keep."""
  scenario = RadarScenario()
  scenario.set_radar_enabled(True)
  path_x = [0.0, 20.0, 40.0, 80.0]
  path_y = [0.0, 0.0, 0.0, 0.0]
  off = scenario.step(1.0, vision_d_rel=40.0, radar_points=[(3, 40.0, 2.8, 0.0)],
                      path_x=path_x, path_y=path_y)
  assert not off.radar

  oncoming = RadarScenario()
  oncoming.set_radar_enabled(True)
  lead = oncoming.step(1.0, vision_d_rel=50.0, radar_points=[(9, 50.0, -1.2, ONCOMING_VREL)],
                       vision_v=-18.0)
  assert not lead.radar
  assert not lead.present

  stopped = RadarScenario(v_ego=12.0)
  stopped.set_radar_enabled(True)
  lead = stopped.step(1.0, vision_d_rel=28.0, radar_points=[(11, 28.0, 0.2, -12.0)],
                      vision_v=0.0)
  assert lead.radar
  assert lead.radarTrackId == 11

  on_path = RadarScenario()
  on_path.set_radar_enabled(True)
  lead = on_path.step(1.0, vision_d_rel=40.0, radar_points=[IN_PATH])
  assert lead.radar
  assert lead.radarTrackId == 11


def test_in_path_lead_still_acquired_dry_and_rain():
  for raining in (False, True):
    scenario = RadarScenario()
    scenario.set_rain_hold(raining)
    lead = scenario.step(1.0, vision_d_rel=40.0, radar_points=[IN_PATH])
    assert lead.radar, f"rain={raining} missed in-path lead"
    assert lead.radarTrackId == 11
    assert lead.dRel == pytest.approx(40.0)


def test_rain_hold_does_not_override_path_or_oncoming_rejects():
  scenario = RadarScenario()
  scenario.set_rain_hold(True)
  # Acquire a real in-path lead first (so incumbent / cache exist).
  lead = scenario.step(1.0, vision_d_rel=40.0, radar_points=[IN_PATH])
  assert lead.radarTrackId == 11

  # Same ID walks off path to a left sign — rain must drop, not hold.
  lead = scenario.step(1.1, vision_d_rel=40.0, radar_points=[(11, 40.0, LEFT_SIGN_YREL, -20.0)],
                       vision_prob=0.40)
  assert not lead.radar

  # Fresh oncoming track must not replace it.
  lead = scenario.step(1.2, vision_d_rel=40.0, radar_points=[(9, 42.0, -1.4, ONCOMING_VREL)],
                       vision_prob=0.40, vision_v=-16.0)
  assert not lead.radar
  assert not lead.present


def test_rain_still_holds_true_in_path_through_vision_jump():
  scenario = RadarScenario()
  scenario.set_rain_hold(True)
  lead = scenario.step(1.0, vision_d_rel=40.0, radar_points=[IN_PATH])
  assert lead.radarTrackId == 11
  lead = scenario.step(1.05, vision_d_rel=18.0, radar_points=[IN_PATH], vision_prob=0.97)
  assert lead.radar
  assert lead.radarTrackId == 11
  assert lead.dRel == pytest.approx(40.0)


def test_rain_does_not_acquire_unassociated_radar():
  """#201 FOV prefer: closest in-lane radar with no path association must not latch."""
  scenario = RadarScenario()
  scenario.set_rain_hold(True)
  lead = scenario.step(1.0, vision_d_rel=80.0, radar_points=[(44, 40.0, 1.2, -20.0)],
                       vision_prob=0.40)
  assert not lead.radar
  assert not lead.present


def test_rain_does_not_swap_path_lead_for_left_sign():
  scenario = RadarScenario()
  scenario.set_rain_hold(True)
  both = [IN_PATH, (44, 36.0, LEFT_SIGN_YREL, -20.0)]
  lead = scenario.step(1.0, vision_d_rel=40.0, radar_points=both)
  assert lead.radarTrackId == 11
  lead = scenario.step(1.1, vision_d_rel=18.0, radar_points=both, vision_prob=0.97)
  assert lead.radar
  assert lead.radarTrackId == 11


def test_model_path_rejects_off_path_even_when_yrel_is_small():
  """OP path curves right; a yRel≈0 roadside object is off the driving path."""
  path_x = [0.0, 20.0, 40.0, 80.0]
  path_y = [0.0, -1.5, -3.0, -4.0]
  scenario = RadarScenario()
  scenario.set_rain_hold(True)
  lead = scenario.step(1.0, vision_d_rel=38.48, radar_points=[(3, 38.48, 0.0, 0.0)],
                       path_x=path_x, path_y=path_y)
  assert not lead.radar

  # Same curve: radar on the path (device y = −3 → yRel = +3) still associates.
  lead = scenario.step(1.1, vision_d_rel=38.48, radar_points=[(11, 38.48, 3.0, 0.0)],
                       vision_y=-3.0, path_x=path_x, path_y=path_y)
  assert lead.radar
  assert lead.radarTrackId == 11


def test_roundabout_right_exit_does_not_follow_entering_vehicle():
  """~20:54 CT: path turns right to leave; entering / cross traffic is off-path.

  Entrant is not oncoming (circulating, vRel≈−2). yRel≈0 looks like an
  in-path lead in a wide FOV. Dry and rain must not make it leadOne.
  A vehicle already on the exit path still associates.
  """
  path_x = list(ROUNDABOUT_EXIT_PATH_X)
  path_y = list(ROUNDABOUT_EXIT_PATH_Y)
  d_rel = ROUNDABOUT_EXIT_X_M - RADAR_TO_CAMERA_M
  entrant = (22, d_rel, 0.0, -2.0)
  on_exit = (11, d_rel, 4.0, -1.0)

  for raining in (False, True):
    scenario = RadarScenario(v_ego=12.0)
    scenario.set_rain_hold(raining)
    lead = scenario.step(1.0, vision_d_rel=d_rel, radar_points=[entrant],
                         vision_prob=0.92, vision_y=0.0,
                         path_x=path_x, path_y=path_y)
    assert not lead.radar, f"rain={raining} latched roundabout entrant"
    assert not lead.present, f"rain={raining} vision-only followed entrant"

  scenario = RadarScenario(v_ego=12.0)
  scenario.set_rain_hold(True)
  lead = scenario.step(1.0, vision_d_rel=d_rel, radar_points=[on_exit, entrant],
                       vision_y=-4.0, path_x=path_x, path_y=path_y)
  assert lead.radar
  assert lead.radarTrackId == 11
  # Vision flaps toward the entrant — rain must keep the exit-path association.
  lead = scenario.step(1.1, vision_d_rel=d_rel, radar_points=[on_exit, entrant],
                       vision_prob=0.97, vision_y=0.0, path_x=path_x, path_y=path_y)
  assert lead.radar
  assert lead.radarTrackId == 11


def test_e1_episodes_do_not_latch_off_path_or_oncoming():
  """Pinned e1 kinematics (1c95345a3286a5db|000000e1--b993674371).

  Rain Auto On. Stock #201 published these as leadOne with mp≪0.15.
  """
  cases = (
    # CT          id   dRel   yRel   vRel          vision_prob
    ("20:46:45", 224, 50.0,  3.4,  -16.0,         0.02),   # Ep A LEFT STAT sweep
    ("20:49:10", 321, 99.3,  0.86, -16.05,        0.007),  # Ep B far STAT
    ("20:49:11", 318, 40.8,  3.36, -16.0,         0.008),  # Ep B LEFT OFFPATH
    ("20:51:52", 471, 45.0,  2.5,  -20.6,         0.05),   # Ep C LEFT STAT
    ("20:53:45", 573, 40.0,  3.73, -12.0,         0.04),   # Ep D roundabout LEFT
    ("20:54:53", 641, 50.0,  3.9,  -24.6,         0.022),  # Ep E curve-outside STAT
    ("20:45:47", 101, 55.0,  2.0,  -(16.0 + 5.5), 0.10),   # oncoming vLead≈−5.5
    ("20:59:33", 771, 45.0,  2.23, -(16.0 + 22.0), 0.05),  # EP_2059 truck
    ("20:59:36", 771, 20.0,  3.98, -(16.0 + 22.0), 0.10),  # 771 walked off
    ("21:00:12", 802, 40.0,  2.48, -(16.0 + 18.7), 0.01),  # EP_2059 semi edge
    ("20:59:40", 782, 123.0, 0.86, -16.0,          0.01),  # Dip 2 far STAT
    ("20:59:42", 786, 84.0,  2.11, -16.0,          0.014), # Dip 2 far STAT
    ("21:06:29", 872, 109.0, 1.98, -16.0,          0.005), # EP_2106 LEFT sign
    ("21:06:46", 905, 107.0, 1.23, -16.0,          0.002), # ahead sweep
    ("21:07:39", 925, 112.0, -0.15,-16.0,          0.002), # Atlantic gas
    ("21:07:49", 940, 151.0, 0.73, -16.0,          0.01),  # near stop
  )
  for label, tid, d_rel, y_rel, v_rel, mp in cases:
    scenario = RadarScenario(v_ego=16.0)
    scenario.set_rain_hold(True)
    lead = scenario.step(1.0, vision_d_rel=d_rel, radar_points=[(tid, d_rel, y_rel, v_rel)],
                         vision_prob=mp)
    assert not lead.radar, f"{label} track {tid} latched as radar leadOne"


def test_curve_outside_sign_does_not_become_oncoming_lead():
  """~20:55 CT: sign on the outside of a left curve (~two lanes off path).

  Static (vLead≈0) and bogus oncoming Doppler must not become leadOne.
  A lead on the curve still associates.
  """
  path_x = list(CURVE_OUTSIDE_PATH_X)
  path_y = list(CURVE_OUTSIDE_PATH_Y)
  path_at = path_y_at_x(path_x, path_y, CURVE_OUTSIDE_X_M)
  d_rel = CURVE_OUTSIDE_X_M - RADAR_TO_CAMERA_M
  y_rel = -(path_at - CURVE_OUTSIDE_TWO_LANES_M)
  v_ego = 16.0
  stationary = (33, d_rel, y_rel, -v_ego)
  bogus = (34, d_rel, y_rel, -(v_ego + 18.0))
  on_curve = (11, d_rel, -path_at, -1.0)

  for raining, pts, vision_v in (
    (False, [stationary], 0.0),
    (True, [stationary], 0.0),
    (False, [bogus], -18.0),
    (True, [bogus], -18.0),
  ):
    scenario = RadarScenario(v_ego=v_ego)
    scenario.set_rain_hold(raining)
    lead = scenario.step(1.0, vision_d_rel=d_rel, radar_points=pts,
                         vision_prob=0.92, vision_v=vision_v, vision_y=-y_rel,
                         path_x=path_x, path_y=path_y)
    assert not lead.radar, f"rain={raining} latched outside-curve sign"
    assert not lead.present, f"rain={raining} followed outside-curve sign"

  scenario = RadarScenario(v_ego=v_ego)
  scenario.set_rain_hold(True)
  lead = scenario.step(1.0, vision_d_rel=d_rel, radar_points=[on_curve, stationary],
                       vision_y=path_at, path_x=path_x, path_y=path_y)
  assert lead.radar
  assert lead.radarTrackId == 11


def test_2059_large_oncoming_truck_does_not_become_lead():
  """~20:59 CT after clean 20:58: large oncoming truck must not be leadOne."""
  v_ego = 20.0
  truck = (771, 45.0, 2.23, -(v_ego + 21.9))
  for raining in (False, True):
    scenario = RadarScenario(v_ego=v_ego)
    scenario.set_rain_hold(raining)
    lead = scenario.step(1.0, vision_d_rel=45.0, radar_points=[truck],
                         vision_prob=0.10, vision_v=-(v_ego + 21.9))
    assert not lead.radar, f"rain={raining} latched 20:59 oncoming truck"
    assert not lead.present, f"rain={raining} published 20:59 truck as leadOne"


def test_far_low_prob_incumbent_does_not_hold_for_regen():
  """Second 20:59 slam: far + mp≪0.15 must not stay a rain-hold lead.

  A 99 m STAT may associate while vision is confident, then rain must drop
  it when modelProb collapses — not keep regen on furniture / too-distant.
  Contrast: 93.8 m + mp 0.978 through a range flap still holds (#201).
  """
  v_ego = 16.0
  scenario = RadarScenario(v_ego=v_ego)
  scenario.set_rain_hold(True)
  pts = [(321, 99.3, 0.86, -v_ego)]
  lead = scenario.step(1.0, vision_d_rel=99.3, radar_points=pts,
                       vision_prob=0.90, vision_v=0.0)
  assert lead.radar
  assert lead.radarTrackId == 321

  lead = scenario.step(1.1, vision_d_rel=99.3, radar_points=pts,
                       vision_prob=0.007, vision_v=0.0)
  assert not lead.radar
  assert not lead.present


def test_2102_farther_over_opposing_pack_stays_ignored():
  """Justin 21:02: several opposing + a semi farther over — no leadOne.

  Near-edge 802-class still rejected. In-path lead still associates.
  """
  v_ego = 20.0
  pack = [
    (1, 70.0, 3.0, -(v_ego + 20.0)),
    (2, 55.0, 3.2, -(v_ego + 18.0)),
    (3, 40.0, 3.5, -(v_ego + 22.0)),
    (4, 28.0, 2.9, -(v_ego + 19.0)),
    (5, 20.0, 3.3, -(v_ego + 21.0)),
  ]
  for raining in (False, True):
    scenario = RadarScenario(v_ego=v_ego)
    scenario.set_rain_hold(raining)
    lead = scenario.step(1.0, vision_d_rel=60.0, radar_points=pack,
                         vision_prob=0.40, vision_v=-(v_ego + 20.0))
    assert not lead.radar, f"rain={raining} latched 21:02 farther-over pack"
    assert not lead.present, f"rain={raining} published 21:02 opposing as leadOne"

  scenario = RadarScenario(v_ego=v_ego)
  scenario.set_rain_hold(True)
  lead = scenario.step(1.0, vision_d_rel=40.0, radar_points=[IN_PATH, *pack])
  assert lead.radar
  assert lead.radarTrackId == 11


def test_2103_mid_lane_oncoming_truck_stays_ignored():
  """~21:03 CT: oncoming truck middle of opposing lane — no regen.

  Keep with 21:02 as pass cases. Fail set is near-edge / off-path.
  """
  v_ego = 20.0
  truck = (910, 45.0, 3.7, -(v_ego + 22.0))
  for raining in (False, True):
    scenario = RadarScenario(v_ego=v_ego)
    scenario.set_rain_hold(raining)
    lead = scenario.step(1.0, vision_d_rel=45.0, radar_points=[truck],
                         vision_prob=0.40, vision_v=-(v_ego + 22.0))
    assert not lead.radar, f"rain={raining} latched 21:03 mid-lane truck"
    assert not lead.present, f"rain={raining} published 21:03 truck as leadOne"

  scenario = RadarScenario(v_ego=v_ego)
  scenario.set_rain_hold(True)
  lead = scenario.step(1.0, vision_d_rel=40.0, radar_points=[IN_PATH, truck])
  assert lead.radar
  assert lead.radarTrackId == 11


def test_ep2059_near_edge_oncoming_semi_does_not_become_lead():
  """20:59/21:00: yRel +2.23 inside old 2.5 m + oncoming vLead → no leadOne.

  21:02/21:03 mid-lane opposing (|yRel| > 2.5) stays leadOne=None.
  Oncoming reject is follow-lead only — it does not invent a new brake.
  """
  v_ego = 20.0
  near = (802, 40.0, 2.23, -(v_ego + 18.8))
  mid = (900, 50.0, 3.2, -(v_ego + 20.0))
  for raining, pts in ((True, [near]), (True, [mid]), (False, [near])):
    scenario = RadarScenario(v_ego=v_ego)
    scenario.set_rain_hold(raining)
    lead = scenario.step(1.0, vision_d_rel=pts[0][1], radar_points=pts,
                         vision_prob=0.40, vision_v=-(v_ego + 18.8))
    assert not lead.radar, f"rain={raining} pts={pts[0][0]} latched oncoming"
    assert not lead.present, f"rain={raining} pts={pts[0][0]} published leadOne"


def test_2100_close_opposing_semi_not_kept_by_rain_hold():
  """~21:00 CT: large/close opposing-lane semi. Size does not matter.

  Rain must not acquire it, must not switch an in-path hold to it, and
  must drop the same track ID if it flips to oncoming. 20:58 mid-lane
  cars stay ignored.
  """
  v_ego = 20.0
  semi_edge = (802, 28.0, 2.23, -(v_ego + 18.8))
  semi_close = (803, 25.0, 1.0, -(v_ego + 18.8))
  for pts in (semi_edge, semi_close):
    scenario = RadarScenario(v_ego=v_ego)
    scenario.set_rain_hold(True)
    lead = scenario.step(1.0, vision_d_rel=40.0, radar_points=[IN_PATH, pts])
    assert lead.radarTrackId == 11
    lead = scenario.step(1.1, vision_d_rel=pts[1], radar_points=[pts],
                         vision_prob=0.40, vision_v=-(v_ego + 18.8))
    assert not lead.radar, f"rain kept semi {pts[0]}"
    assert not lead.present, f"rain published semi {pts[0]}"

  scenario = RadarScenario(v_ego=v_ego)
  scenario.set_rain_hold(True)
  lead = scenario.step(1.0, vision_d_rel=28.0, radar_points=[(802, 28.0, 0.3, -0.4)])
  assert lead.radarTrackId == 802
  lead = scenario.step(1.1, vision_d_rel=28.0, radar_points=[semi_edge],
                       vision_prob=0.40, vision_v=-(v_ego + 18.8))
  assert not lead.radar
  assert not lead.present


def test_left_turn_straight_ahead_sign_off_path_not_lead():
  """21:06–21:07: left turn. Ego-forward / left signs / oncoming semi off path.

  yRel-only is not enough — the model path has already turned left.
  """
  path_x = list(LEFT_TURN_PATH_X)
  path_y = list(LEFT_TURN_PATH_Y)
  v_ego = 12.0
  d_rel = LEFT_TURN_X_M - RADAR_TO_CAMERA_M
  ahead = (905, d_rel, 0.0, -v_ego)
  left_sign = (872, d_rel, 2.0, -v_ego)
  semi = (880, d_rel, 0.4, -(v_ego + 16.0))
  on_path = (11, d_rel, -4.0, -1.0)
  for raining, pts, vision_v in (
    (False, [ahead], 0.0),
    (True, [ahead], 0.0),
    (True, [left_sign], 0.0),
    (True, [semi], -(v_ego + 16.0)),
  ):
    scenario = RadarScenario(v_ego=v_ego)
    scenario.set_rain_hold(raining)
    lead = scenario.step(1.0, vision_d_rel=d_rel, radar_points=pts,
                         vision_prob=0.40, vision_v=vision_v,
                         path_x=path_x, path_y=path_y)
    assert not lead.radar, f"rain={raining} latched left-turn off-path {pts[0][0]}"
    assert not lead.present, f"rain={raining} followed left-turn off-path {pts[0][0]}"

  scenario = RadarScenario(v_ego=v_ego)
  scenario.set_rain_hold(True)
  lead = scenario.step(1.0, vision_d_rel=d_rel, radar_points=[on_path, ahead, semi],
                       vision_y=4.0, path_x=path_x, path_y=path_y)
  assert lead.radar
  assert lead.radarTrackId == 11


def test_2108_gas_station_ahead_does_not_stop_in_the_road():
  """~21:08 CT: left turn, gas station / signs straight ahead → must not stop.

  Ego-forward radar (yRel≈0) while model path has already turned left.
  Rain must not publish leadOne as dRel closes (28→9 mph class).
  """
  path_x = list(ATLANTIC_LEFT_PATH_X)
  path_y = list(ATLANTIC_LEFT_PATH_Y)
  frames = (
    (12.5, 925, 40.0, 0.0),
    (10.0, 932, 22.0, 0.15),
    (4.1, 940, 9.0, -0.2),
  )
  scenario = RadarScenario(v_ego=12.5)
  scenario.set_rain_hold(True)
  for i, (v_ego, tid, d_rel, y_rel) in enumerate(frames):
    scenario.v_ego = v_ego
    lead = scenario.step(1.0 + i * 0.1, vision_d_rel=d_rel,
                         radar_points=[(tid, d_rel, y_rel, -v_ego)],
                         vision_prob=0.04, path_x=path_x, path_y=path_y)
    assert not lead.radar, f"21:08 tid {tid} latched as radar lead"
    assert not lead.present, f"21:08 tid {tid} published — would stop in the road"


def test_path_collapse_blocks_new_wide_lead_keeps_centered():
  """08:57:58: collapsed lanes + absurd pathY must not start |yRel|~2.9.

  The kink still puts that right-side track on the local path, so the
  ordinary half-width gate would accept it. A centered track on the
  same broken path still associates. Healthy lane lines do not raise
  the bar. An already-owned track is not dropped when the path later
  collapses.
  """
  d_rel = 22.0 - RADAR_TO_CAMERA
  # Device y = −yRel. Right-side yRel −2.9 sits on the path at 22 m;
  # 15 m and 30 m are absurd.
  path_x = [0.0, 10.0, 15.0, 22.0, 30.0, 40.0]
  path_y_right = [0.0, -2.0, -55.0, 2.9, -70.0, -40.0]
  collapsed = [0.01, 0.02, 0.02, 0.01]
  healthy = [0.9, 0.95, 0.96, 0.9]

  blocked = RadarScenario(v_ego=16.0)
  lead = blocked.step(
    1.0, vision_d_rel=d_rel, radar_points=[(9, d_rel, -2.9, -1.0)],
    vision_v=15.0, vision_y=2.9, vision_prob=0.95,
    path_x=path_x, path_y=path_y_right, lane_probs=collapsed,
  )
  assert not lead.present

  allowed = RadarScenario(v_ego=16.0)
  lead = allowed.step(
    1.0, vision_d_rel=d_rel, radar_points=[(9, d_rel, -2.9, -1.0)],
    vision_v=15.0, vision_y=2.9, vision_prob=0.95,
    path_x=path_x, path_y=path_y_right, lane_probs=healthy,
  )
  assert lead.radar
  assert lead.radarTrackId == 9

  path_y_center = [0.0, -1.0, -55.0, -0.3, -70.0, -40.0]
  centered = RadarScenario(v_ego=16.0)
  lead = centered.step(
    1.0, vision_d_rel=d_rel, radar_points=[(4, d_rel, 0.3, -1.0)],
    vision_v=15.0, vision_y=-0.3, vision_prob=0.95,
    path_x=path_x, path_y=path_y_center, lane_probs=collapsed,
  )
  assert lead.radar
  assert lead.radarTrackId == 4

  owned = RadarScenario(v_ego=16.0)
  straight_x = [0.0, 15.0, 30.0, 45.0]
  straight_y = [0.0, 0.0, 0.0, 0.0]
  lead = owned.step(
    1.0, vision_d_rel=30.0, radar_points=[(9, 30.0, 0.2, -1.0)],
    vision_v=15.0, vision_y=-0.2, vision_prob=0.95,
    path_x=straight_x, path_y=straight_y, lane_probs=healthy,
  )
  assert lead.radar and lead.radarTrackId == 9
  lead = owned.step(
    1.1, vision_d_rel=d_rel, radar_points=[(9, d_rel, -2.9, -1.0)],
    vision_v=15.0, vision_y=2.9, vision_prob=0.95,
    path_x=path_x, path_y=path_y_right, lane_probs=collapsed,
  )
  assert lead.radar
  assert lead.radarTrackId == 9


# Oct 23 17:28 US 212: early radar lead (selfdrive/controls/lib/early_radar_lead.py).
STRAIGHT_X = [float(x) for x in range(0, 200, 10)]
STRAIGHT_Y = [0.0] * len(STRAIGHT_X)


def _early_run(seconds, *, v_ego=26.8, d0=155.0, y=0.0, v_rel=-9.0, vision_prob=0.1,
               vision_d=None, vision_v=None, path=True, v_rel_after=None, switch_s=None, track_s=None):
  scenario = RadarScenario(v_ego=v_ego)
  scenario.set_radar_enabled(False)
  leads = []
  d = d0
  dt = 0.05
  for k in range(int(seconds / dt)):
    t = 1.0 + k * dt
    vr = v_rel if (switch_s is None or k * dt < switch_s) else v_rel_after
    pts = [(5, d, y, vr)] if (track_s is None or k * dt < track_s) else []
    vd = d if vision_d is None else vision_d
    lead = scenario.step(t, vision_d_rel=vd, radar_points=pts, vision_v=vision_v, vision_prob=vision_prob,
                         path_x=STRAIGHT_X if path else None, path_y=STRAIGHT_Y if path else None)
    leads.append((k * dt, bool(lead.present), bool(lead.radar), int(lead.radarTrackId), float(lead.dRel)))
    d += vr * dt
  return leads


def test_early_lone_fast_closing_track_becomes_lead_after_persistence():
  leads = _early_run(4.0)
  early = [x for x in leads if x[1] and x[2] and x[3] == 5]
  assert early, "lone in-path closing track never taken"
  assert early[0][0] >= 1.4  # not before it has persisted
  assert early[0][0] <= 1.8
  assert early[0][4] > 130.0  # long before a camera match at ~85 m


@pytest.mark.parametrize("kw", [
  {"v_rel": -26.8},          # stationary return: bridge, overhead sign, stopped car
  {"y": 3.5},                # adjacent lane
  {"v_rel": -2.5},           # slow close: the normal path handles it
  {"d0": 190.0, "v_rel": -5.0},  # beyond range
  {"d0": 150.0, "v_rel": -4.5},  # time-to-contact over 20 s
  {"v_ego": 12.0, "v_rel": -5.0, "d0": 80.0},  # town speed
  {"path": False},           # no model path
  {"track_s": 1.0},          # one-second blip
])
def test_early_lead_gates_reject(kw):
  leads = _early_run(4.0, **kw)
  assert not any(x[2] and x[3] == 5 for x in leads)


def test_early_lead_is_held_once_speed_matched():
  leads = _early_run(6.0, v_rel_after=-0.5, switch_s=2.5)
  taken = [x for x in leads if x[2] and x[3] == 5]
  assert taken
  first = taken[0][0]
  assert all(x[2] and x[3] == 5 for x in leads if x[0] >= first)


def test_far_vision_lead_with_wrong_speed_matches_slower_radar():
  # Camera at the right distance but ~10 m/s too fast: stock association
  # refuses on velocity. After persistence radar wins.
  leads = _early_run(4.0, vision_prob=0.95, vision_v=26.5, d0=110.0)
  assert not leads[5][2]
  assert any(x[2] and x[3] == 5 for x in leads if x[0] >= 1.5)


def test_far_vision_lead_slower_than_radar_is_not_overridden():
  # Radar faster than vision is not a brake reason; stays as before.
  leads = _early_run(4.0, vision_prob=0.95, vision_v=10.0, d0=110.0, v_rel=-5.0)
  assert not any(x[2] and x[3] == 5 for x in leads)
