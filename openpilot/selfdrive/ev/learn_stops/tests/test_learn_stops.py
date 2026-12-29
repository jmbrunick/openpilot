import math

from openpilot.common.constants import CV
from openpilot.selfdrive.ev.learn_stops import (
  PHASE_SLOWING,
  PHASE_STOPPED,
  ApproachTick,
  FrameDetection,
  SlowStopLearner,
  approve_entry,
  format_review_table,
  list_review_items,
  project_observed_position,
  remove_entry,
)
from openpilot.selfdrive.ev.map_bundle import KIND_SIGNAL, KIND_STOP, local_xy
from openpilot.selfdrive.ev.map_personal import PersonalMapStore


def test_tx188_ramp_stop_sign_replay_places_at_observed_position_with_blinker(tmp_path):
  """Replay the US 77 NB -> TX 188 ramp missing stop sign near (28.03725, -97.53020).

  Car approaches northbound (0 deg), turns blinker on before slowing from 10->5 mph,
  observes the stop sign ahead and slightly to the right on 4 frames, and comes to a stop.
  Learned stop MUST land at the sign's observed coordinates (not where the car was)
  and keep the pre-turn heading (0 deg).
  """
  sign_lat, sign_lon = 28.03725, -97.53020
  store = PersonalMapStore(str(tmp_path / "map_user.sqlite"))
  try:
    learner = SlowStopLearner(store, drive_id="0000008f--49022096b1", record_only=True)
    # 1. Cruising at 15 mph northbound, no blinker -> captures pre-turn heading 0 deg
    learner.step(
      ApproachTick(t=1.0, lat=28.03650, lon=-97.53023, heading=0.0, speed_ms=15.0 * CV.MPH_TO_MS, road_name="US 77 NB Ramp"),
      lambda _phase: [],
    )

    # 2. Slowing through 10 -> 5 mph with blinker ON and slight turn in car heading
    phases_seen = []
    frames = [
      (2.0, 9.5, 22.0, 3.5, 0.82),
      (2.3, 8.2, 17.0, 3.5, 0.88),
      (2.6, 6.8, 12.0, 3.5, 0.92),
      (2.9, 5.4, 8.0, 3.5, 0.95),
    ]
    saved_rows = []
    for t, mph, fwd_m, lat_m, score in frames:
      # Place car backward from the actual sign along 0 deg so projection lands on sign_lat, sign_lon
      car_lat, car_lon = project_observed_position(sign_lat, sign_lon, 0.0, -fwd_m, -lat_m)
      tick = ApproachTick(
        t=t, lat=car_lat, lon=car_lon, heading=0.0, speed_ms=mph * CV.MPH_TO_MS,
        blinker_on=True, road_name="US 77 NB Ramp",
      )
      def _chk(phase, fm=fwd_m, lm=lat_m, sc=score):
        phases_seen.append(phase)
        return [FrameDetection(KIND_STOP, sc, fm, lm, thumb_path="/data/media/0/ev/thumbs/tx188.jpg")]
      saved_rows.extend(learner.step(tick, _chk))

    assert phases_seen and all(p == PHASE_SLOWING for p in phases_seen)
    assert len(saved_rows) == 1
    row = saved_rows[0]
    assert row.status == "pending"  # starts in record-only pending mode
    assert abs(row.heading - 0.0) < 1.0  # pre-turn heading preserved despite blinker
    f_err, r_err = local_xy(sign_lat, sign_lon, 0.0, row.lat, row.lon)
    assert math.hypot(f_err, r_err) < 1.0  # placed at OBSERVED sign position, NOT car position!

    # Review list & approval/removal with tombstone
    items = list_review_items(store, status="pending")
    assert len(items) == 1 and "US 77 NB Ramp" in items[0].road_name
    table = format_review_table(items)
    assert "US 77 NB Ramp" in table and "tx188.jpg" in table
    assert approve_entry(store, row.id)
    assert len(list_review_items(store, status="active")) == 1
    assert remove_entry(store, row.id)
    assert len(list_review_items(store)) == 0
  finally:
    store.close()


def test_full_stop_fallback_checks_stoplights_only_and_derives_stop_line(tmp_path):
  store = PersonalMapStore(str(tmp_path / "map_user.sqlite"))
  try:
    learner = SlowStopLearner(store, drive_id="d_sig", record_only=False)
    # Slowing window finds nothing
    learner.step(ApproachTick(t=1.0, lat=45.3145, lon=-95.6000, heading=90.0, speed_ms=15.0 * CV.MPH_TO_MS), lambda _: [])
    learner.step(ApproachTick(t=2.0, lat=45.3145, lon=-95.5998, heading=90.0, speed_ms=7.0 * CV.MPH_TO_MS), lambda _: [])

    # Full stop: even if a stop sign detection is passed, full stop MUST ignore it and only accept stoplights!
    saved = []
    for k in range(2):
      tick = ApproachTick(t=3.0 + k * 0.5, lat=45.3145, lon=-95.5995, heading=90.0, speed_ms=0.1, road_name="Atlantic Ave")
      def _stopped_chk(phase):
        assert phase == PHASE_STOPPED
        return [
          FrameDetection(KIND_STOP, 0.99, 10.0, 2.0),  # must be ignored at full stop!
          FrameDetection(KIND_SIGNAL, 0.85, 25.0, 0.0, color="red"),
        ]
      saved.extend(learner.step(tick, _stopped_chk))

    assert len(saved) == 1
    assert saved[0].kind == KIND_SIGNAL
    assert saved[0].stop_line_lat is not None and saved[0].stop_line_lon is not None
    # Stop line is ~12 m before the observed signal along heading 90 deg
    f_sl, _ = local_xy(saved[0].stop_line_lat, saved[0].stop_line_lon, 90.0, saved[0].lat, saved[0].lon)
    assert 10.0 < f_sl < 14.0
  finally:
    store.close()


def test_exclusions_lead_parking_reverse_and_poor_gps(tmp_path):
  store = PersonalMapStore(str(tmp_path / "map_user.sqlite"))
  try:
    learner = SlowStopLearner(store, drive_id="d_ex")
    called = 0
    def _chk(_):
      nonlocal called
      called += 1
      return [FrameDetection(KIND_STOP, 0.95, 12.0, 3.0)]

    # Lead within 60 m -> excluded
    learner.step(ApproachTick(t=1.0, lat=45.0, lon=-95.0, heading=0.0, speed_ms=7.0 * CV.MPH_TO_MS, lead_present=True, lead_dist_m=30.0), _chk)
    # Parking lot -> excluded
    learner.step(ApproachTick(t=2.0, lat=45.0, lon=-95.0, heading=0.0, speed_ms=7.0 * CV.MPH_TO_MS, highway="parking_aisle"), _chk)
    # Reverse -> excluded
    learner.step(ApproachTick(t=3.0, lat=45.0, lon=-95.0, heading=0.0, speed_ms=7.0 * CV.MPH_TO_MS, in_reverse=True), _chk)
    # Poor GPS (> 12 m) -> excluded
    learner.step(ApproachTick(t=4.0, lat=45.0, lon=-95.0, heading=0.0, speed_ms=7.0 * CV.MPH_TO_MS, gps_acc_m=18.0), _chk)
    # Already mapped -> excluded
    learner.step(ApproachTick(t=5.0, lat=45.0, lon=-95.0, heading=0.0, speed_ms=7.0 * CV.MPH_TO_MS, mapped_control_ahead=True), _chk)
    assert called == 0
  finally:
    store.close()


def test_yellow_light_requires_3_consecutive_frames(tmp_path):
  store = PersonalMapStore(str(tmp_path / "map_user.sqlite"))
  try:
    learner = SlowStopLearner(store, drive_id="d_yel")
    saved = []
    for k in range(3):
      tick = ApproachTick(t=1.0 + k * 0.3, lat=45.0, lon=-95.0, heading=0.0, speed_ms=(9.0 - k) * CV.MPH_TO_MS)
      res = learner.step(tick, lambda _, d=26.0 - k * 2.0: [FrameDetection(KIND_SIGNAL, 0.80, d, 0.0, color="yellow")])
      if k < 2:
        assert res == []
      saved.extend(res)
    assert len(saved) == 1 and saved[0].kind == KIND_SIGNAL
  finally:
    store.close()
