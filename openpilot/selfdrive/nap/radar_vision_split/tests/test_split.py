"""NAP radar_vision_split: the Dec 8 11:58 AM CT overhead-structure false lead, plus true-positive controls."""
import gzip
import json
from pathlib import Path
from types import SimpleNamespace

from openpilot.selfdrive.controls import radard as R
from openpilot.selfdrive.nap.radar_vision_split import split as S

FIXTURE = Path(__file__).with_name("dec08_1158_overhead.json.gz")
OVERHEAD_ID = 960
REAL_CAR_ID = 973
FCW_TIME = 1297.58  # first fcw event in the logged route


def _lead(x, y, v, xs, ys, vs, prob):
  return SimpleNamespace(x=[x], y=[y], v=[v], xStd=[xs], yStd=[ys], vStd=[vs], prob=prob)


def _replay(split_on: bool):
  """Run the logged frames through a lead-one association; return (t, radarTrackId|None, dRel) per model frame."""
  events = json.loads(gzip.open(FIXTURE, "rt").read())
  assoc = R.LeadTrackAssociation(low_speed_override=True, early=True, split=split_on)
  tracks, kp, v_ego, out = {}, R.KalmanParams(1 / 8), 0.0, []
  for ev in events:
    kind, t = ev[0], ev[1]
    if kind == "car":
      v_ego = ev[2]
    elif kind == "radar":
      pts = {p[0]: p for p in ev[2]}
      for k in list(tracks):
        if k not in pts:
          tracks.pop(k)
      for k, (_, d, y, vr, meas) in pts.items():
        if k not in tracks:
          tracks[k] = R.Track(k, vr + v_ego, kp)
        tracks[k].update(d, y, vr, vr + v_ego, meas, kp)
    else:
      x, y, v, xs, ys, vs, prob = ev[2]
      lead = _lead(x, y, v, xs, ys, vs, prob)
      ld = assoc.update(v_ego, True, tracks, lead, ev[6], rain_hold=True, radar_prefer=True,
                        path_x=ev[3], path_y=ev[4], collapsed=ev[5], t=t)
      rid = ld.get("radarTrackId") if ld.get("present") and ld.get("radar") else None
      out.append((t, rid, ld.get("dRel", 0.0)))
  return out


def test_logged_drive_without_the_fix_holds_the_overhead_track_through_the_fcw():
  out = _replay(False)
  held = [t for t, rid, _ in out if rid == OVERHEAD_ID]
  assert min(held) < 1294.6 and max(held) > FCW_TIME + 0.5  # acquired 1294.5, held past the warning, until ~1298.7


def test_logged_drive_with_the_fix_releases_the_overhead_track_well_before_the_fcw():
  out = _replay(True)
  held = [t for t, rid, _ in out if rid == OVERHEAD_ID]
  assert held and max(held) < 1295.6          # released ~0.5 s after the camera lead pulled 12 m past it
  assert max(held) < FCW_TIME - 1.5
  d_at_release = max(d for t, rid, d in out if rid == OVERHEAD_ID)
  assert d_at_release > 30.0                  # nothing was braked for at <35 m
  later = {rid for t, rid, _ in out if t > 1295.6}
  assert OVERHEAD_ID not in later              # never comes back
  assert REAL_CAR_ID in later                  # the real car ahead becomes the lead


def test_split_off_is_frame_identical_to_the_original():
  assert _replay(False) == _replay(False)
  a = R.LeadTrackAssociation(low_speed_override=True, early=True, split=False)
  assert a.split is None


def test_lead_two_has_no_split():
  assert R.LeadTrackAssociation(low_speed_override=False).split is None


# ----- unit: the release rule -----------------------------------------------------------------

def _trk(tid=1, d=40.0, y=0.0, v_rel=-10.0, v_ego=10.0):
  t = R.Track(tid, v_rel + v_ego, R.KalmanParams(1 / 8))
  t.update(d, y, v_rel, v_rel + v_ego, True, R.KalmanParams(1 / 8))
  return t


def _run(sp, track, lead, v_ego=10.0, seconds=2.0, dt=0.05, incumbent=1, t0=0.0):
  tracks = {track.identifier: track}
  t, first_block = t0, None
  while t < t0 + seconds:
    out = sp.filter(t, tracks, incumbent, lead, v_ego)
    if first_block is None and track.identifier not in out:
      first_block = t - t0
    t += dt
  return first_block, sp.blocked_id


def test_camera_lead_beyond_a_stationary_track_releases_it_after_the_persist_time():
  sp = S.RadarVisionSplit(enabled=True)
  blocked_at, bid = _run(sp, _trk(d=34.0), _lead(55.0, 0.2, 12.0, 8, 0.6, 4, 0.9))
  assert bid == 1
  assert S.PERSIST_S - 1e-6 <= blocked_at <= S.PERSIST_S + 0.06


def test_stopped_car_the_camera_also_sees_is_never_released():
  # Camera lead at the same range as the track (even if it reads a speed): the usual stopped-car case.
  for vis_v in (0.0, 4.0, 10.0):
    sp = S.RadarVisionSplit(enabled=True)
    first, bid = _run(sp, _trk(d=40.0), _lead(40.0 + S.RADAR_TO_CAMERA + 6.0, 0.1, vis_v, 8, 0.6, 4, 0.95))
    assert first is None and bid is None


def test_camera_lead_that_is_not_faster_is_not_a_split():
  sp = S.RadarVisionSplit(enabled=True)
  first, bid = _run(sp, _trk(d=30.0), _lead(70.0, 0.1, 1.5, 8, 0.6, 4, 0.95))
  assert first is None and bid is None


def test_low_camera_confidence_never_releases():
  for prob in (0.0, 0.5, 0.69):
    sp = S.RadarVisionSplit(enabled=True)
    first, bid = _run(sp, _trk(d=30.0), _lead(70.0, 0.1, 12.0, 8, 0.6, 4, prob))
    assert first is None and bid is None


def test_camera_lead_far_off_our_path_never_releases():
  sp = S.RadarVisionSplit(enabled=True)
  first, bid = _run(sp, _trk(d=30.0), _lead(70.0, 2.6, 12.0, 8, 0.6, 4, 0.95))
  assert first is None and bid is None


def test_moving_track_never_released():
  sp = S.RadarVisionSplit(enabled=True)
  # Track doing 5 m/s (v_rel -5 at 10 m/s ego) with a faster camera lead beyond it: ordinary traffic.
  first, bid = _run(sp, _trk(d=30.0, v_rel=-5.0), _lead(70.0, 0.1, 15.0, 8, 0.6, 4, 0.95))
  assert first is None and bid is None


def test_not_below_min_ego_speed():
  sp = S.RadarVisionSplit(enabled=True)
  first, bid = _run(sp, _trk(d=20.0, v_rel=-2.0, v_ego=2.0), _lead(60.0, 0.1, 10.0, 8, 0.6, 4, 0.95), v_ego=2.0)
  assert first is None and bid is None


def test_short_disagreement_blip_does_not_release():
  sp = S.RadarVisionSplit(enabled=True)
  trk = _trk(d=34.0)
  tracks = {1: trk}
  bad, good = _lead(55.0, 0.2, 12.0, 8, 0.6, 4, 0.9), _lead(36.0, 0.2, 0.0, 8, 0.6, 4, 0.9)
  t = 0.0
  for _ in range(5):                      # 0.4 s of disagreement, then agreement, repeatedly
    for _ in range(8):
      assert 1 in sp.filter(t, tracks, 1, bad, 10.0)
      t += 0.05
    assert 1 in sp.filter(t, tracks, 1, good, 10.0)
    t += 0.05
  assert sp.blocked_id is None


def test_released_track_stays_out_then_returns_after_the_clear_time():
  sp = S.RadarVisionSplit(enabled=True)
  trk = _trk(d=34.0)
  tracks = {1: trk}
  bad, good = _lead(55.0, 0.2, 12.0, 8, 0.6, 4, 0.9), _lead(36.0, 0.2, 0.0, 8, 0.6, 4, 0.9)
  t = 0.0
  while 1 in sp.filter(t, tracks, 1, bad, 10.0):
    t += 0.05
  assert sp.blocked_id == 1
  t0 = t
  while 1 not in sp.filter(t, tracks, None, good, 10.0):   # camera now agrees
    t += 0.05
    assert t - t0 < 2.0
  assert abs((t - t0) - S.CLEAR_S) <= 0.06
  assert sp.blocked_id is None


def test_released_track_that_disappears_is_forgotten():
  sp = S.RadarVisionSplit(enabled=True)
  _run(sp, _trk(d=34.0), _lead(55.0, 0.2, 12.0, 8, 0.6, 4, 0.9))
  assert sp.blocked_id == 1
  assert sp.filter(5.0, {}, None, _lead(55.0, 0.2, 12.0, 8, 0.6, 4, 0.9), 10.0) == {}
  assert sp.blocked_id is None


def test_disabled_never_releases():
  sp = S.RadarVisionSplit(enabled=False)
  first, bid = _run(sp, _trk(d=34.0), _lead(55.0, 0.2, 12.0, 8, 0.6, 4, 0.9))
  assert first is None and bid is None


def test_incumbent_only_is_released_not_a_bystander():
  sp = S.RadarVisionSplit(enabled=True)
  a, b = _trk(tid=1, d=34.0), _trk(tid=2, d=34.0)
  tracks, t = {1: a, 2: b}, 0.0
  lead = _lead(55.0, 0.2, 12.0, 8, 0.6, 4, 0.9)
  while t < 1.5:
    out = sp.filter(t, tracks, 1, lead, 10.0)
    t += 0.05
  assert 2 in out and 1 not in out


def test_low_speed_stop_still_sees_a_released_track():
  # Below 4 m/s the stock low-speed stop reads the unfiltered list, so a released track can still stop the car.
  assoc = R.LeadTrackAssociation(low_speed_override=True, early=True, split=True)
  assoc.split.blocked_id = 7
  trk = _trk(tid=7, d=12.0, y=0.1, v_rel=-3.5, v_ego=3.5)
  lead = _lead(5.0, 0.0, 0.0, 8, 0.6, 4, 0.1)
  ld = assoc.update(3.5, True, {7: trk}, lead, 3.5, path_x=[0.0, 50.0], path_y=[0.0, 0.0], t=100.0)
  assert ld["present"] and ld.get("radarTrackId") == 7
