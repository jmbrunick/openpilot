"""Speed-aware read timing, stale-crop guard, budget exemption, scan rate, strips."""
from openpilot.selfdrive.speedsignd import strip_geom, two_stage as T
from openpilot.selfdrive.speedsignd.speedsignd import drop_cpu_reasons


def _tracker_with(boxes_t):
  tr = T.SignTracker()
  for t, b in boxes_t:
    tr.update([(*b, 0.5)], t)
  return tr


def test_read_px_scales_with_speed_and_defaults():
  assert T.read_px_for_speed(None) == T.CAPTURE_MIN_H
  assert T.read_px_for_speed(10.0) == 60.0
  assert T.read_px_for_speed(26.0) == 40.0
  assert 40.0 < T.read_px_for_speed(20.0) < 60.0


def test_scan_hz_one_per_12m_clamped():
  assert T.scan_hz_for_speed(None) == T.PROPOSER_HZ
  assert T.scan_hz_for_speed(24.0) == 2.0
  assert T.scan_hz_for_speed(1.0) == T.SCAN_HZ_FLOOR  # v2.1 floor below 55 mph
  assert T.scan_hz_for_speed(40.0) == T.SCAN_HZ_MAX


def test_proposer_period_uses_speed_and_burst():
  tr = T.SignTracker()
  assert abs(tr.proposer_period_s(0.0, 12.0) - 0.5) < 1e-9  # v2.1 2 Hz floor
  assert abs(tr.proposer_period_s(0.0, 28.8) - 1.0 / 2.4) < 1e-9
  tr.update([(1500, 600, 20, 25, 0.5)], 0.0)  # 1-hit track -> burst
  assert abs(tr.proposer_period_s(0.1, 12.0) - 1.0 / T.PROPOSER_BURST_HZ) < 1e-9


def test_legacy_without_speed_still_needs_60px():
  tr = _tracker_with([(0.0, (1500, 600, 40, 45)), (0.5, (1520, 590, 44, 50))])
  assert tr.capture_candidate(0.5) is None


def test_fast_speed_reads_at_40px():
  tr = _tracker_with([(0.0, (1500, 600, 36, 42)), (0.5, (1520, 590, 40, 46))])
  assert tr.capture_candidate(0.5, v_ego=27.0) is not None


def test_predicted_exit_reads_before_sign_leaves_strip_top():
  # Growing and rising toward the strip top (y=525): next frame is above it.
  tr = _tracker_with([(0.0, (1500, 560, 26, 32)), (0.5, (1540, 535, 30, 38))])
  assert tr.capture_candidate(0.5) is None  # legacy: too small
  c = tr.capture_candidate(0.5, v_ego=15.0, next_t=1.0, strip=T.STRIP_RECT)
  assert c is not None
  assert c.crop_box() == (1540, 535, 30, 38)  # measured, never predicted


def test_lost_track_is_never_cropped_stale_and_retires():
  tr = _tracker_with([(0.0, (1500, 600, 50, 70)), (0.5, (1520, 590, 55, 75))])
  tr.update([], 0.8)  # not re-measured this frame
  assert tr.capture_candidate(0.8, v_ego=25.0) is None
  tr.update([], 1.3)
  assert tr.capture_candidate(1.3) is None
  assert tr.tracks[0].done


def test_budget_exempt_only_with_confirmed_live_track():
  tr = _tracker_with([(0.0, (1500, 600, 30, 35))])
  assert not tr.budget_exempt(0.0)          # one hit
  tr.update([(1505, 598, 32, 37, 0.5)], 0.5)
  assert tr.budget_exempt(0.5)
  assert not tr.budget_exempt(2.0)          # lost
  t0 = tr.tracks[0]
  t0.reads = T.MAX_READS_PER_TRACK
  assert not tr.budget_exempt(0.5)


def test_drop_cpu_reasons_keeps_model_lag():
  assert drop_cpu_reasons("cpu-load+model-lag+cpu-budget", True) == "model-lag"
  assert drop_cpu_reasons("cpu-load+disk-stall", True) == "disk-stall"
  assert drop_cpu_reasons("cpu-load", False) == "cpu-load"


def test_strips_fallback_and_calibrated():
  assert strip_geom.strips(1928, 1208) == (T.STRIP_RECT, None)
  assert strip_geom.strips(1344, 760, rpy=[0, 0, 0]) == (T.STRIP_RECT, None)
  main, upper = strip_geom.strips(1928, 1208, rpy=[0, 0, 0])
  assert main == T.STRIP_RECT and upper is None  # no road edge
  main, upper = strip_geom.strips(1928, 1208, rpy=[0, 0, 0], edge=([0, 20, 40, 80], [4.0] * 4, 0.3))
  assert main == T.STRIP_RECT
  assert upper is not None
  x, y, w, h = upper
  assert (w, h) == (strip_geom.UPPER_W, strip_geom.UPPER_H) and y == main[1] - h and x >= main[0]
  assert abs(w / h - main[2] / main[3]) < 0.05  # same 2.75:1 proposer scale
  assert y <= 360


def test_strips_ignore_unconfident_or_left_edge():
  _, upper = strip_geom.strips(1928, 1208, rpy=[0, 0, 0], edge=([0, 40, 80], [4.0] * 3, 2.0))
  assert upper is None
  _, upper = strip_geom.strips(1928, 1208, rpy=[0, 0, 0], edge=([0, 40, 80], [-3.0] * 3, 0.3))
  assert upper is None


def test_strip_horizon_shift_is_clamped():
  main, _ = strip_geom.strips(1928, 1208, rpy=[0, 0.5, 0])
  assert abs(main[1] - T.STRIP_RECT[1]) <= strip_geom.HORIZON_MAX_DY
  assert main[1] % 2 == T.STRIP_RECT[1] % 2


def test_bank_and_union_cover_upper():
  main, upper = T.STRIP_RECT, (1200, 350, 482, 175)
  u = T.union_rect(main, upper)
  assert u[1] == 350 and u[1] + u[3] == main[1] + main[3]
  bx, by, _bw, _bh = T.frame_bank_rect(1928, 1208, u)
  assert by <= 350 and bx <= 964


# --- v2.1 ---------------------------------------------------------------

def test_v21_scan_floor_2hz_below_55mph():
  from openpilot.selfdrive.speedsignd import two_stage as ts
  assert ts.scan_hz_for_speed(8.0) == 2.0      # 18 mph
  assert ts.scan_hz_for_speed(12.0) == 2.0     # 27 mph (was 1.0)
  assert ts.scan_hz_for_speed(24.0) == 2.0
  assert ts.scan_hz_for_speed(40.0) == ts.SCAN_HZ_MAX


def test_v21_reader_next_after():
  from openpilot.selfdrive.speedsignd import two_stage as ts
  kw = {"end": 10.0, "infer_s": 0.8, "steady": 13.2, "duty_t": 11.0}
  assert ts.reader_next_after(exempt=True, empty=False, **kw) == 10.8
  assert ts.reader_next_after(exempt=True, empty=True, **kw) == 10.0
  assert ts.reader_next_after(exempt=False, empty=True, **kw) == 11.0
  assert ts.reader_next_after(exempt=False, empty=False, **kw) == 13.2


def _confirmed(ts, h=40.0):
  tr = ts.SignTracker()
  tr.update([(1500, 600, h * 0.8, h, 0.6)], 0.0)
  tr.update([(1510, 598, h * 0.8, h, 0.6)], 0.25)
  return tr


def test_v21_exempt_reads_capped_at_3():
  from openpilot.selfdrive.speedsignd import two_stage as ts
  tr = _confirmed(ts)
  t = tr.tracks[0]
  for i in range(3):
    assert tr.budget_exempt(0.25)
    t.reads = i + 1
  assert not tr.budget_exempt(0.25)


def test_v21_exempt_allows_read_while_resting():
  from openpilot.selfdrive.speedsignd import two_stage as ts
  tr = _confirmed(ts, h=70.0)
  c = ts.select_read_target(tr, [(1520, 596, 56, 72, 0.6)], 0.5, allow_read=False, allow_exempt=True)
  assert c is not None
  tr2 = _confirmed(ts, h=70.0)
  assert ts.select_read_target(tr2, [(1520, 596, 56, 72, 0.6)], 0.5, allow_read=False) is None


def test_v21_small_low_conf_read_waits_for_growth():
  from openpilot.selfdrive.speedsignd import two_stage as ts
  tr = _confirmed(ts, h=48.0)
  t = tr.tracks[0]
  tr.mark_read(t, got_mph=False, neg=False, read_h=48.0, top_conf=0.6)
  assert t.reread_h == 48.0 * ts.REREAD_GROW and not t.done
  tr.update([(1515, 597, 40, 50, 0.6)], 0.5)
  assert tr.capture_candidate(0.5) is None          # not grown enough
  tr.update([(1520, 596, 50, 62, 0.6)], 0.75)
  assert tr.capture_candidate(0.75) is t            # grown -> re-read
  tr.mark_read(t, got_mph=True, neg=False, read_h=62.0, top_conf=0.95)
  assert t.reread_h == 0.0


def test_v21_proposer_duty_cap_25pct():
  from openpilot.selfdrive.speedsignd import two_stage as ts
  d = ts.ProposerDuty()
  n = 0
  t = 0.0
  while t < 10.0:
    if d.fits(t, 1):
      d.add(t, 1)
      n += 1
    t += 0.2   # a 5 Hz burst asks for 50 passes
  assert n * ts.PROPOSER_PASS_S_DEFAULT <= 2.5 + 1e-6
  assert n == 20
  assert d.next_fit(t, 1) >= t


# --- v2.2: planned bursts ------------------------------------------------

class _S:
  def __init__(self, mph, conf):
    self.mph, self.conf = mph, conf


def _boxes_at(d_list, t_list, cx=1400.0, cy=640.0):
  out = []
  for d in d_list:
    h = T.FOCAL_PX * T.SIGN_H_M / d
    out.append((cx - h * 0.4, cy - h / 2, h * 0.8, h))
  return list(zip(t_list, out, strict=True))


def test_v22_range_and_fit():
  assert abs(T.range_m(T.FOCAL_PX * T.SIGN_H_M / 40.0) - 40.0) < 1e-6
  hist = _boxes_at([80, 70], [0.0, 0.5])
  t1, d1, closing = T.fit_range(hist, 20.0)
  assert t1 == 0.5 and closing == 20.0 and abs(d1 - 70.0) < 0.01
  # no speed -> slope fit (20 m/s)
  assert abs(T.fit_range(hist, None)[2] - 20.0) < 1e-6


def test_v22_exit_distance_from_mount_geometry():
  # Sign whose top edge is 3 m above the axis: leaves the strip top (y 525)
  # at f*3/(604-525) ~= 100 m.
  d = 60.0
  h = T.FOCAL_PX * T.SIGN_H_M / d
  y_top = T.CAM_CY - T.FOCAL_PX * 3.0 / d
  e = T.exit_distance_m((1000, y_top, h * 0.8, h), d)
  assert abs(e - T.FOCAL_PX * 3.0 / (T.CAM_CY - 525)) < 0.5
  # Low, near-centre sign: never exits the top; right edge dominates.
  assert T.exit_distance_m((1100, 620, 10, 12), 100.0) < 30.0


def test_v22_no_read_before_plan_then_burst():
  tr = T.SignTracker(target_m=40.0)
  hist = _boxes_at([90, 80, 70, 60, 50, 40, 35, 30], [0.0, 0.5, 1.0, 1.5, 2.0, 2.5, 2.75, 3.0])
  reads = []
  for t, b in hist:
    c = T.select_read_target(tr, [(*b, 0.6)], t, allow_read=True, v_ego=20.0, next_t=t + 0.5)
    if c is not None:
      reads.append((t, round(T.range_m(c.box[3]))))
      tr.mark_planned_read(c, [], c.box[3], t=t)
  assert reads, "burst never fired"
  assert reads[0][1] < 90                       # nothing on the first sighting
  assert len(reads) <= T.BURST_READS + T.FALLBACK_READS   # one sign, one plan
  assert len(tr.tracks) == 1


def test_v22_decision_rules():
  assert T.burst_decision([(45, 0.70, 60, _S(45, 0.7))]) == []                 # weak single
  assert T.burst_decision([(45, 0.90, 30, _S(45, 0.9))]) == []                 # small single
  assert T.burst_decision([(45, 0.86, 50, _S(45, 0.86))]) == []               # v2.3: < 0.88 needs 56 px
  one = _S(45, 0.9)
  assert T.burst_decision([(45, 0.90, 60, one)]) == [one]                      # strong single
  a, b = _S(35, 0.6), _S(35, 0.7)
  assert T.burst_decision([(35, 0.6, 40, a), (50, 0.6, 45, _S(50, .6)), (35, 0.7, 50, b)]) == [a, b]


def test_v22_hud_gated_and_fallback_only_after_empty_burst():
  tr = T.SignTracker(target_m=40.0)
  tr.update([(1400, 600, 30, 40, 0.6)], 0.0)
  tr.update([(1405, 598, 32, 42, 0.6)], 0.5)
  t = tr.tracks[0]
  t.planned = True
  assert tr.mark_planned_read(t, [_S(45, 0.7)], 50.0, t=1.0) == []           # held back
  assert tr.mark_planned_read(t, [_S(45, 0.72)], 52.0, t=2.0) != []          # agreement
  assert t.done and t.decided_mph == 45
  t2 = T.Track(tid=9, box=(1400, 600, 30, 40), score=.6, first_t=0, last_t=0, hits=2, planned=True)
  for i in range(T.BURST_READS):
    tr.mark_planned_read(t2, [], 50.0, t=float(i))
  assert not t2.done                                                          # one fallback allowed
  tr.mark_planned_read(t2, [], 60.0, t=4.0)
  assert t2.done


def test_v22_read_box_follows_range():
  tr = T.Track(tid=1, box=(1400, 600, 32, 40), score=.6, first_t=0, last_t=1.0)
  tr.history = [(0.5, (1390, 602, 30, 38)), (1.0, (1400, 600, 32, 40))]
  assert tr.read_box(1.0, 20.0) == tr.box
  b = tr.read_box(1.5, 20.0)
  d1 = T.range_m(40)
  assert abs(b[3] - 40 * d1 / (d1 - 10.0)) < 1e-6 and b[0] + b[2] / 2 > 1416


def test_v22_param_clamp():
  assert T.clamp_read_dist(5) == 15.0 and T.clamp_read_dist(99) == 60.0 and T.clamp_read_dist("x") == 40.0


# --- v2.3 ----------------------------------------------------------------

def _sign(cls, cc, ref=None, rc=0.0):
  from openpilot.selfdrive.speedsignd.detect_types import SpeedSign
  mph = ref if (ref is not None and rc >= 0.28) else cls
  return SpeedSign(mph=mph, conf=cc, bbox=(0, 0, 10, 10), class_mph=cls, class_conf=cc,
                   refine_mph=ref, refine_conf=rc)


def test_v23_vote_kinds_and_class_mph():
  assert T.read_vote([_sign(65, 0.70)], 52)[0::4] == (65, "class")           # OCR silent
  assert T.read_vote([_sign(30, 0.90, 30, 0.6)], 50)[0::4] == (30, "agree")
  v = T.read_vote([_sign(30, 0.895, 5, 0.295)], 55)                           # Oct 19 #9 read 3
  assert v[0] == 0 and v[4] == "clash"                                        # never votes 5 (or 30)
  assert T.read_vote([], 40)[0] == 0


def test_v23_class_pair_combines_single_needs_ocr():
  a = T.read_vote([_sign(65, 0.70)], 52)
  b = T.read_vote([_sign(65, 0.80)], 62)
  assert T.burst_decision([a]) == []                                          # class-only single: no
  out = T.burst_decision([a, b])
  assert [int(s.mph) for s in out] == [65, 65]
  lo = T.read_vote([_sign(65, 0.55)], 52)
  assert T.burst_decision([lo, b]) == []                                      # pair needs >= 0.60 each
  strong = T.read_vote([_sign(45, 0.90, 45, 0.7)], 36)
  assert [int(s.mph) for s in T.burst_decision([strong])] == [45]             # >= 0.88 at >= 35 px
  clash = T.read_vote([_sign(45, 0.95, 65, 0.9)], 80)
  assert T.burst_decision([clash, T.read_vote([_sign(65, 0.7)], 60)]) == []   # clash never pairs OCR's 65


def test_v23_extra_read_when_votes_disagree():
  v50 = T.read_vote([_sign(50, 0.7)], 40)
  v65 = T.read_vote([_sign(65, 0.7)], 50)
  assert T.burst_len([v50, v65]) == T.BURST_READS + T.EXTRA_READS
  assert T.burst_len([v65, v65]) == T.BURST_READS
  tr = T.SignTracker(target_m=40.0)
  t = T.Track(tid=1, box=(1400, 600, 30, 40), score=.6, first_t=0, last_t=0, hits=2, planned=True)
  tr.mark_planned_read(t, [_sign(50, 0.7)], 40, t=0)
  tr.mark_planned_read(t, [_sign(65, 0.62)], 45, t=1)
  tr.mark_planned_read(t, [], 50, t=2)
  assert not t.done                                                           # 4th read allowed
  out = tr.mark_planned_read(t, [_sign(65, 0.80)], 62, t=3)
  assert [int(s.mph) for s in out] == [65, 65] and t.done


def test_v23_burst_headroom_only_for_confirm_pass():
  d = T.ProposerDuty()
  for i in range(20):
    d.add(i * 0.5, 1)
  assert not d.fits(9.6, 1)
  assert d.fits(9.6, 1, T.PROPOSER_BURST_HEADROOM)


def test_v23_burst_headroom_low_speed_only():
  tr = T.SignTracker()

  class _T:
    done = neg = False
    hits = 1
    last_t = 10.0
  tr.tracks = [_T()]
  assert T.burst_headroom(tr, 10.2, 12.0) == T.PROPOSER_BURST_HEADROOM
  assert T.burst_headroom(tr, 10.2, 25.0) == 0.0
  assert T.burst_headroom(tr, 10.2, None) == 0.0
  tr.tracks[0].hits = T.TRACK_MIN_HITS
  assert T.burst_headroom(tr, 10.2, 12.0) == 0.0


class _S:
  def __init__(self, mph, conf):
    self.mph, self.conf = mph, conf


def test_v24_class_only_single_at_090():
  hi = (45, 0.91, 40.0, _S(45, 0.91), "class")
  lo = (45, 0.89, 40.0, _S(45, 0.89), "class")
  assert T.burst_decision([hi])
  assert not T.burst_decision([lo])
  clash = (45, 0.95, 60.0, _S(45, 0.95), "clash")
  assert not T.burst_decision([clash])


def test_v24_extra_read_when_ocr_silent():
  v = [(45, 0.70, 40.0, _S(45, 0.7), "class"), (0, 0.0, 40.0, None, "none"), (0, 0.0, 40.0, None, "none")]
  assert T.burst_len(v) == T.BURST_READS + T.EXTRA_ON_SILENT
  agree = [(45, 0.70, 40.0, _S(45, 0.7), "agree"), (0, 0.0, 40.0, None, "none"), (0, 0.0, 40.0, None, "none")]
  assert T.burst_len(agree) == T.BURST_READS


# --- read size floor (Oct 22 DeGraff 30 read as 50 at 20 / 23 px) ---

def test_read_size_floor_constants():
  assert T.READ_MIN_PX == 26.0 and T.READ_MAX_RANGE_M == 78.0
  assert not T.read_size_ok(None)
  assert not T.read_size_ok(20.0)                    # 101 m
  assert not T.read_size_ok(23.0)                    # 89 m
  assert not T.read_size_ok(25.0)                    # 80 m, under READ_MIN_PX
  assert T.read_size_ok(26.0)                        # 77 m
  assert T.read_size_ok(28.0)                        # 72 m: Oct 19 sign 25 read
  assert T.read_size_ok(34.0)                        # 59 m: 6:21 Benson 50
  assert T.range_m(T.READ_MIN_PX) <= T.READ_MAX_RANGE_M


def _planned_pair(h0, h1, x=1400.0, t0=0.0, t1=0.5, target_m=40.0):
  tr = T.SignTracker(target_m=target_m)
  tr.update([(x, 600, h0 * 0.8, h0, 0.9)], t0)
  tr.update([(x + 4, 598, h1 * 0.8, h1, 0.9)], t1)
  return tr


def test_planned_exit_read_needs_floor():
  """Two-hit planned track at the frame edge: v2.4 read it at any size."""
  x = T.CAPTURE_EDGE_X - 10.0
  tr = _planned_pair(20.0, 23.0, x=x)
  assert tr.capture_candidate(0.5, v_ego=15.0) is None
  assert tr.tracks[0].planned                         # still planned, just not read
  tr.update([(x + 6, 596, 34 * 0.8, 34.0, 0.9)], 1.0)
  assert tr.capture_candidate(1.0, v_ego=15.0) is tr.tracks[0]


def test_planned_burst_start_far_box_is_not_read():
  """Plan start reached (huge read distance) but the box is 89 m away."""
  tr = _planned_pair(20.0, 23.0, target_m=200.0)
  assert tr.capture_candidate(0.5, v_ego=15.0) is None
  big = _planned_pair(30.0, 34.0, target_m=200.0)
  assert big.capture_candidate(0.5, v_ego=15.0) is big.tracks[0]


def test_degraff_psA_sequence_never_reads_far():
  """Approach from 120 m: no planned read of a box farther than READ_MAX_RANGE_M."""
  tr = T.SignTracker(target_m=200.0)                 # plan as early as possible
  hist = _boxes_at([120, 101, 89, 80, 72, 66, 59, 50], [0.0, 0.5, 1.0, 1.5, 2.0, 2.5, 3.0, 3.5])
  reads = []
  for t, b in hist:
    c = T.select_read_target(tr, [(*b, 0.9)], t, allow_read=True, v_ego=15.0, next_t=t + 0.5)
    if c is not None:
      h = c.read_box(t, 15.0)[3] if c.planned else c.box[3]
      reads.append((t, h))
      tr.mark_planned_read(c, [], h, t=t)
  assert reads, "never read"
  assert all(h >= T.READ_MIN_PX and T.range_m(h) <= T.READ_MAX_RANGE_M for _t, h in reads)


def test_predicted_burst_crop_needs_floor():
  """Burst frame the proposer missed: the predicted read_box is the crop."""
  tr = T.SignTracker(target_m=40.0)
  tk = T.Track(tid=1, box=(1400, 600, 18, 22), score=.9, first_t=0.0, last_t=0.5, hits=3, planned=True, burst_n=1)
  tk.history = [(0.0, (1398, 601, 17, 21)), (0.5, (1400, 600, 18, 22))]
  tk.votes = [(0, 0.0, 22.0, None, "none")]
  tr.tracks = [tk]
  assert tk.read_box(0.8, 15.0)[3] < T.READ_MIN_PX
  assert tr.capture_candidate(0.8, v_ego=15.0) is None
  tk.box = (1400, 600, 30, 36)
  tk.history = [(0.0, (1398, 601, 28, 34)), (0.5, (1400, 600, 30, 36))]
  assert tr.capture_candidate(0.8, v_ego=15.0) is tk


def test_unplanned_early_and_edge_reads_need_floor():
  # Legacy (no target distance): edge trigger and predicted-exit early read.
  x = T.CAPTURE_EDGE_X - 5.0
  tr = _tracker_with([(0.0, (x - 10, 600, 20, 24)), (0.5, (x, 598, 21, 25))])
  assert tr.capture_candidate(0.5, v_ego=15.0) is None
  tr = _tracker_with([(0.0, (1500, 560, 20, 24)), (0.5, (1540, 535, 21, 25))])
  assert tr.capture_candidate(0.5, v_ego=15.0, next_t=1.0, strip=T.STRIP_RECT) is None
  tr = _tracker_with([(0.0, (1500, 560, 26, 32)), (0.5, (1540, 535, 30, 38))])
  assert tr.capture_candidate(0.5, v_ego=15.0, next_t=1.0, strip=T.STRIP_RECT) is not None
