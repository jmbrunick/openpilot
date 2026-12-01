"""RedLightPath.step end to end on synthetic frames: gates, region, streak, budget."""
import numpy as np
import pytest

from openpilot.selfdrive.redlightpathd import gate as g
from openpilot.selfdrive.redlightpathd import pathregion as pr
from openpilot.selfdrive.redlightpathd import redlightpathd as rd

CAM = pr.camera_for_width(1928)
CAM_H = 1.22
CAP = g.max_ms_from_param(70)
CALIB = (0.0, 0.0, 0.0, CAM_H)
UNKNOWN = g.MapResult(g.MAP_UNKNOWN, -1.0, 150.0)
AHEAD = g.MapResult(g.MAP_SIGNAL_AHEAD, 120.0, 150.0)
NONE = g.MapResult(g.MAP_NONE, -1.0, 150.0)


def path():
  x = np.linspace(0.0, 192.0, 33)
  return pr.path_from_lists(x, np.zeros(33), np.full(33, CAM_H), CAM_H)


def frame(heads=(), width=1928, height=1208):
  """NV12-like half-res planes with lit red lamps at (distance m, lateral m, head height m)."""
  y = np.full((height // 2, width // 2), 70, dtype=np.uint8)
  u = np.full((height // 2, width // 2), 128, dtype=np.uint8)
  v = np.full((height // 2, width // 2), 128, dtype=np.uint8)
  for d, lat, h in heads:
    size = CAM.focal * pr.LENS_M / d                       # full-res lens diameter
    px = int(CAM.cx + CAM.focal * lat / d)
    py = int(CAM.cy + CAM.focal * (CAM_H - h) / d)
    r = max(2, int(round(size / 4.0)))                      # half-res radius
    cx, cy = px // 2, py // 2
    y[cy - r:cy + r, cx - r:cx + r] = 230
    u[cy - r:cy + r, cx - r:cx + r] = 98                    # u - 128 = -30
    v[cy - r:cy + r, cx - r:cx + r] = 228                   # v - 128 = +100
  return (y, u, v), width


class Frames:
  def __init__(self, fr):
    self.fr = fr
    self.calls = 0

  def __call__(self, now):
    self.calls += 1
    return (self.fr, "") if self.fr is not None else (None, "no_frame")


def step(core, frames, now=0.0, speed=10.0, map_res=UNKNOWN, p="default", max_ms=CAP):
  return core.step(now, speed=speed, max_ms=max_ms, map_fn=lambda: map_res,
                   path=path() if p == "default" else p, calib=CALIB, frame_fn=frames)


def test_red_head_in_our_lane_is_found():
  core = rd.RedLightPath()
  out = step(core, Frames(frame([(60.0, 0.2, 5.3)])))
  assert out["gate"] == g.CHECKED
  assert out["redInPath"] and out["headsInPath"] == 1 and out["redTotal"] == 1
  assert out["distM"] == pytest.approx(60.0, rel=0.12)
  assert out["pathM"] == out["distM"]
  assert abs(out["lateralM"]) < 0.8
  assert 0.0 < out["confidence"] <= 1.0
  assert out["pickSize"] > 0 and out["pickX"] > 0 and out["pickY"] > 0
  assert out["speed"] == 10.0 and out["maxSpeed"] == pytest.approx(CAP)
  assert "head(" in out["reason"]


def test_adjacent_and_turn_lane_heads_are_checked_but_not_in_path():
  core = rd.RedLightPath()
  out = step(core, Frames(frame([(50.0, 3.5, 5.3), (50.0, -3.5, 5.3)])))
  assert out["gate"] == g.CHECKED
  assert out["redTotal"] == 2 and out["headsInPath"] == 0 and not out["redInPath"]
  assert out["distM"] == -1.0 and out["confidence"] == 0.0


def test_pick_is_our_lane_head_among_several():
  core = rd.RedLightPath()
  out = step(core, Frames(frame([(40.0, -3.5, 5.3), (75.0, 0.1, 5.3), (45.0, 3.5, 5.3)])))
  assert out["redInPath"] and out["headsInPath"] == 1 and out["redTotal"] == 3
  assert out["distM"] == pytest.approx(75.0, rel=0.12)


def test_streak_builds_and_resets_and_raises_confidence():
  core = rd.RedLightPath()
  fr = Frames(frame([(60.0, 0.0, 5.3)]))
  confs = []
  for i in range(3):
    out = step(core, fr, now=float(i))
    assert out["streak"] == i + 1
    confs.append(out["confidence"])
  assert confs[0] < confs[1] < confs[2]
  out = step(core, Frames(frame([])), now=3.0)
  assert out["gate"] == g.CHECKED and not out["redInPath"] and out["streak"] == 0
  assert step(core, fr, now=4.0)["streak"] == 1


def test_speed_gate_skips_before_map_and_camera():
  core = rd.RedLightPath()
  fr = Frames(frame([(60.0, 0.0, 5.3)]))
  called = []
  out = core.step(0.0, speed=75 * g.MPH, max_ms=CAP, map_fn=lambda: called.append(1) or AHEAD,
                  path=path(), calib=CALIB, frame_fn=fr)
  assert out["gate"] == g.SKIPPED_SPEED and not out["redInPath"]
  assert fr.calls == 0 and not called
  out = step(core, fr, speed=65 * g.MPH, max_ms=g.max_ms_from_param(60))
  assert out["gate"] == g.SKIPPED_SPEED and fr.calls == 0
  assert step(core, fr, speed=None)["gate"] == g.NO_DATA and fr.calls == 0


def test_speed_gate_resets_streak():
  core = rd.RedLightPath()
  fr = Frames(frame([(60.0, 0.0, 5.3)]))
  step(core, fr)
  step(core, fr, now=1.0)
  assert core.streak == 2
  step(core, fr, now=2.0, speed=80 * g.MPH)
  assert core.streak == 0


def test_map_gate_skips_camera_when_no_signal_ahead():
  core = rd.RedLightPath()
  fr = Frames(frame([(60.0, 0.0, 5.3)]))
  out = step(core, fr, map_res=NONE)
  assert out["gate"] == g.SKIPPED_NO_MAP_SIGNAL and out["mapState"] == g.MAP_NONE
  assert fr.calls == 0 and not out["redInPath"]


def test_map_signal_ahead_and_unknown_both_check():
  for res in (AHEAD, UNKNOWN):
    core = rd.RedLightPath()
    fr = Frames(frame([(60.0, 0.0, 5.3)]))
    out = step(core, fr, map_res=res)
    assert out["gate"] == g.CHECKED and fr.calls == 1 and out["redInPath"]
    assert out["mapState"] == res.state and out["mapSignalM"] == res.signal_m and out["mapRangeM"] == res.range_m


def test_missing_inputs_are_no_data_not_a_check():
  core = rd.RedLightPath()
  out = step(core, Frames(None))
  assert out["gate"] == g.NO_DATA and out["frameReason"] == "no_frame" and not out["redInPath"]
  fr = Frames(frame([(60.0, 0.0, 5.3)]))
  out = step(core, fr, p=None)
  assert out["gate"] == g.NO_DATA and out["frameReason"] == "no_path" and fr.calls == 0
  out = step(core, Frames(frame([], width=1928)), p=path())
  assert out["gate"] == g.CHECKED


def test_unknown_camera_size_is_no_data():
  core = rd.RedLightPath()
  out = step(core, Frames(((np.zeros((10, 10), np.uint8),) * 3, 20)))
  assert out["gate"] == g.NO_DATA and out["frameReason"] == "unknown_camera"


def test_scan_over_budget_three_times_pauses_the_check(monkeypatch):
  monkeypatch.setattr(rd, "BUDGET_MS", -1.0)
  core = rd.RedLightPath()
  fr = Frames(frame([(60.0, 0.0, 5.3)]))
  for i in range(3):
    assert step(core, fr, now=float(i))["gate"] == g.CHECKED
  calls = fr.calls
  out = step(core, fr, now=3.0)
  assert out["gate"] == g.NO_DATA and out["frameReason"] == "budget_pause" and fr.calls == calls
  assert step(core, fr, now=3.0 + rd.BUDGET_PAUSE_S + 0.1)["gate"] == g.CHECKED


def test_scan_time_is_small_on_a_full_frame():
  core = rd.RedLightPath()
  fr = Frames(frame([(60.0, 0.0, 5.3)]))
  step(core, fr)
  times = [step(core, fr, now=float(i))["scanMs"] for i in range(5)]
  assert min(times) < rd.BUDGET_MS


def test_blank_out_matches_the_schema():
  import re
  from pathlib import Path
  custom = (Path(__file__).resolve().parents[3] / "cereal/custom.capnp").read_text()
  body = custom.split("struct RedLightPathNAP", 1)[1].split("\n}", 1)[0]
  fields = set(re.findall(r"^\s+(\w+) @\d+ :", body, re.M))
  assert set(rd.blank_out()) == fields
