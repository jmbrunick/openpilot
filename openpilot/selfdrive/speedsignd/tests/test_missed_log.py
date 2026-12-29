"""Missed-sign crop logger: default off, one crop per map change, hard ring cap."""
from __future__ import annotations

import json
import os
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.selfdrive.speedsignd import missed_log as ml
from openpilot.selfdrive.speedsignd.nv12 import Nv12DetectCrop
from openpilot.selfdrive.speedsignd.two_stage import PROPOSER_CONF


def _rgb(value=90, h=16, w=16):
  return np.full((h, w, 3), value, np.uint8)


def _snap(score=0.42, t=2.0, *, lat=45.0, lon=-95.0, bearing=180.0, v_ego=20.0, value=90):
  rgb = _rgb(value)
  return {
    "t_mono": float(t),
    "t": 1_700_000_000.0 + float(t),
    "score": float(score),
    "bbox": [100.0, 200.0, 40.0, 20.0],
    "luma": float(value),
    "rgb": rgb,
    "lat": lat,
    "lon": lon,
    "bearing": bearing,
    "v_ego": v_ego,
  }


def _logger(tmp_path, **kw):
  log = ml.MissedLogger(root=str(tmp_path), enabled=True, **kw)
  return log


def test_constants_and_param_default_off():
  assert ml.PARAM_KEY == "NAPSignMissedLog"
  assert ml.WINDOW_S == 12.0
  assert ml.PAD_FRAC == 0.50
  assert ml.JPEG_QUALITY == 85
  assert ml.MAX_CROPS == 80
  assert ml.MAX_BYTES == 8 * 1024 * 1024
  assert PROPOSER_CONF == 0.15
  keys = Path(__file__).resolve().parents[3].joinpath("common/nap_params_keys.h").read_text(encoding="utf-8")
  assert '{"NAPSignMissedLog", {PERSISTENT, BOOL, "0"}}' in keys
  from openpilot.selfdrive.speedsignd.speedsignd import read_missed_param

  class Missing:
    def get_bool(self, _k):
      raise KeyError("absent")

  assert read_missed_param(Missing()) is False
  assert read_missed_param(SimpleNamespace(get_bool=lambda k: k == ml.PARAM_KEY)) is True


def test_disabled_does_no_io(tmp_path, monkeypatch):
  def boom(*_a, **_k):
    raise AssertionError("disk touched while NAPSignMissedLog is off")

  monkeypatch.setattr(ml.os, "makedirs", boom)
  monkeypatch.setattr(ml, "encode_jpeg", boom)
  log = ml.MissedLogger(root=str(tmp_path), enabled=False)
  log.consider(_snap(), now=2.0)
  assert log.observe_mph(55, 1.0) is False
  assert log.observe_mph(35, 2.0) is False
  assert log.keep_score(2.0) is None
  assert list(tmp_path.iterdir()) == []


def test_posted_mph_from_live_map():
  assert ml.posted_mph(None) == 0
  assert ml.posted_mph(SimpleNamespace(speedLimitValid=False, speedLimit=24.5872)) == 0
  assert ml.posted_mph(SimpleNamespace(speedLimitValid=True, speedLimit=0.0)) == 0
  assert ml.posted_mph(SimpleNamespace(speedLimitValid=True, speedLimit=55 * ml.MPH_TO_MS)) == 55
  assert ml.posted_mph(SimpleNamespace(speedLimitValid=True, speedLimit=35 * ml.MPH_TO_MS)) == 35


def test_pad_is_half_the_long_side():
  assert ml.padded_rect((100, 200, 40, 20), 1928, 1208, 0.50) == (80, 180, 80, 60)


def test_snapshot_keeps_strongest_fullres_crop():
  y = np.full((300, 400), 10, np.uint8)
  y[180:240, 80:160] = 90
  bank = Nv12DetectCrop(y=y, uv=None, frame_w=400, frame_h=300, crop=(0, 0, 400, 300))
  weak = (10, 10, 30, 30, 0.20)
  strong = (100, 200, 40, 20, 0.42)
  snap = ml.snapshot_weak(
    bank, [weak, strong], keep_score=None, t_mono=1.0, t_wall=50.0,
    lat=1.0, lon=2.0, bearing=3.0, gps_ok=True, v_ego=12.5,
  )
  assert snap is not None
  assert snap["score"] == pytest.approx(0.42)
  assert snap["rgb"].shape == (60, 80, 3)
  assert snap["luma"] == pytest.approx(90.0, abs=0.1)
  assert snap["bbox"] == [100.0, 200.0, 40.0, 20.0]
  assert ml.snapshot_weak(
    bank, [strong], keep_score=0.42, t_mono=1.0, t_wall=50.0,
    lat=1.0, lon=2.0, bearing=3.0, gps_ok=True, v_ego=12.5,
  ) is None
  assert ml.snapshot_weak(
    bank, [(100, 200, 40, 20, PROPOSER_CONF - 0.01)], keep_score=None, t_mono=1.0, t_wall=50.0,
    lat=None, lon=None, bearing=None, gps_ok=False, v_ego=None,
  ) is None
  edge = ml.snapshot_weak(
    bank, [(100, 200, 40, 20, PROPOSER_CONF)], keep_score=None, t_mono=1.0, t_wall=50.0,
    lat=None, lon=None, bearing=None, gps_ok=False, v_ego=None,
  )
  assert edge is not None and edge["score"] == pytest.approx(PROPOSER_CONF)


def test_map_change_writes_one_crop_then_clears(tmp_path):
  log = _logger(tmp_path)
  assert log.observe_mph(0, 0.0) is False
  assert log.observe_mph(55, 1.0) is False  # baseline, not a change
  log.consider(_snap(0.20, t=1.5, value=40), now=1.5)
  log.consider(_snap(0.80, t=2.0, value=90), now=2.0)
  log.consider(_snap(0.30, t=2.5, value=10), now=2.5)  # weaker than the one held
  assert log.observe_mph(55, 3.0) is False
  assert log.observe_mph(35, 4.0, controlling=False, disk_stalled=True) is True
  jpgs = list(tmp_path.glob("*.jpg"))
  assert len(jpgs) == 1
  row = json.loads((tmp_path / ml.JSONL_NAME).read_text(encoding="utf-8").strip())
  assert row["old_map_mph"] == 55 and row["new_map_mph"] == 35
  assert row["proposer_score"] == pytest.approx(0.80)
  assert row["bbox"] == [100.0, 200.0, 40.0, 20.0]
  assert row["luma"] == pytest.approx(90.0)
  assert row["lat"] == 45.0 and row["lon"] == -95.0 and row["bearing"] == 180.0
  assert row["v_ego"] == pytest.approx(20.0)
  assert row["crop_file"] == jpgs[0].name
  assert jpgs[0].read_bytes()[:2] == b"\xff\xd8"
  # One map change, one crop. The candidate is gone, so the next change writes nothing.
  assert log.observe_mph(45, 5.0) is False
  assert len(list(tmp_path.glob("*.jpg"))) == 1


def test_confirmed_read_or_stale_candidate_skips_the_write(tmp_path):
  log = _logger(tmp_path)
  log.observe_mph(55, 1.0)
  log.consider(_snap(t=2.0), now=2.0)
  log.note_confirmed(3.0)
  assert log.observe_mph(35, 4.0) is False
  assert list(tmp_path.glob("*.jpg")) == []
  # A new weak box after the confirm is still inside the 12 s confirm window.
  log.consider(_snap(t=6.0), now=6.0)
  assert log.observe_mph(45, 8.0) is False
  assert list(tmp_path.glob("*.jpg")) == []
  # Confirm window has passed, and this candidate is fresh.
  log.consider(_snap(t=16.0), now=16.0)
  assert log.observe_mph(30, 16.5) is True
  assert len(list(tmp_path.glob("*.jpg"))) == 1

  stale = _logger(tmp_path / "stale")
  stale.observe_mph(55, 0.0)
  stale.consider(_snap(t=1.0), now=1.0)
  assert stale.observe_mph(25, 1.0 + ml.WINDOW_S + 0.01) is False
  assert list((tmp_path / "stale").glob("*.jpg")) == []


def test_engaged_disk_stall_skips_write(tmp_path):
  log = _logger(tmp_path)
  log.observe_mph(55, 1.0)
  log.consider(_snap(), now=2.0)
  assert log.observe_mph(35, 3.0, controlling=True, disk_stalled=True) is False
  assert list(tmp_path.iterdir()) == []
  # Not engaged: the stall guard does not apply, same as write_jsonl.
  log.consider(_snap(t=4.0), now=4.0)
  assert log.observe_mph(45, 5.0, controlling=False, disk_stalled=True) is True
  assert len(list(tmp_path.glob("*.jpg"))) == 1


def test_ring_evicts_oldest_crops_and_respects_byte_cap(tmp_path):
  d = tmp_path / "ring"
  d.mkdir()
  for i in range(3):
    path = d / f"a{i}.jpg"
    path.write_bytes(b"x" * 100)
    os.utime(path, (1000 + i, 1000 + i))
  (d / ml.JSONL_NAME).write_text("old\n", encoding="utf-8")
  assert ml.evict_for_incoming(str(d), incoming=100, max_crops=2, max_bytes=10_000)
  assert sorted(p.name for p in d.glob("*.jpg")) == ["a2.jpg"]

  tiny = tmp_path / "bytes"
  tiny.mkdir()
  (tiny / "old.jpg").write_bytes(b"y" * 500)
  assert ml.evict_for_incoming(str(tiny), incoming=500, max_crops=80, max_bytes=600)
  assert list(tiny.glob("*.jpg")) == []

  huge = tmp_path / "jsonl"
  huge.mkdir()
  (huge / ml.JSONL_NAME).write_text(("x" * 40 + "\n") * 20, encoding="utf-8")
  assert ml.evict_for_incoming(str(huge), incoming=50, max_crops=80, max_bytes=200)
  left = (huge / ml.JSONL_NAME).stat().st_size
  assert left + 50 <= 200

  log = _logger(tmp_path / "live", max_crops=2, max_bytes=ml.MAX_BYTES)
  log.observe_mph(20, 0.0)
  for i, mph in enumerate((25, 30, 35)):
    log.consider(_snap(score=0.4 + i * 0.1, t=10 + i, value=40 + i), now=10 + i)
    assert log.observe_mph(mph, 10 + i) is True
    assert len(list((tmp_path / "live").glob("*.jpg"))) <= 2
  assert len(list((tmp_path / "live").glob("*.jpg"))) == 2
  total = sum(p.stat().st_size for p in (tmp_path / "live").iterdir() if p.is_file())
  assert total <= ml.MAX_BYTES


def test_jpeg_quality_is_85(monkeypatch):
  import cv2
  seen = {}
  real = cv2.imencode

  def wrapped(ext, img, params=None):
    seen["params"] = list(params or [])
    return real(ext, img, params)

  monkeypatch.setattr(cv2, "imencode", wrapped)
  blob = ml.encode_jpeg(_rgb(), ml.JPEG_QUALITY)
  assert blob is not None and blob[:2] == b"\xff\xd8"
  assert seen["params"][1] == 85


def test_speedsignd_wires_logger_without_a_new_subscriber():
  text = Path(__file__).resolve().parents[1].joinpath("speedsignd.py").read_text(encoding="utf-8")
  assert "missed_log" in text
  assert "NAPSignMissedLog" in text
  assert "carState" not in text
  assert '["gpsLocationExternal", "gpsLocation", "selfdriveState", "modelV2", "extrinsicsCalibration", "liveMapDataNAP"]' in text
