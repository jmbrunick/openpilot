from __future__ import annotations

import json
import math
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import pytest

from openpilot.selfdrive.nap.radar_align.align import (
  ALERT_HOLD_S,
  FADE_SAMPLES,
  MAX_LAT_M,
  MAX_YAW_DEG,
  MIN_SAMPLES,
  PARAM_ENABLED,
  PARAM_STATE,
  RadarAutoAlign,
  fit_huber_line,
)


class FakeParams:
  def __init__(self, initial: dict | None = None):
    self.store: dict = dict(initial or {})

  def get_bool(self, key: str) -> bool:
    if key not in self.store:
      return True if key == PARAM_ENABLED else False
    return bool(self.store[key])

  def get(self, key: str):
    return self.store.get(key)

  def put(self, key: str, value) -> None:
    self.store[key] = value


def _feed_synthetic(
  align: RadarAutoAlign,
  true_yaw_deg: float,
  true_lat_m: float,
  n: int = 90,
  d_min: float = 15.0,
  d_max: float = 95.0,
  t0: float = 10.0,
  outlier_every: int = 0,
) -> float:
  yaw = math.radians(true_yaw_deg)
  t = t0
  for i in range(n):
    frac = (i % 9) / 8.0
    d = d_min + frac * (d_max - d_min)
    y_vis = 0.0
    y_raw = y_vis + d * math.sin(yaw) + true_lat_m
    if outlier_every and (i % outlier_every == 0):
      y_raw += 2.8  # gross outlier
    align.observe_sample(
      d_rel=d, y_raw=y_raw, vision_d_rel=d, vision_y_rel=y_vis,
      vision_prob=0.92, v_ego=22.0, steer_deg=0.4, t=t, measured=True, yaw_rate=0.002,
    )
    t += 0.3
  return t


def test_fit_huber_line_rejects_outliers():
  true_yaw = math.radians(0.9)
  true_lat = 0.22
  pts = [(d, true_yaw * d + true_lat, 3.0) for d in (15.0, 25.0, 40.0, 55.0, 70.0, 85.0, 100.0)]
  # Inject one severe outlier bin
  pts.append((60.0, 3.5, 2.0))
  fit = fit_huber_line(pts)
  assert fit is not None
  yaw, lat = fit
  assert math.degrees(yaw) == pytest.approx(0.9, abs=0.08)
  assert lat == pytest.approx(0.22, abs=0.08)


def test_sample_gating_rejects_bad_conditions():
  a = RadarAutoAlign(FakeParams())
  base = {
    "d_rel": 45.0, "y_raw": 0.6, "vision_d_rel": 45.0, "vision_y_rel": 0.0,
    "vision_prob": 0.9, "v_ego": 20.0, "steer_deg": 0.5, "t": 1.0, "measured": True, "yaw_rate": 0.0,
  }
  assert not a.observe_sample(**{**base, "vision_prob": 0.5})
  assert not a.observe_sample(**{**base, "v_ego": 5.0})
  assert not a.observe_sample(**{**base, "steer_deg": 4.5})
  assert not a.observe_sample(**{**base, "yaw_rate": 0.05})
  assert not a.observe_sample(**{**base, "measured": False})
  assert not a.observe_sample(**{**base, "d_rel": 6.0, "vision_d_rel": 6.0})
  assert not a.observe_sample(**{**base, "vision_d_rel": 55.0})  # >5m range diff
  assert not a.observe_sample(**{**base, "y_raw": 5.0})          # >4m raw err
  assert a.sample_count == 0
  # Valid sample accepted, immediate repeat within 0.25s rejected
  assert a.observe_sample(**base)
  assert not a.observe_sample(**{**base, "t": 1.1})
  assert a.observe_sample(**{**base, "t": 1.3})
  assert a.sample_count == 2


def test_narrow_range_cluster_does_not_activate_or_blow_up():
  a = RadarAutoAlign(FakeParams())
  _feed_synthetic(a, true_yaw_deg=1.0, true_lat_m=0.2, n=80, d_min=112.0, d_max=119.0)
  assert a.sample_count == 80
  assert not a.confident
  assert not a.active
  assert a.correct_y(60.0, 1.0) == pytest.approx(1.0)


def test_converges_fades_in_and_corrects_points():
  p = FakeParams()
  a = RadarAutoAlign(p)
  # Before MIN_SAMPLES: not active
  _feed_synthetic(a, true_yaw_deg=0.85, true_lat_m=0.20, n=MIN_SAMPLES - 5, t0=1.0)
  assert not a.confident
  assert not a.active

  # Feed enough samples across range (with periodic outliers) to become confident & fade in
  t_end = _feed_synthetic(a, true_yaw_deg=0.85, true_lat_m=0.20, n=MIN_SAMPLES + FADE_SAMPLES + 20,
                          t0=20.0, outlier_every=11)
  assert a.confident
  assert a.confidence == pytest.approx(1.0)
  assert math.degrees(a.yaw_rad) == pytest.approx(0.85, abs=0.12)
  assert a.lat_m == pytest.approx(0.20, abs=0.10)

  # Correction brings residuals to ~0 across 20..100m without mutating input points
  raw_pts = [
    SimpleNamespace(trackId=1, dRel=20.0, yRel=20.0 * math.sin(math.radians(0.85)) + 0.20, vRel=0.0, measured=True),
    SimpleNamespace(trackId=2, dRel=80.0, yRel=80.0 * math.sin(math.radians(0.85)) + 0.20, vRel=0.0, measured=True),
  ]
  corr_pts, raw_y = a.correct_points(raw_pts, t=t_end)
  assert raw_y[1] == pytest.approx(raw_pts[0].yRel)
  assert raw_y[2] == pytest.approx(raw_pts[1].yRel)
  assert abs(corr_pts[0].yRel) < 0.10
  assert abs(corr_pts[1].yRel) < 0.15
  # Original point untouched
  assert raw_pts[1].yRel > 1.0


def test_clamps_extreme_misalignment():
  a = RadarAutoAlign(FakeParams())
  # Huge 8 deg bias (within 4m raw err at closer ranges)
  t = 1.0
  for i in range(90):
    d = 12.0 + (i % 6) * 5.0  # 12..37m
    y_raw = min(3.9, d * math.sin(math.radians(7.0)) + 1.5)
    a.observe_sample(d, y_raw, d, 0.0, 0.95, 20.0, 0.0, t)
    t += 0.3
  assert a.confident
  assert abs(math.degrees(a.yaw_rad)) <= MAX_YAW_DEG + 1e-6
  assert abs(a.lat_m) <= MAX_LAT_M + 1e-6


def test_persists_to_params_and_applies_at_startup():
  p = FakeParams()
  a1 = RadarAutoAlign(p)
  _feed_synthetic(a1, true_yaw_deg=0.90, true_lat_m=0.18, n=100, t0=1.0)
  assert a1.confident
  assert PARAM_STATE in p.store

  # New instance (next boot) applies immediately from frame 0
  a2 = RadarAutoAlign(p)
  assert a2.confident
  assert a2.confidence == pytest.approx(1.0)
  assert a2.yaw_rad == pytest.approx(a1.yaw_rad, abs=1e-5)
  assert a2.lat_m == pytest.approx(a1.lat_m, abs=1e-3)
  y_corr = a2.correct_y(60.0, 60.0 * math.sin(math.radians(0.90)) + 0.18)
  assert abs(y_corr) < 0.15

  # Corrupt JSON in Params is safely ignored
  bad = FakeParams({PARAM_STATE: "{not valid json"})
  a3 = RadarAutoAlign(bad)
  assert not a3.confident
  assert a3.yaw_rad == 0.0


def test_toggle_off_disables_correction_learning_and_alert():
  p = FakeParams({
    PARAM_ENABLED: False,
    PARAM_STATE: json.dumps({
      "version": 1, "yaw_rad": math.radians(1.2), "lat_m": 0.3,
      "samples": 120, "range_spread_m": 60.0, "confident": True,
    }),
  })
  a = RadarAutoAlign(p)
  assert not a.enabled
  assert not a.active
  assert a.correct_y(60.0, 1.5) == pytest.approx(1.5)
  assert not a.observe_sample(40.0, 1.0, 40.0, 0.0, 0.95, 20.0, 0.0, 5.0)
  assert not a.update_alert(v_ego=15.0, t=5.0)


def test_alert_triggers_once_per_drive_for_offset_or_sgu():
  # 1. Well-aligned car: never alerts
  p_ok = FakeParams({
    PARAM_STATE: json.dumps({
      "version": 1, "yaw_rad": math.radians(0.15), "lat_m": 0.05,
      "samples": 120, "range_spread_m": 60.0, "confident": True,
    }),
  })
  a_ok = RadarAutoAlign(p_ok)
  assert not a_ok.needs_adjustment()
  assert not a_ok.update_alert(v_ego=20.0, t=10.0)

  # 2. Misaligned car: waits until moving, holds for ALERT_HOLD_S, then silent forever
  p_bad = FakeParams({
    PARAM_STATE: json.dumps({
      "version": 1, "yaw_rad": math.radians(0.85), "lat_m": 0.10,
      "samples": 120, "range_spread_m": 60.0, "confident": True,
    }),
  })
  a_bad = RadarAutoAlign(p_bad)
  assert a_bad.needs_adjustment()
  assert not a_bad.update_alert(v_ego=0.0, t=10.0)          # parked
  assert a_bad.update_alert(v_ego=10.0, t=12.0)             # starts
  assert a_bad.update_alert(v_ego=10.0, t=12.0 + ALERT_HOLD_S - 0.5)
  assert not a_bad.update_alert(v_ego=10.0, t=12.0 + ALERT_HOLD_S + 0.1)
  assert not a_bad.update_alert(v_ego=10.0, t=200.0)        # never repeats

  # 3. radarTracks flag from opendbc triggers even without learned offset
  a_sgu = RadarAutoAlign(FakeParams())
  a_sgu.observe_radar(SimpleNamespace())  # older logs without the field
  a_sgu.observe_radar(SimpleNamespace(alignmentAdjustmentRequired=False))
  assert not a_sgu.sgu_needs_adjust
  a_sgu.observe_radar(SimpleNamespace(alignmentAdjustmentRequired=True))
  assert a_sgu.sgu_needs_adjust
  assert a_sgu.update_alert(v_ego=10.0, t=5.0)
  assert not a_sgu.update_alert(v_ego=10.0, t=5.0 + ALERT_HOLD_S + 0.5)

  # Turning the feature off suppresses the radar's own adjustment alert too.
  a_off = RadarAutoAlign(FakeParams({PARAM_ENABLED: False}))
  a_off.observe_radar(SimpleNamespace(alignmentAdjustmentRequired=True))
  assert not a_off.needs_adjustment()
  assert not a_off.update_alert(v_ego=10.0, t=5.0)


def test_params_and_event_wiring():
  root = Path(__file__).resolve().parents[4]
  keys = (root / "common" / "nap_params_keys.h").read_text()
  assert '{"EVRadarAutoAlign", {PERSISTENT, BOOL, "1"}}' in keys
  assert '{"EVRadarAutoAlignState", {PERSISTENT, JSON}}' in keys
  events_src = (root / "selfdrive" / "selfdrived" / "events.py").read_text()
  assert "radarAlignNeedsAdjustment" in events_src
  assert "Radar alignment needs adjustment" in events_src


def test_obstacle_stash_keeps_radar_data_interface():
  # Load just the stash method so this also runs without native openpilot libraries.
  import ast
  root = Path(__file__).resolve().parents[4]
  src = (root / "selfdrive" / "controls" / "radard.py").read_text()
  tree = ast.parse(src)
  methods = [
    node for cls in tree.body if isinstance(cls, ast.ClassDef) and cls.name == "RadarD"
    for node in cls.body if isinstance(node, ast.FunctionDef) and node.name == "_stash_obstacle"
  ]
  assert len(methods) == 1
  module = ast.Module(body=methods, type_ignores=[])
  ns: dict[str, Any] = {
    "_radar_point": lambda pt: {"dRel": pt.dRel, "yRel": pt.yRel, "trackId": pt.trackId},
    "_radar_lead": lambda lead: None,
    "_model_lead_tuples": lambda leads, xyva: [],
    "vehicle_exclusion_points": lambda *args: ([], []),
    "_cone_hint": lambda sample: None,
    "_lane_prob_min": lambda model: 1.0,
    "_path_y_std_3s": lambda model: None,
    "model_yaw_rate_right": lambda model: 0.0,
  }
  # Keep executable module annotations simple.
  exec(compile("from __future__ import annotations\n" + ast.unparse(module), "<stash>", "exec"), ns)

  params = FakeParams({PARAM_STATE: json.dumps({
    "version": 1, "yaw_rad": 0.0, "lat_m": 0.25,
    "samples": 120, "range_spread_m": 60.0, "confident": True,
  })})
  align = RadarAutoAlign(params)
  pt = SimpleNamespace(trackId=7, dRel=40.0, yRel=-1.0, vRel=0.0, measured=True)
  rr = SimpleNamespace(points=[pt])
  corrected, _ = align.correct_points(rr.points, 1.0)
  radar = SimpleNamespace(
    radar_state=None, _obstacle_dt=0.125, v_ego=20.0, _cone_sample=None,
    _obstacle_inputs=None, _obstacle_pending=True,
  )
  sm = {"modelV2": SimpleNamespace(position=None)}
  for data, expected in ((rr, -1.0), (SimpleNamespace(points=corrected), -1.25)):
    ns["_stash_obstacle"](radar, sm, data, [0.0, 50.0], [0.0, 0.0], [])
    assert radar._obstacle_inputs is not None
    assert radar._obstacle_inputs["points"][0]["yRel"] == pytest.approx(expected)
  assert pt.yRel == -1.0


def test_radard_uses_radar_tracks_without_can_subscription():
  import ast
  root = Path(__file__).resolve().parents[4]
  tree = ast.parse((root / "selfdrive" / "controls" / "radard.py").read_text())
  subscriptions = [
    ast.literal_eval(node.args[0]) for node in ast.walk(tree)
    if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and node.func.attr == "SubMaster"
  ]
  assert subscriptions == [["modelV2", "carState", "radarTracks"]]
  observers = [
    node for node in ast.walk(tree)
    if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute) and node.func.attr == "observe_radar"
  ]
  assert len(observers) == 1
