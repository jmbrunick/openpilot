"""Unit tests for selfdrive/ev/tesla_nav and nap_dash /api/tesla_nav endpoints."""
from __future__ import annotations

import math
import os
import stat
from types import SimpleNamespace
from urllib.parse import parse_qs, urlparse

import pytest
import requests

from openpilot.selfdrive.ev.tesla_nav.client import (
  OAUTH_SCOPES,
  build_authorize_url,
  exchange_auth_code,
  extract_auth_code,
  fetch_drive_state,
  haversine_m,
  list_vehicles,
  parse_active_route,
  refresh_access_token,
)
from openpilot.selfdrive.ev.tesla_nav.config import (
  load_config,
  load_status,
  mask_config,
  save_config,
)
from openpilot.selfdrive.ev.tesla_nav.tesla_navd import TeslaNavPoller
from openpilot.selfdrive.ev.tesla_nav.turn_speed import (
  A_COMFORT_MS2,
  DECEL_BUFFER_M,
  MAX_APPROACH_DIST_M,
  NAV_STALE_S,
  V_OFF_RAMP_MS,
  V_SHARP_TURN_MS,
  V_STANDARD_TURN_MS,
  NavTurnSpeedController,
  classify_maneuver_speed,
  kinematic_approach_speed,
)
from openpilot.selfdrive.nap_dash.tesla_nav_api import (
  TeslaNavError,
  handle_tesla_nav,
  handle_tesla_nav_exchange,
  read_tesla_nav,
)


class FakeParams:
  def __init__(self, initial=None):
    self.data = dict(initial or {})
    self.puts = []
    self.removes = []

  def get_bool(self, key):
    return bool(self.data.get(key, False))

  def put_bool(self, key, val):
    self.data[key] = bool(val)

  def get(self, key):
    return self.data.get(key)

  def put(self, key, val):
    self.data[key] = val
    self.puts.append((key, val))

  def remove(self, key):
    self.data.pop(key, None)
    self.removes.append(key)


class FakeResponse:
  def __init__(self, status_code=200, json_data=None, headers=None):
    self.status_code = status_code
    self._json = json_data
    self.headers = headers or {}

  def json(self):
    if isinstance(self._json, Exception):
      raise self._json
    return self._json


class FakeSession:
  def __init__(self, get_responses=None, post_responses=None):
    self.get_responses = list(get_responses or [])
    self.post_responses = list(post_responses or [])
    self.get_calls = []
    self.post_calls = []

  def get(self, url, **kwargs):
    self.get_calls.append((url, kwargs))
    resp = self.get_responses.pop(0)
    if isinstance(resp, Exception):
      raise resp
    return resp

  def post(self, url, **kwargs):
    self.post_calls.append((url, kwargs))
    resp = self.post_responses.pop(0)
    if isinstance(resp, Exception):
      raise resp
    return resp


# ── Config & Secret Persistence ────────────────────────────────────────────────

def test_config_atomic_save_permissions_and_masking(tmp_path):
  cfg_path = tmp_path / "tesla_nav_config.json"
  save_config({
    "client_id": "cid-123",
    "client_secret": "super-secret-9999",
    "refresh_token": "ref-token-abcd",
    "access_token": "acc-token-wxyz",
    "redirect_uri": "https://me.github.io/callback",
    "vin": "5yjsa1e26gf123456",
    "region": "EU",
    "poll_interval_s": 5,
  }, cfg_path)

  mode = stat.S_IMODE(os.stat(cfg_path).st_mode)
  assert mode == 0o600

  loaded = load_config(cfg_path)
  assert loaded["vin"] == "5YJSA1E26GF123456"
  assert loaded["region"] == "eu"
  assert loaded["poll_interval_s"] == 10  # clamped to min 10

  masked = mask_config(loaded)
  assert masked["configured"] is True
  assert masked["has_client_secret"] is True
  assert masked["client_secret_masked"] == "••••9999"
  assert masked["refresh_token_masked"] == "••••abcd"
  assert "super-secret-9999" not in str(masked)
  assert "ref-token-abcd" not in str(masked)
  assert "acc-token-wxyz" not in str(masked)


# ── OAuth2 Onboarding, Code Exchange & Token Rotation ──────────────────────────

def test_build_authorize_url_and_extract_code():
  url = build_authorize_url("my-client", "https://jb.github.io/callback")
  parsed = urlparse(url)
  qs = parse_qs(parsed.query)
  assert parsed.scheme == "https"
  assert qs["client_id"] == ["my-client"]
  assert qs["redirect_uri"] == ["https://jb.github.io/callback"]
  assert qs["scope"] == [OAUTH_SCOPES]
  assert qs["response_type"] == ["code"]

  assert extract_auth_code("https://jb.github.io/callback?code=NA_abc123&state=evnav") == "NA_abc123"
  assert extract_auth_code("code=NA_xyz789&state=evnav") == "NA_xyz789"
  assert extract_auth_code("  NA_bare_code  ") == "NA_bare_code"


def test_exchange_auth_code_and_list_vehicles(tmp_path):
  cfg_path = tmp_path / "cfg.json"
  cfg = save_config({
    "client_id": "cid",
    "client_secret": "csec",
    "redirect_uri": "https://jb.github.io/callback",
    "region": "na",
  }, cfg_path)

  sess = FakeSession(
    post_responses=[FakeResponse(200, {
      "access_token": "acc-new",
      "refresh_token": "ref-new",
      "expires_in": 3600,
    })],
    get_responses=[FakeResponse(200, {
      "response": [
        {"vin": "5YJSA1E26GF123456", "display_name": "Model S", "state": "online"},
      ],
    })],
  )

  ok, updated, err = exchange_auth_code(
    cfg,
    "https://jb.github.io/callback?code=NA_12345&state=evnav",
    session=sess,
    now=1000.0,
    config_path=cfg_path,
  )
  assert ok and err == ""
  assert updated["access_token"] == "acc-new"
  assert updated["refresh_token"] == "ref-new"
  assert updated["token_expires_at"] == 4600.0

  v_ok, vehicles, v_err = list_vehicles(updated, session=sess)
  assert v_ok and v_err == ""
  assert vehicles == [{"vin": "5YJSA1E26GF123456", "display_name": "Model S", "state": "online"}]


def test_refresh_token_rotation_and_atomic_persistence(tmp_path):
  cfg_path = tmp_path / "cfg.json"
  cfg = save_config({
    "client_id": "cid",
    "client_secret": "csec",
    "refresh_token": "old-refresh",
    "access_token": "old-access",
    "token_expires_at": 1200.0,
    "vin": "5YJSA1E26GF123456",
  }, cfg_path)

  sess = FakeSession(post_responses=[FakeResponse(200, {
    "access_token": "rotated-access",
    "refresh_token": "rotated-refresh",
    "expires_in": 7200,
  })])

  # Within 5 min (300 s) of expiry at t=950 -> triggers refresh
  ok, updated, err = refresh_access_token(cfg, session=sess, now=950.0, config_path=cfg_path)
  assert ok and err == ""
  assert updated["access_token"] == "rotated-access"
  assert updated["refresh_token"] == "rotated-refresh"
  assert updated["token_expires_at"] == 8150.0

  persisted = load_config(cfg_path)
  assert persisted["refresh_token"] == "rotated-refresh"
  assert persisted["access_token"] == "rotated-access"


def test_fetch_drive_state_401_retries_once_and_never_wakes(tmp_path):
  cfg_path = tmp_path / "cfg.json"
  cfg = save_config({
    "client_id": "cid",
    "refresh_token": "ref-1",
    "access_token": "stale-acc",
    "token_expires_at": 99999.0,
    "vin": "5YJSA1E26GF123456",
  }, cfg_path)

  sess = FakeSession(
    get_responses=[
      FakeResponse(401, {"error": "expired"}),
      FakeResponse(200, {"response": {"drive_state": {
        "active_route_latitude": 45.315,
        "active_route_longitude": -95.600,
        "active_route_destination": "Benson, MN",
      }}}),
    ],
    post_responses=[FakeResponse(200, {
      "access_token": "fresh-acc",
      "refresh_token": "ref-2",
      "expires_in": 3600,
    })],
  )

  res, updated = fetch_drive_state(cfg, session=sess, now=1000.0, config_path=cfg_path)
  assert res.ok is True
  assert updated["access_token"] == "fresh-acc"
  assert updated["refresh_token"] == "ref-2"
  assert all("/wake_up" not in u for u, _ in sess.get_calls + sess.post_calls)


# ── Poller: NavDestination Schema, >50m Dedup, 2-Miss Clear & Backoff ──────────

def test_poller_writes_navd_schema_dedups_and_clears_after_two_misses(tmp_path):
  cfg_path = tmp_path / "cfg.json"
  st_path = tmp_path / "status.json"
  save_config({
    "client_id": "cid",
    "refresh_token": "ref-1",
    "access_token": "acc-1",
    "token_expires_at": 99999.0,
    "vin": "5YJSA1E26GF123456",
    "poll_interval_s": 20,
  }, cfg_path)

  params = FakeParams({"EVTeslaNavEnabled": True})
  sess = FakeSession(get_responses=[
    # 1. Initial active route
    FakeResponse(200, {"response": {"drive_state": {
      "active_route_latitude": 45.31500,
      "active_route_longitude": -95.60000,
      "active_route_destination": "Home",
      "active_route_miles_to_arrival": 12.4,
      "active_route_minutes_to_arrival": 18,
    }}}),
    # 2. Tiny 10m jitter, same name -> should NOT rewrite NavDestination
    FakeResponse(200, {"response": {"drive_state": {
      "active_route_latitude": 45.31508,
      "active_route_longitude": -95.60000,
      "active_route_destination": "Home",
    }}}),
    # 3. >50m move -> SHOULD rewrite NavDestination
    FakeResponse(200, {"response": {"drive_state": {
      "active_route_latitude": 45.31600,
      "active_route_longitude": -95.60000,
      "active_route_destination": "Home",
    }}}),
    # 4. First empty poll -> do NOT clear yet
    FakeResponse(200, {"response": {"drive_state": {}}}),
    # 5. Second consecutive empty poll -> clear NavDestination
    FakeResponse(200, {"response": {"drive_state": {}}}),
  ])

  t = [1000.0]
  poller = TeslaNavPoller(params, config_path=cfg_path, status_path=st_path, session=sess, clock=lambda: t[0])

  st1, wait1 = poller.poll_once()
  assert st1["state"] == "active"
  assert wait1 == 20.0
  assert len(params.puts) == 1
  dest = params.get("NavDestination")
  assert dest == {"latitude": 45.315, "longitude": -95.6, "place_name": "Home"}
  # Exact navd.py access pattern:
  assert (dest["longitude"], dest["latitude"]) == (-95.6, 45.315)

  assert haversine_m(45.31500, -95.6, 45.31508, -95.6) < 50.0
  poller.poll_once()
  assert len(params.puts) == 1  # deduped

  assert haversine_m(45.31500, -95.6, 45.31600, -95.6) > 50.0
  poller.poll_once()
  assert len(params.puts) == 2  # rewritten

  poller.poll_once()
  assert len(params.removes) == 0  # 1st miss does not wipe active route

  poller.poll_once()
  assert params.removes == ["NavDestination"]
  assert params.get("NavDestination") is None


def test_poller_backoff_on_408_429_and_network_error(tmp_path):
  cfg_path = tmp_path / "cfg.json"
  st_path = tmp_path / "status.json"
  save_config({
    "client_id": "cid",
    "refresh_token": "ref-1",
    "access_token": "acc-1",
    "token_expires_at": 99999.0,
    "vin": "5YJSA1E26GF123456",
    "poll_interval_s": 20,
  }, cfg_path)

  params = FakeParams({"EVTeslaNavEnabled": True, "NavDestination": {"latitude": 45.0, "longitude": -95.0}})
  sess = FakeSession(get_responses=[
    FakeResponse(408),
    FakeResponse(429, headers={"Retry-After": "90"}),
    requests.Timeout("timed out"),
  ])

  poller = TeslaNavPoller(params, config_path=cfg_path, status_path=st_path, session=sess, clock=lambda: 2000.0)

  st408, w1 = poller.poll_once()
  assert st408["state"] == "offline"
  assert w1 == 30.0
  assert params.get("NavDestination") is not None  # preserved on error

  st429, w2 = poller.poll_once()
  assert st429["state"] == "rate_limited"
  assert w2 == 90.0

  st_net, w3 = poller.poll_once()
  assert st_net["state"] == "error"
  assert w3 == 180.0
  assert load_status(st_path)["api_calls"] == 3


def test_parse_active_route_rejects_null_island_and_bad_coords():
  assert parse_active_route({"active_route_latitude": 0.0, "active_route_longitude": 0.0}) is None
  assert parse_active_route({"active_route_latitude": 95.0, "active_route_longitude": -95.0}) is None
  assert parse_active_route({"active_route_latitude": float("nan"), "active_route_longitude": -95.0}) is None


# ── Pre-Turn / Exit Speed Ceiling (turn_speed.py) ──────────────────────────────

def test_classify_maneuver_speeds():
  assert classify_maneuver_speed("turn", "sharp left") == V_SHARP_TURN_MS
  assert classify_maneuver_speed("uturn", "uturn") == V_SHARP_TURN_MS
  assert classify_maneuver_speed("turn", "left") == V_STANDARD_TURN_MS
  assert classify_maneuver_speed("turn", "right") == V_STANDARD_TURN_MS
  assert classify_maneuver_speed("roundabout", "right") == V_STANDARD_TURN_MS
  assert classify_maneuver_speed("off ramp", "slight right") == V_OFF_RAMP_MS
  assert classify_maneuver_speed("fork", "right") == pytest.approx(15.5)
  assert classify_maneuver_speed("turn", "slight left") == pytest.approx(13.5)

  # Straight / continue / merge / unknown must NEVER cap speed
  for m_type, m_mod in [
    ("continue", "straight"),
    ("turn", "straight"),
    ("fork", "straight"),
    ("merge", "slight left"),
    ("new name", ""),
    ("depart", "left"),
    ("unknown_future_type", "left"),
    ("", ""),
  ]:
    assert classify_maneuver_speed(m_type, m_mod) is None


def test_turn_speed_controller_kinematic_curve_and_guards():
  ctrl = NavTurnSpeedController()
  v_cruise = 25.0  # ~56 mph

  # Far away (>260 m) -> no cap
  r_far = ctrl.update(
    valid=True, maneuver_type="turn", maneuver_modifier="right",
    maneuver_distance_m=MAX_APPROACH_DIST_M + 20.0, v_ego=25.0, v_cruise=v_cruise, dt=0.05,
  )
  assert r_far.v_cap_ms is None and not r_far.active

  # Stale message -> no cap (never phantom-brake)
  r_stale = ctrl.update(
    valid=True, maneuver_type="turn", maneuver_modifier="right",
    maneuver_distance_m=50.0, v_ego=25.0, v_cruise=v_cruise, dt=0.05, age_s=NAV_STALE_S + 0.5,
  )
  assert r_stale.v_cap_ms is None

  # Invalid message -> no cap
  r_inv = ctrl.update(
    valid=False, maneuver_type="turn", maneuver_modifier="right",
    maneuver_distance_m=50.0, v_ego=25.0, v_cruise=v_cruise, dt=0.05,
  )
  assert r_inv.v_cap_ms is None

  # Approaching right turn: smooth kinematic decel, never exceeds v_cruise
  expected_at_60 = kinematic_approach_speed(60.0, V_STANDARD_TURN_MS, a_comfort_ms2=A_COMFORT_MS2, buffer_m=DECEL_BUFFER_M)
  assert expected_at_60 == pytest.approx(math.sqrt(7.0**2 + 2.0 * A_COMFORT_MS2 * (60.0 - DECEL_BUFFER_M)))

  prev_cap = v_cruise
  for step in range(80):
    dist = 180.0 - step * 2.0
    res = ctrl.update(
      valid=True, maneuver_type="turn", maneuver_modifier="right",
      maneuver_distance_m=dist, v_ego=prev_cap, v_cruise=v_cruise, dt=0.1,
    )
    if res.v_cap_ms is not None:
      assert res.v_cap_ms <= v_cruise
      assert res.v_cap_ms >= V_STANDARD_TURN_MS - 1e-6
      prev_cap = res.v_cap_ms

  # Near apex (<= buffer_m), cap converges to V_STANDARD_TURN_MS
  for _ in range(40):
    res = ctrl.update(
      valid=True, maneuver_type="turn", maneuver_modifier="right",
      maneuver_distance_m=8.0, v_ego=prev_cap, v_cruise=v_cruise, dt=0.1,
    )
    assert res.v_cap_ms is not None
    prev_cap = res.v_cap_ms
  assert prev_cap == pytest.approx(V_STANDARD_TURN_MS, abs=0.05)

  # After turn clears (distance jumps to next far maneuver), cap releases smoothly upward
  r_rel = ctrl.update(
    valid=True, maneuver_type="turn", maneuver_modifier="left",
    maneuver_distance_m=500.0, v_ego=7.0, v_cruise=v_cruise, dt=0.1,
  )
  assert r_rel.v_cap_ms is not None and r_rel.v_cap_ms > V_STANDARD_TURN_MS


def test_turn_speed_update_from_sm_handles_submaster_and_dict():
  ctrl = NavTurnSpeedController()
  nav = SimpleNamespace(maneuverType="off ramp", maneuverModifier="right", maneuverDistance=80.0)
  sm = SimpleNamespace(
    services={"navInstruction": True},
    valid={"navInstruction": True},
    alive={"navInstruction": True},
    logMonoTime={"navInstruction": int(100.0 * 1e9), "modelV2": int(101.0 * 1e9)},
  )
  # Make sm subscriptable
  class FakeSM:
    services = sm.services
    valid = sm.valid
    alive = sm.alive
    logMonoTime = sm.logMonoTime
    def __getitem__(self, k):
      return nav

  cap = ctrl.update_from_sm(FakeSM(), v_ego=30.0, v_cruise=30.0, dt=0.05)
  assert cap is not None and cap < 30.0

  # Plain dict without navInstruction (e.g. legacy planner tests) -> returns None cleanly
  ctrl.reset()
  assert ctrl.update_from_sm({"carState": object()}, v_ego=20.0, v_cruise=20.0, dt=0.05) is None


# ── nap_dash /api/tesla_nav & /api/tesla_nav/exchange ──────────────────────────

def test_nap_dash_tesla_nav_api_and_exchange(tmp_path):
  cfg_path = tmp_path / "cfg.json"
  st_path = tmp_path / "st.json"
  params = FakeParams({"EVNavTurnSlowEnabled": True})

  # Save Step 1 app info -> generates authorize_url, masks secret
  s1 = handle_tesla_nav({
    "action": "save",
    "client_id": "app-123",
    "client_secret": "my-secret-7777",
    "redirect_uri": "https://jb.github.io/callback",
    "region": "na",
  }, params, config_path=cfg_path, status_path=st_path)
  assert "fleet-auth.prd.vn.cloud.tesla.com/oauth2/v3/authorize" in s1["authorize_url"]
  assert s1["config"]["client_secret_masked"] == "••••7777"
  assert "my-secret-7777" not in str(s1)

  # Re-saving with empty client_secret preserves stored secret
  s1b = handle_tesla_nav({
    "action": "save",
    "client_id": "app-123",
    "client_secret": "",
    "poll_interval_s": 25,
  }, params, config_path=cfg_path, status_path=st_path)
  assert s1b["config"]["has_client_secret"] is True
  assert s1b["config"]["poll_interval_s"] == 25

  # Invalid VIN raises TeslaNavError
  with pytest.raises(TeslaNavError):
    handle_tesla_nav({"action": "save", "vin": "SHORT"}, params, config_path=cfg_path, status_path=st_path)

  # Guided Step 2 exchange -> exchanges code & auto-selects single Tesla VIN
  sess = FakeSession(
    post_responses=[FakeResponse(200, {
      "access_token": "tok-access-1",
      "refresh_token": "tok-refresh-8888",
      "expires_in": 3600,
    })],
    get_responses=[FakeResponse(200, {
      "response": [{"vin": "5YJSA1E26GF123456", "display_name": "Pre-AP S", "state": "online"}],
    })],
  )
  ex = handle_tesla_nav_exchange(
    {"code": "https://jb.github.io/callback?code=NA_999&state=evnav"},
    params,
    config_path=cfg_path,
    status_path=st_path,
    session=sess,
    now=5000.0,
  )
  assert ex["auto_selected_vin"] == "5YJSA1E26GF123456"
  assert ex["config"]["vin"] == "5YJSA1E26GF123456"
  assert ex["config"]["configured"] is True
  assert ex["config"]["refresh_token_masked"] == "••••8888"
  assert "tok-refresh-8888" not in str(ex)

  # Toggle endpoint
  t_res = handle_tesla_nav(
    {"action": "toggle", "param": "EVTeslaNavEnabled", "value": True},
    params,
    config_path=cfg_path,
    status_path=st_path,
  )
  assert t_res["toggles"]["EVTeslaNavEnabled"] is True

  # GET snapshot masks all secrets
  snap = read_tesla_nav(params, config_path=cfg_path, status_path=st_path)
  assert snap["config"]["configured"] is True
  assert "my-secret-7777" not in str(snap)
  assert "tok-refresh-8888" not in str(snap)
  assert "tok-access-1" not in str(snap)
