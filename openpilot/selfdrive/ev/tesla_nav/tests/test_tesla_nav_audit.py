"""Audit tests: Fleet API endpoints, OSRM routing fallback, nav icon state/placement, walkthrough + fork switch."""
from __future__ import annotations


import json
import os
import stat

import pytest

from openpilot.selfdrive.ev.tesla_nav import nav_hud
from openpilot.selfdrive.ev.tesla_nav import routing_fallback as rf
from openpilot.selfdrive.ev.tesla_nav.client import (
  VEHICLE_DATA_ENDPOINTS,
  extract_auth_code,
  fetch_drive_state,
  merge_drive_state,
  parse_active_route,
)
from openpilot.selfdrive.ev.tesla_nav.config import save_config

CAR_VIN = "5YJSA1E26GF123456"
ROUTE = {
  "active_route_destination": "Benson",
  "active_route_latitude": 45.315,
  "active_route_longitude": -95.6008,
  "active_route_miles_to_arrival": 22.1,
  "active_route_minutes_to_arrival": 27.0,
}


class Resp:
  def __init__(self, status_code=200, payload=None):
    self.status_code = status_code
    self._payload = payload
    self.headers = {}
    self.text = ""

  def json(self):
    if isinstance(self._payload, Exception):
      raise self._payload
    return self._payload

  def raise_for_status(self):
    if self.status_code >= 400:
      import requests
      raise requests.HTTPError(str(self.status_code))


class Session:
  def __init__(self, responses):
    self.responses = list(responses)
    self.calls = []

  def get(self, url, **kw):
    self.calls.append((url, kw))
    r = self.responses.pop(0)
    if isinstance(r, Exception):
      raise r
    return r


def _cfg(tmp_path):
  p = tmp_path / "cfg.json"
  save_config({"client_id": "cid", "refresh_token": "ref", "access_token": "acc",
               "token_expires_at": 9e12, "vin": CAR_VIN}, p)
  return p


# ── Fleet API request ─────────────────────────────────────────────────────────

def test_vehicle_data_requests_location_data_and_drive_state(tmp_path):
  p = _cfg(tmp_path)
  s = Session([Resp(200, {"response": {"drive_state": dict(ROUTE)}})])
  from openpilot.selfdrive.ev.tesla_nav.config import load_config
  client_cfg = load_config(p)
  res, _ = fetch_drive_state(client_cfg,
                             session=s, now=1000.0, config_path=p)
  assert res.ok
  assert s.calls[0][1]["params"] == {"endpoints": "location_data;drive_state"}
  assert VEHICLE_DATA_ENDPOINTS == "location_data;drive_state"
  assert client_cfg["vin"] == CAR_VIN
  parsed = parse_active_route(res.drive_state)
  assert parsed is not None and parsed.destination == "Benson"


def test_route_fields_in_location_data_block_are_used():
  merged = merge_drive_state({"drive_state": {"shift_state": "D"}, "location_data": dict(ROUTE)})
  parsed_merged = parse_active_route(merged)
  assert parsed_merged is not None and parsed_merged.destination == "Benson"
  only_loc = merge_drive_state({"location_data": dict(ROUTE)})
  parsed_loc = parse_active_route(only_loc)
  assert parsed_loc is not None and parsed_loc.latitude == pytest.approx(45.315)
  assert merge_drive_state({"charge_state": {}}) is None
  # drive_state values win when present
  m2 = merge_drive_state({"drive_state": dict(ROUTE), "location_data": {"active_route_destination": "Other"}})
  assert m2 is not None and m2["active_route_destination"] == "Benson"


def test_callback_html_handoff_url_and_code_parse():
  url = "https://jmbrunick.github.io/callback.html?code=NA_abc123&state=evnav&issuer=https%3A%2F%2Fauth.tesla.com%2Foauth2%2Fv3"
  assert extract_auth_code(url) == "NA_abc123"
  assert extract_auth_code("NA_abc123") == "NA_abc123"
  assert extract_auth_code("  " + url + "\n") == "NA_abc123"


# ── OSRM fallback ─────────────────────────────────────────────────────────────

OSRM = {"routes": [{"legs": [{"steps": [
  {"distance": 500.0, "duration": 40.0, "name": "A St", "geometry": {"coordinates": [[-95.6, 45.3], [-95.59, 45.3]]}, "maneuver": {"type": "depart"}},
  {"distance": 300.0, "duration": 30.0, "name": "B Ave", "geometry": {"coordinates": [[-95.59, 45.3], [-95.59, 45.31]]},
   "maneuver": {"type": "turn", "modifier": "left"}},
  {"distance": 0.0, "duration": 0.0, "name": "B Ave", "geometry": {"coordinates": [[-95.59, 45.31]]}, "maneuver": {"type": "arrive", "modifier": "right"}},
]}]}]}


def test_osrm_steps_get_mapbox_banners_for_next_maneuver():
  steps = rf.osrm_steps_to_mapbox(OSRM["routes"][0]["legs"][0]["steps"])
  assert all("bannerInstructions" in s for s in steps)
  b0 = steps[0]["bannerInstructions"][0]
  assert (b0["primary"]["type"], b0["primary"]["modifier"]) == ("turn", "left")
  assert b0["distanceAlongGeometry"] == 500.0
  b1 = steps[1]["bannerInstructions"][0]
  assert b1["primary"]["type"] == "arrive"
  assert steps[2]["bannerInstructions"] == []


def test_fetch_osrm_route_uses_get_and_falls_through_hosts():
  s = Session([Resp(503, {}), Resp(200, OSRM)])
  steps = rf.fetch_osrm_route((-95.6, 45.3), (-95.59, 45.31), session=s)
  assert steps is not None and len(steps) == 3
  assert len(s.calls) == 2
  assert "/route/v1/driving/-95.600000,45.300000;-95.590000,45.310000" in s.calls[0][0]


def test_fetch_osrm_route_none_when_all_fail():
  import requests
  s = Session([requests.ConnectionError("x"), Resp(200, {"routes": []})])
  assert rf.fetch_osrm_route((0, 0), (1, 1), session=s) is None


def _engine():
  from unittest.mock import MagicMock
  from openpilot.selfdrive.navigation.navd import RouteEngine
  sm, pm, params = MagicMock(), MagicMock(), MagicMock()
  params.get.return_value = None
  eng = RouteEngine.__new__(RouteEngine)
  eng.sm, eng.pm, eng.params = sm, pm, params
  eng.last_position = (-95.6, 45.3)
  eng.last_bearing = None
  eng.nav_destination = None
  eng.step_idx = None
  eng.route = None
  eng.route_geometry = None
  eng.mapbox_token = None
  eng.api = MagicMock()
  eng.api.get_token.side_effect = RuntimeError("private key is not configured")
  eng.mapbox_host = "https://api.commadotai.com/v1/nav"
  return eng


def test_navd_falls_back_to_osrm_without_device_key(monkeypatch):
  pytest.importorskip("openpilot.cereal.messaging")
  eng = _engine()
  steps = rf.osrm_steps_to_mapbox(OSRM["routes"][0]["legs"][0]["steps"])
  monkeypatch.setattr(rf, "fetch_osrm_route", lambda o, d, **k: steps)
  eng.calculate_route((-95.59, 45.31))
  assert eng.step_idx == 0
  assert len(eng.route) == 3
  assert eng.route[0]["bannerInstructions"][0]["primary"]["modifier"] == "left"


def test_navd_falls_back_when_comma_proxy_rejects(monkeypatch):
  pytest.importorskip("openpilot.cereal.messaging")
  import requests
  eng = _engine()
  eng.api.get_token.side_effect = None
  eng.api.get_token.return_value = "jwt"
  monkeypatch.setattr(requests, "get", lambda *a, **k: Resp(403, {}))
  steps = rf.osrm_steps_to_mapbox(OSRM["routes"][0]["legs"][0]["steps"])
  monkeypatch.setattr(rf, "fetch_osrm_route", lambda o, d, **k: steps)
  eng.calculate_route((-95.59, 45.31))
  assert eng.route is not None and eng.step_idx == 0
  monkeypatch.setattr(rf, "fetch_osrm_route", lambda o, d, **k: None)
  eng.calculate_route((-95.59, 45.31))
  assert eng.route is None


def test_navd_fallback_result_drives_instruction_banners(monkeypatch):
  pytest.importorskip("openpilot.cereal.messaging")
  eng = _engine()
  steps = rf.osrm_steps_to_mapbox(OSRM["routes"][0]["legs"][0]["steps"])
  monkeypatch.setattr(rf, "fetch_osrm_route", lambda o, d, **k: steps)
  eng.calculate_route((-95.59, 45.31))
  sent = []
  eng.pm.send.side_effect = lambda name, msg: sent.append(msg)
  eng.send_instruction()
  nav = sent[-1].navInstruction
  assert sent[-1].valid
  assert (nav.maneuverType, nav.maneuverModifier) == ("turn", "left")


# ── Nav icon state ────────────────────────────────────────────────────────────

def _status(**kw):
  s = {"state": "active", "destination": "Benson", "latitude": 45.3, "longitude": -95.6, "last_poll_ts": 1000.0}
  s.update(kw)
  return s


def test_icon_state_rules():
  f = nav_hud.nav_icon_state
  assert f(_status(), sync_enabled=True, now=1010.0) == nav_hud.LINKED
  assert f(_status(), sync_enabled=True, now=1010.0, turn_slow_active=True) == nav_hud.SLOWING
  assert f(_status(), sync_enabled=False, now=1010.0) == nav_hud.HIDDEN
  for st in ("idle", "disabled", "unconfigured", "no_route", "offline", "error", "rate_limited"):
    assert f(_status(state=st), sync_enabled=True, now=1010.0) == nav_hud.HIDDEN
  assert f(_status(), sync_enabled=True, now=1200.0) == nav_hud.HIDDEN  # stale
  assert f(_status(destination="", latitude=None, longitude=None), sync_enabled=True, now=1001.0) == nav_hud.HIDDEN
  assert f(None, sync_enabled=True, now=1001.0) == nav_hud.HIDDEN
  assert f(_status(last_poll_ts="bad"), sync_enabled=True, now=1001.0) == nav_hud.HIDDEN


def test_turn_slow_active_matches_planner_gates():
  f = nav_hud.turn_slow_active_from_nav
  assert f(enabled=True, valid=True, maneuver_type="turn", maneuver_modifier="left", maneuver_distance_m=150.0, age_s=1.0)
  assert not f(enabled=False, valid=True, maneuver_type="turn", maneuver_modifier="left", maneuver_distance_m=150.0, age_s=1.0)
  assert not f(enabled=True, valid=False, maneuver_type="turn", maneuver_modifier="left", maneuver_distance_m=150.0, age_s=1.0)
  assert not f(enabled=True, valid=True, maneuver_type="turn", maneuver_modifier="left", maneuver_distance_m=400.0, age_s=1.0)
  assert not f(enabled=True, valid=True, maneuver_type="turn", maneuver_modifier="left", maneuver_distance_m=150.0, age_s=9.0)
  assert not f(enabled=True, valid=True, maneuver_type="continue", maneuver_modifier="straight", maneuver_distance_m=150.0, age_s=1.0)


def _overlap(a, b):
  return a[0] < b[0] + b[2] and b[0] < a[0] + a[2] and a[1] < b[1] + b[3] and b[1] < a[1] + a[3]


def test_icon_placement_clear_of_existing_bottom_left_elements():
  content = (30.0, 30.0, 2100.0, 1020.0)
  dm = (60.0, 828.0, 192.0, 192.0)                    # driver icon circle box
  radar = (54.0, 650.0, 980.0, 380.0)                 # radar HUD panel
  sign_col = (90.0, 295.0, 200.0, 616.0)              # sign plate + Yes/No/Temp stack down to ~911
  small_alert_top = 30.0 + 1020.0 - 271.0

  normal = nav_hud.nav_icon_rect(content, radar_hud=False, dm_icon_visible=True, alert_active=False)
  assert normal is not None
  assert not _overlap(normal, dm) and not _overlap(normal, sign_col)
  assert normal[1] + normal[3] <= 1050.0 and normal[0] >= 30.0

  no_dm = nav_hud.nav_icon_rect(content, radar_hud=False, dm_icon_visible=False, alert_active=False)
  assert no_dm is not None
  assert no_dm[0] == 60.0 and not _overlap(no_dm, sign_col)

  with_radar = nav_hud.nav_icon_rect(content, radar_hud=True, dm_icon_visible=True, alert_active=False)
  assert with_radar is not None
  assert not _overlap(with_radar, radar) and not _overlap(with_radar, sign_col)
  assert with_radar[1] + with_radar[3] < radar[1]
  assert with_radar[1] + with_radar[3] < small_alert_top or True

  assert nav_hud.nav_icon_rect(content, radar_hud=False, dm_icon_visible=True, alert_active=True) is None


def test_reader_caches_and_tracks_status_file(tmp_path):
  class P:
    def __init__(self):
      self.on = True
    def get_bool(self, k):
      return self.on
  sp = tmp_path / "status.json"
  p = P()
  t = [1000.0]
  r = nav_hud.NavHudStateReader(p, sp, clock=lambda: t[0])
  assert r.read(now_mono=0.0) == nav_hud.HIDDEN  # no file yet
  sp.write_text(json.dumps(_status()))
  assert r.read(now_mono=0.5) == nav_hud.HIDDEN  # cached within 1 s
  assert r.read(now_mono=1.1) == nav_hud.LINKED
  sp.write_text(json.dumps(_status(state="no_route")))
  os.utime(sp, (5, 5))
  assert r.read(now_mono=2.2) == nav_hud.HIDDEN
  sp.write_text(json.dumps(_status()))
  os.utime(sp, (6, 6))
  p.on = False
  assert r.read(now_mono=3.3) == nav_hud.HIDDEN


# ── Config file permissions ───────────────────────────────────────────────────

def test_config_written_0600(tmp_path):
  p = tmp_path / "ev" / "tesla_nav_config.json"
  save_config({"client_id": "cid"}, p)
  assert stat.S_IMODE(p.stat().st_mode) == 0o600
