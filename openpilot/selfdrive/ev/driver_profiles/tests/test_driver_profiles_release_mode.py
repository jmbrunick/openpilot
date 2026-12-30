"""Unit tests for per-driver Release Mode and the live ev-release manifest sync."""
from __future__ import annotations

import json
import os
import stat
from pathlib import Path

from openpilot.selfdrive.ev.driver_profiles import release_sync as rs
from openpilot.selfdrive.ev.driver_profiles.controller import STATE_IDENTIFIED, STATE_UNRECOGNIZED
from openpilot.selfdrive.ev.driver_profiles.release_visibility import apply_release_visibility, hidden_keys
from openpilot.selfdrive.ev.driver_profiles.store import DriverProfileStore, FaceDescriptor  # noqa: F401
from openpilot.selfdrive.ev.driver_profiles.tests.test_driver_profiles import FakeParams
from openpilot.selfdrive.nap_dash.driver_profiles_api import handle_driver_profiles, read_driver_profiles

ALPHA_ONLY = ["EVCoopBraking", "EVLaneGreenResume", "EVLatHandoffMode", "EVNavTurnSlowEnabled"]

RELEASE_KEYS_H = '''
    {"EVFollowDistanceCity", {PERSISTENT, INT, "4"}},
    {"EVFollowDistanceHwy", {PERSISTENT, INT, "4"}},
    {"EVMapSpeedOffsetMph", {PERSISTENT, INT, "0"}},
    {"EVQuietChimes", {PERSISTENT, BOOL, "1"}},
    {"EVWiperSpeed", {PERSISTENT, INT, "0"}},
    {"EVWiperSensitivity", {PERSISTENT, INT, "2"}},
    {"EVHighLowBeam", {PERSISTENT, INT, "0"}},
    {"EVCoopBraking", {PERSISTENT, BOOL, "1"}},
'''
RELEASE_NAP_PY = '''
    self._wiper_buttons = multiple_button_item(
      "Wiper Control",
    self._beam_buttons = multiple_button_item(
      "High / Low Beam",
    self._add_toggle(
      "EVNavTurnSlowEnabled",
'''


def _descriptor():
  from openpilot.selfdrive.ev.driver_profiles.face_features import FaceDescriptor as FD
  import inspect
  # Build a minimal descriptor via the store's own test helper path.
  from openpilot.selfdrive.ev.driver_profiles.tests.test_driver_profiles_startup_latch import _desc
  del FD, inspect
  return _desc("A")


def _store_with_two(tmp_path: Path) -> DriverProfileStore:
  store = DriverProfileStore(base_dir=tmp_path)
  a = store.create_profile(_descriptor(), {
    "EVFollowDistanceCity": 6, "EVFollowDistanceHwy": 5, "EVMapSpeedOffsetMph": 3,
    "EVQuietChimes": True, "EVCoopBraking": True, "EVNavTurnSlowEnabled": True, "EVLatHandoffMode": 1,
  }, name="Driver 1")
  b = store.create_profile(_descriptor(), {
    "EVFollowDistanceCity": 2, "EVMapSpeedOffsetMph": 0, "EVCoopBraking": True,
    "EVNavTurnSlowEnabled": True, "EVLatHandoffMode": 1,
  }, name="Driver 2")
  assert a.id == "driver_1" and b.id == "driver_2"
  return store


def _live_params() -> FakeParams:
  return FakeParams({
    "EVFollowDistanceCity": 4, "EVFollowDistanceHwy": 4, "EVMapSpeedOffsetMph": 0,
    "EVQuietChimes": True, "EVCoopBraking": True, "EVNavTurnSlowEnabled": True, "EVLatHandoffMode": 1,
    "EVDriverProfilesEnabled": True, "EVActiveDriverReleaseMode": False, "EVDriverProfileHiddenToggles": "",
  })


def _hidden_param(params) -> str:
  raw = params.get("EVDriverProfileHiddenToggles")
  if isinstance(raw, (bytes, bytearray)):
    raw = raw.decode()
  return raw or ""


# ------------------------------------------------------------------ parsing
def test_parse_release_sources_computes_alpha_only_and_defaults():
  m = rs.build_manifest(RELEASE_KEYS_H, RELEASE_NAP_PY, synced_at=1000.0, release_commit="abc123")
  # EVCoopBraking exists in this mocked release header -> graduated, not alpha-only.
  assert "EVCoopBraking" not in m["alpha_only_keys"]
  assert "EVLatHandoffMode" in m["alpha_only_keys"]
  assert "EVNavTurnSlowEnabled" in m["alpha_only_keys"]  # mocked release header lacks it
  assert m["release_defaults"]["EVFollowDistanceCity"] == 4
  assert m["release_defaults"]["EVQuietChimes"] is True
  assert m["release_commit"] == "abc123"


def test_hidden_wiper_beam_controls_on_release_become_alpha_only():
  nap_hidden = RELEASE_NAP_PY.replace('"Wiper Control"', '"Something"').replace('"High / Low Beam"', '"Other"')
  nap_hidden = nap_hidden.replace("Wiper Sensitivity", "")
  m = rs.build_manifest(RELEASE_KEYS_H, nap_hidden)
  for k in ("EVWiperSpeed", "EVHighLowBeam"):
    assert k in m["alpha_only_keys"]


def test_builtin_fallback_matches_current_origin_ev_release_expectations():
  fb = rs.FALLBACK_MANIFEST
  assert fb["alpha_only_keys"] == ALPHA_ONLY
  assert fb["synced_at"] is None


def test_fetch_release_manifest_uses_mocked_network_and_caches(tmp_path: Path):
  calls = []

  def getter(url: str, timeout: float) -> str:
    calls.append(url)
    assert timeout <= 8.0
    if url.endswith("nap_params_keys.h"):
      return RELEASE_KEYS_H
    if url.endswith("nap.py"):
      return RELEASE_NAP_PY
    return json.dumps({"sha": "0123456789abcdef"})

  m = rs.fetch_release_manifest(repo="jmbrunick/openpilot", getter=getter, now=5000.0)
  assert len(calls) == 3
  assert all("jmbrunick/openpilot" in u for u in calls)
  assert m["synced_at"] == 5000.0 and m["release_commit"] == "012345678"

  sync = rs.ReleaseSync(base_dir=tmp_path, fetcher=lambda: m, wall_clock=lambda: 5000.0)
  assert sync.maybe_start(v_ego=5.0) is False, "never sync while moving"
  assert sync.maybe_start(v_ego=0.0) is True
  sync.join()
  p = rs.manifest_path(tmp_path)
  assert p.exists() and stat.S_IMODE(os.stat(p).st_mode) == 0o600
  assert rs.load_manifest(tmp_path)["synced_at"] == 5000.0
  assert sync.maybe_start(v_ego=0.0) is False, "at most once per 24 h"


def test_offline_sync_failure_keeps_fallback(tmp_path: Path):
  def boom():
    raise OSError("offline")
  sync = rs.ReleaseSync(base_dir=tmp_path, fetcher=boom)
  assert sync.maybe_start(v_ego=0.0) is True
  sync.join()
  assert not rs.manifest_path(tmp_path).exists()
  assert rs.load_manifest(tmp_path)["alpha_only_keys"] == ALPHA_ONLY
  assert rs.manifest_status(tmp_path)["fallback"] is True


# ------------------------------------------------------------------ enforcement
def test_release_mode_forces_alpha_only_off_and_preserves_comfort(tmp_path: Path):
  store = _store_with_two(tmp_path)
  store.set_release_mode("driver_2", True)
  params = _live_params()
  rm = rs.ReleaseModeManager(store)
  store.active_profile_id = "driver_2"
  rm.apply_profile(params, "driver_2")
  rm.update(params, True, STATE_IDENTIFIED, "driver_2")
  assert params.get_bool("EVCoopBraking") is False
  assert params.get_bool("EVNavTurnSlowEnabled") is False
  assert int(params.get("EVLatHandoffMode")) == 0
  # Personal comfort settings from Driver 2's profile are preserved.
  assert int(params.get("EVFollowDistanceCity")) == 2
  assert int(params.get("EVMapSpeedOffsetMph")) == 0
  assert store.profiles["driver_2"].settings["EVCoopBraking"] is True, "saved preference kept for later"

  # Mid-drive edit cannot enable an alpha-only feature.
  params.put_bool("EVCoopBraking", True)
  rm.update(params, True, STATE_IDENTIFIED, "driver_2")
  assert params.get_bool("EVCoopBraking") is False
  assert rm.filter_learned_changes(params, {"EVCoopBraking": True, "EVFollowDistanceCity": 3}) == {"EVFollowDistanceCity": 3}


def test_visibility_params_switch_between_drivers_and_clear_when_disabled(tmp_path: Path):
  store = _store_with_two(tmp_path)
  store.set_release_mode("driver_2", True)
  params = _live_params()
  rm = rs.ReleaseModeManager(store)

  rm.update(params, True, STATE_IDENTIFIED, "driver_2")
  assert params.get_bool("EVActiveDriverReleaseMode") is True
  assert _hidden_param(params) == ",".join(ALPHA_ONLY)

  # Switch to normal Driver 1: cleared, alpha features restored from Driver 1's profile.
  rm.apply_profile(params, "driver_1")
  rm.update(params, True, STATE_IDENTIFIED, "driver_1")
  assert params.get_bool("EVActiveDriverReleaseMode") is False
  assert _hidden_param(params) == ""
  assert params.get_bool("EVCoopBraking") is True

  # Unrecognized session -> not active.
  rm.update(params, True, STATE_IDENTIFIED, "driver_2")
  assert params.get_bool("EVActiveDriverReleaseMode") is True
  rm.update(params, True, STATE_UNRECOGNIZED, None)
  assert params.get_bool("EVActiveDriverReleaseMode") is False

  rm.update(params, True, STATE_IDENTIFIED, "driver_2")
  assert params.get_bool("EVActiveDriverReleaseMode") is True
  rm.update(params, False, STATE_IDENTIFIED, "driver_2")
  assert params.get_bool("EVActiveDriverReleaseMode") is False
  assert _hidden_param(params) == ""


def test_toggling_release_mode_on_active_driver_applies_immediately_and_off_restores(tmp_path: Path):
  store = _store_with_two(tmp_path)
  params = _live_params()
  rm = rs.ReleaseModeManager(store)
  rm.apply_profile(params, "driver_1")
  rm.update(params, True, STATE_IDENTIFIED, "driver_1")
  assert params.get_bool("EVNavTurnSlowEnabled") is True

  # nap_dash toggles Release Mode on for the active driver (external write).
  DriverProfileStore(base_dir=tmp_path).set_release_mode("driver_1", True)
  rm.update(params, True, STATE_IDENTIFIED, "driver_1")
  assert params.get_bool("EVNavTurnSlowEnabled") is False
  assert params.get_bool("EVActiveDriverReleaseMode") is True
  assert int(params.get("EVFollowDistanceCity")) == 6

  DriverProfileStore(base_dir=tmp_path).set_release_mode("driver_1", False)
  rm.update(params, True, STATE_IDENTIFIED, "driver_1")
  assert params.get_bool("EVNavTurnSlowEnabled") is True
  assert params.get_bool("EVCoopBraking") is True
  assert int(params.get("EVLatHandoffMode")) == 1
  assert params.get_bool("EVActiveDriverReleaseMode") is False


def test_feature_graduation_unforces_and_unhides(tmp_path: Path):
  store = _store_with_two(tmp_path)
  store.set_release_mode("driver_2", True)
  params = _live_params()
  rm = rs.ReleaseModeManager(store)
  rm.apply_profile(params, "driver_2")
  rm.update(params, True, STATE_IDENTIFIED, "driver_2")
  assert params.get_bool("EVCoopBraking") is False

  # Next parked sync: EVCoopBraking graduated to ev-release.
  m = rs.build_manifest(RELEASE_KEYS_H, RELEASE_NAP_PY, synced_at=9000.0)
  rs.atomic_write_json(rs.manifest_path(tmp_path), m)
  mtime = os.path.getmtime(rs.manifest_path(tmp_path)) + 5
  os.utime(rs.manifest_path(tmp_path), (mtime, mtime))
  rm.update(params, True, STATE_IDENTIFIED, "driver_2")
  assert params.get_bool("EVCoopBraking") is True, "driver's saved preference returns after graduation"
  assert "EVCoopBraking" not in _hidden_param(params).split(",")
  assert "EVLatHandoffMode" in _hidden_param(params).split(",")


# ------------------------------------------------------------------ API
def test_api_toggles_release_mode(tmp_path: Path):
  _store_with_two(tmp_path)
  params = _live_params()
  out = handle_driver_profiles({"action": "release_mode", "id": "driver_2", "enabled": True}, params, base_dir=tmp_path)
  prof = {p["id"]: p for p in out["profiles"]}
  assert prof["driver_2"]["release_mode"] is True and prof["driver_1"]["release_mode"] is False
  assert out["release_manifest"]["alpha_only_keys"] == ALPHA_ONLY
  out = handle_driver_profiles({"action": "release_mode", "id": "driver_2", "enabled": False}, params, base_dir=tmp_path)
  assert {p["id"]: p for p in out["profiles"]}["driver_2"]["release_mode"] is False
  assert DriverProfileStore(base_dir=tmp_path).profiles["driver_2"].release_mode is False
  out = handle_driver_profiles({"action": "sync_release"}, params, base_dir=tmp_path)
  assert (tmp_path / "release_sync_request").exists()
  assert "release_manifest" in read_driver_profiles(params, base_dir=tmp_path)


def test_old_profiles_without_release_mode_default_false(tmp_path: Path):
  _store_with_two(tmp_path)
  p = tmp_path / "profiles.json"
  data = json.loads(p.read_text())
  for item in data["profiles"]:
    item.pop("release_mode", None)
  p.write_text(json.dumps(data))
  store = DriverProfileStore(base_dir=tmp_path)
  assert all(pr.release_mode is False for pr in store.profiles.values())


# ------------------------------------------------------------------ Settings -> EV visibility
class _Item:
  def __init__(self):
    self.visible = True

  def set_visible(self, v):
    self.visible = bool(v)


class _Layout:
  def __init__(self, params):
    self._params = params
    self._toggle_map = {"EVNavTurnSlowEnabled": _Item()}
    self._wiper_buttons = _Item()
    self._wiper_sens_buttons = _Item()
    self._beam_buttons = _Item()
    self._speed_following_page = type("P", (), {"_coop_braking": _Item()})()
    self._steering_page = type("P", (), {"_lat_handoff_mode": _Item()})()


def test_nap_visibility_filter():
  params = _live_params()
  layout = _Layout(params)
  apply_release_visibility(layout)
  assert layout._toggle_map["EVNavTurnSlowEnabled"].visible

  params.put_bool("EVActiveDriverReleaseMode", True)
  params.put("EVDriverProfileHiddenToggles", ",".join(ALPHA_ONLY))
  assert hidden_keys(params) == set(ALPHA_ONLY)
  apply_release_visibility(layout)
  assert not layout._toggle_map["EVNavTurnSlowEnabled"].visible
  assert not layout._speed_following_page._coop_braking.visible
  assert not layout._steering_page._lat_handoff_mode.visible
  assert layout._wiper_buttons.visible and layout._beam_buttons.visible

  params.put_bool("EVActiveDriverReleaseMode", False)
  apply_release_visibility(layout)
  assert layout._toggle_map["EVNavTurnSlowEnabled"].visible
  assert layout._speed_following_page._coop_braking.visible
  assert layout._steering_page._lat_handoff_mode.visible

  params.put_bool("EVActiveDriverReleaseMode", True)
  params.put_bool("EVDriverProfilesEnabled", False)
  apply_release_visibility(layout)
  assert layout._toggle_map["EVNavTurnSlowEnabled"].visible
