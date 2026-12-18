"""Unit tests for Endless Voyage settings migration, /data/media/0/ev/ backup/restore,
locked-in defaults, and reorganized EV menu layout.
"""
from __future__ import annotations

import json
from pathlib import Path

from openpilot.common.params import Params
from openpilot.selfdrive.ev.settings_backup import (
  NAP_ONE_PEDAL_LONG,
  NAP_TO_EV_KEY_MAP,
  SHARED_HARDWARE_NAP_KEYS,
  migrate_nap_map_data,
  migrate_nap_to_ev_params,
  restore_ev_settings_backup,
  save_ev_settings_backup,
)
from openpilot.selfdrive.ui.layouts.settings.nap_content import apply_nap_factory_defaults

ROOT = Path(__file__).resolve().parents[4]


class _FakeParams:
  """Minimal disk-backed Params stub matching openpilot Params API."""

  def __init__(self, param_dir: Path):
    self._dir = param_dir
    self._dir.mkdir(parents=True, exist_ok=True)
    self._store: dict[str, object] = {}

  def get_param_path(self) -> str:
    return str(self._dir)

  def get(self, key: str, return_default: bool = False):
    return self._store.get(key)

  def get_bool(self, key: str) -> bool:
    v = self._store.get(key)
    if isinstance(v, bool):
      return v
    if v is None:
      return False
    return str(v).strip().lower() not in ("", "0", "false")

  def put(self, key: str, value, block: bool = False) -> None:
    self._store[key] = value
    (self._dir / key).write_text(str(value), encoding="utf-8")

  def put_bool(self, key: str, value: bool, block: bool = False) -> None:
    b = bool(value)
    self._store[key] = b
    (self._dir / key).write_text("1" if b else "0", encoding="utf-8")

  def remove(self, key: str) -> None:
    self._store.pop(key, None)
    p = self._dir / key
    if p.exists():
      p.unlink()

  def wipe_all(self) -> None:
    self._store.clear()
    for p in list(self._dir.iterdir()):
      if p.is_file():
        p.unlink()


def test_nap_to_ev_boot_migration_preserves_values_and_does_not_clobber(tmp_path):
  pdir = tmp_path / "params"
  params = _FakeParams(pdir)

  # Simulate pre-upgrade device with legacy NAP* param files on disk
  (pdir / "NAPMapSpeedAccel").write_text("2", encoding="utf-8")
  (pdir / "NAPFollowDistanceCity").write_text("3", encoding="utf-8")
  (pdir / "NAPFollowDistanceHwy").write_text("1", encoding="utf-8")
  (pdir / "NAPOnePedalLong").write_text("0", encoding="utf-8")
  (pdir / "NAPGapLock").write_text("1", encoding="utf-8")
  (pdir / "NAPSpeedSignLog").write_text("1", encoding="utf-8")
  (pdir / "NAPConeAvoid").write_text("1", encoding="utf-8")
  (pdir / "NAPCurveSpeedScale").write_text("1.08", encoding="utf-8")

  # Pre-set one EV* key to verify migration NEVER clobbers an already-set EV* value
  params.put("EVFollowDistanceCity", 6)

  count = migrate_nap_to_ev_params(params)
  assert count == 7
  assert params.get("EVMapSpeedAccel") == 2
  assert params.get("EVFollowDistanceCity") == 6  # preserved, not overwritten by legacy 3
  assert params.get("EVFollowDistanceHwy") == 1
  assert params.get_bool("EVOnePedalLong") is False
  assert params.get_bool("EVGapLock") is True
  assert params.get_bool("EVSpeedSignLog") is True
  assert params.get("EVConeAvoid") == 1
  assert abs(params.get("EVCurveSpeedScale") - 1.08) < 1e-6

  # Legacy undeclared files were unlinked, while NAPOnePedalLong mirror file stays
  assert not (pdir / "NAPMapSpeedAccel").exists()
  assert not (pdir / "NAPGapLock").exists()
  assert (pdir / "NAPOnePedalLong").exists()


def test_settings_backup_save_and_restore_after_params_wipe(tmp_path):
  pdir = tmp_path / "params"
  bfile = tmp_path / "ev" / "settings_backup.json"
  params = _FakeParams(pdir)

  # Configure both EV* feature keys, shared NAP* hardware keys, and stock openpilot pref
  params.put("EVMapSpeedAccel", 3)
  params.put("EVFollowDistanceCity", 2)
  params.put_bool("EVOnePedalLong", False)
  params.put_bool("EVGapLock", True)
  params.put("EVConeAvoid", 1)
  params.put_bool("NAPPedalEnabled", True)
  params.put("NAPPedalCanBus", 0)
  params.put_bool("NAPPedalCalibDone", True)
  params.put("NAPPedalCalibZero", 12.5)
  params.put_bool("NAPRadarEnabled", True)
  params.put("NAPRadarOffset", -0.27)
  params.put("NAPRadarDonorVin", "5YJSA1H14EFP12345")
  params.put("LongitudinalPersonality", 2)

  # First save writes file; second identical save is a no-op (minimal flash wear)
  assert save_ev_settings_backup(params, path=str(bfile)) is True
  assert bfile.is_file()
  assert save_ev_settings_backup(params, path=str(bfile)) is False

  # Simulate switching to a non-NAP fork that wipes /data/params
  params.wipe_all()
  assert params.get("EVMapSpeedAccel") is None
  assert params.get("NAPPedalCalibZero") is None

  # Restore on boot brings back EV* keys, shared NAP* hardware keys, and LongitudinalPersonality
  restored = restore_ev_settings_backup(params, path=str(bfile))
  assert restored >= 13
  assert params.get("EVMapSpeedAccel") == 3
  assert params.get("EVFollowDistanceCity") == 2
  assert params.get_bool("EVOnePedalLong") is False
  assert params.get_bool("NAPOnePedalLong") is False  # opendbc mirror synced!
  assert params.get_bool("EVGapLock") is True
  assert params.get_bool("NAPPedalEnabled") is True
  assert params.get("NAPPedalCanBus") == 0
  assert params.get_bool("NAPPedalCalibDone") is True
  assert abs(params.get("NAPPedalCalibZero") - 12.5) < 1e-6
  assert params.get_bool("NAPRadarEnabled") is True
  assert abs(params.get("NAPRadarOffset") - (-0.27)) < 1e-6
  assert params.get("NAPRadarDonorVin") == "5YJSA1H14EFP12345"
  assert params.get("LongitudinalPersonality") == 2


def test_restore_never_overwrites_existing_live_params(tmp_path):
  pdir = tmp_path / "params"
  bfile = tmp_path / "ev" / "settings_backup.json"
  params = _FakeParams(pdir)

  params.put("NAPPedalCalibZero", 10.0)
  params.put("EVMapSpeedAccel", 4)
  save_ev_settings_backup(params, path=str(bfile))

  # User recalibrated pedal while on upstream NAP, and EV key was wiped
  params.wipe_all()
  params.put("NAPPedalCalibZero", 15.5)

  restore_ev_settings_backup(params, path=str(bfile))
  assert abs(params.get("NAPPedalCalibZero") - 15.5) < 1e-6  # live value wins
  assert params.get("EVMapSpeedAccel") == 4  # missing EV value restored


def test_intentional_reset_updates_backup_and_never_resurrects_old_values(tmp_path, monkeypatch):
  pdir = tmp_path / "params"
  bfile = tmp_path / "ev" / "settings_backup.json"
  monkeypatch.setenv("EV_SETTINGS_BACKUP_PATH", str(bfile))
  params = _FakeParams(pdir)

  params.put("EVMapSpeedAccel", 9)
  params.put_bool("EVOnePedalLong", False)
  save_ev_settings_backup(params)

  apply_nap_factory_defaults(params)

  # Verify locked-in defaults written by reset
  assert params.get("EVMapSpeedAccel") == 5
  assert params.get("EVFollowDistanceCity") == 4
  assert params.get("EVFollowDistanceHwy") == 4
  assert params.get("LongitudinalPersonality") == 1
  assert params.get("EVMapSpeedMode") == 3
  assert params.get("EVMapSpeedLookahead") == 2
  assert params.get_bool("EVSpeedSignLog") is True
  assert params.get_bool("EVOnePedalLong") is True
  assert params.get_bool("NAPOnePedalLong") is True
  assert params.get_bool("EVGapLock") is True
  assert params.get("EVConeAvoid") == 1
  assert params.get_bool("EVSpeedSignAutoConfirm") is True
  assert params.get_bool("EVSpeedSignAutoConfirmNight") is False
  assert params.get_bool("EVSignDigitReader") is False
  assert params.get_bool("NAPForcePreAP") is True

  # Backup file must now hold the reset defaults, not the old 9 / False
  saved = json.loads(bfile.read_text(encoding="utf-8"))["params"]
  assert saved["EVMapSpeedAccel"] == 5
  assert saved["EVOnePedalLong"] is True


def test_map_overrides_one_time_migration_leaves_nap_untouched(tmp_path):
  nap_dir = tmp_path / "nap"
  ev_dir = tmp_path / "ev"
  nap_dir.mkdir()
  nap_ov = nap_dir / "map_speed_overrides.json"
  nap_tl = nap_dir / "tesla_learned_limits.json"
  nap_ov.write_text('{"entries": [{"mph": 55}]}', encoding="utf-8")
  nap_tl.write_text('{"rows": [[1, 0, 55]]}', encoding="utf-8")

  copied = migrate_nap_map_data(ev_dir=str(ev_dir), nap_dir=str(nap_dir))
  assert "map_speed_overrides.json" in copied
  assert "tesla_learned_limits.json" in copied
  assert (ev_dir / "map_speed_overrides.json").read_text() == '{"entries": [{"mph": 55}]}'
  # Original NAP file is completely untouched
  assert nap_ov.read_text() == '{"entries": [{"mph": 55}]}'

  # Modifying EV file and re-running migration NEVER overwrites EV file
  (ev_dir / "map_speed_overrides.json").write_text('{"entries": [{"mph": 60}]}', encoding="utf-8")
  copied2 = migrate_nap_map_data(ev_dir=str(ev_dir), nap_dir=str(nap_dir))
  assert copied2 == []
  assert (ev_dir / "map_speed_overrides.json").read_text() == '{"entries": [{"mph": 60}]}'


def test_compiled_cpp_params_locked_in_defaults_and_key_separation(tmp_path):
  """Verify real C++ Params() has all locked-in defaults and shared NAP* hardware keys."""
  params = Params(str(tmp_path / "cpp_params"))
  all_keys = {k.decode() if isinstance(k, bytes) else k for k in params.all_keys()}

  # Every renamed EV* key must exist in compiled Params, and none of the renamed
  # legacy NAP* keys (except NAPOnePedalLong mirror) should remain declared.
  for old_k, new_k in NAP_TO_EV_KEY_MAP.items():
    assert new_k in all_keys, f"Missing EV key in C++ Params: {new_k}"
    if old_k != NAP_ONE_PEDAL_LONG:
      assert old_k not in all_keys, f"Legacy key still declared in C++ Params: {old_k}"

  # Every shared car-hardware key must remain on its standard NAP* name
  for hw_k in SHARED_HARDWARE_NAP_KEYS:
    assert hw_k in all_keys, f"Missing shared hardware key in C++ Params: {hw_k}"

  # Verify locked-in default values directly from compiled C++ Params
  assert params.get("EVMapSpeedAccel", return_default=True) == 5
  assert params.get("EVFollowDistanceCity", return_default=True) == 4
  assert params.get("EVFollowDistanceHwy", return_default=True) == 4
  assert params.get("LongitudinalPersonality", return_default=True) == 1  # STANDARD
  assert bool(params.get("EVSpeedSignLog", return_default=True)) is True
  assert params.get("EVMapSpeedMode", return_default=True) == 3  # Follow
  assert params.get("EVMapSpeedLookahead", return_default=True) == 2  # Normal
  assert bool(params.get("NAPPedalEnabled", return_default=True)) is False
  assert bool(params.get("NAPRadarEnabled", return_default=True)) is False
  assert bool(params.get("EVOnePedalLong", return_default=True)) is True
  assert bool(params.get("NAPOnePedalLong", return_default=True)) is True
  assert bool(params.get("EVGapLock", return_default=True)) is True
  assert params.get("EVConeAvoid", return_default=True) == 1  # Log-only
  assert bool(params.get("EVSpeedSignAutoConfirm", return_default=True)) is True
  assert bool(params.get("EVSpeedSignAutoConfirmNight", return_default=True)) is False
  assert bool(params.get("EVSignDigitReader", return_default=True)) is False


def test_ui_menu_reorganization_and_ev_branding():
  """Smoke test: verify Standard UI and Mici UI reflect the locked-in menu layout."""
  nap_std = (ROOT / "selfdrive/ui/layouts/settings/nap.py").read_text(encoding="utf-8")
  dm_std = (ROOT / "selfdrive/ui/layouts/settings/driving_mannerisms.py").read_text(encoding="utf-8")
  ms_std = (ROOT / "selfdrive/ui/layouts/settings/map_speed.py").read_text(encoding="utf-8")
  set_std = (ROOT / "selfdrive/ui/layouts/settings/settings.py").read_text(encoding="utf-8")

  nap_mici = (ROOT / "selfdrive/ui/mici/layouts/settings/nap.py").read_text(encoding="utf-8")
  ms_mici = (ROOT / "selfdrive/ui/mici/layouts/settings/map_speed.py").read_text(encoding="utf-8")
  set_mici = (ROOT / "selfdrive/ui/mici/layouts/settings/settings.py").read_text(encoding="utf-8")

  # Sidebar label is EV
  assert 'tr_noop("EV")' in set_std
  assert 'SettingsBigButton("ev",' in set_mici

  # 3 clean Driving submenus
  for label in ("Speed & Following", "Steering", "Alerts & Display"):
    assert label in nap_std
    assert label.lower() in nap_mici

  # Merged Speed Limits & Signs + renamed Speed Sign Reader
  assert "Speed Limits & Signs" in nap_std
  assert "speed limits & signs" in nap_mici
  assert '"Speed Sign Reader"' in ms_std
  assert '"speed sign reader"' in ms_mici
  assert "Speed Sign Logger" not in ms_std
  assert "speed sign logger" not in ms_mici

  # Redundant / unused controls removed from UI
  # "iBooster" may appear only in the Reset to Defaults copy (hardware is kept).
  assert "iBooster" not in nap_std.replace("(pedal, radar, iBooster)", "")
  assert "ibooster" not in nap_mici
  assert "NAP_TESLA_LIMIT_ENABLE" not in ms_std
  assert "NAP_SIGN_AUTO_CONFIRM" not in ms_std
  assert "NAP_TESLA_LIMIT_ENABLE" not in ms_mici
  assert "NAP_SIGN_AUTO_CONFIRM" not in ms_mici
  assert "(test)" not in nap_std

  # Driving submenus contain expected classes
  for cls in ("class SpeedFollowingLayout", "class SteeringLayout", "class AlertsDisplayLayout"):
    assert cls in dm_std

  # manager.py hooks migration, restore, and backup
  mgr = (ROOT / "system/manager/manager.py").read_text(encoding="utf-8")
  assert "migrate_nap_to_ev_params(params)" in mgr
  assert "restore_ev_settings_backup(params)" in mgr
  assert "save_ev_settings_backup(params)" in mgr
  assert mgr.index("migrate_nap_to_ev_params(params)") < mgr.index("CLEAR_ON_MANAGER_START")
  assert mgr.index("CLEAR_ON_MANAGER_START") < mgr.index("restore_ev_settings_backup(params)")
  assert mgr.index("restore_ev_settings_backup(params)") < mgr.index("params.get_default_value")


# Custom car-hardware / calibration values that Reset to Defaults must keep.
_CUSTOM_HARDWARE = {
  "NAPPedalEnabled": True,
  "NAPPedalProfile": 2,
  "NAPPedalCanBus": 0,
  "NAPPedalCalibDone": True,
  "NAPPedalCalibMin": -2.5,
  "NAPPedalCalibMax": 95.0,
  "NAPPedalCalibFactor": 1.25,
  "NAPPedalCalibZero": 3.5,
  "NAPRadarEnabled": True,
  "NAPRadarHud": True,
  "NAPRadarIgnoreHwFail": True,
  "NAPRadarBehindNosecone": True,
  "NAPRadarOffset": 0.35,
  "NAPRadarDonorVin": "5YJSA1E14FF000000",
  "NAPRadarEpasType": 2,
  "NAPRadarPosition": 1,
  "NAPiBoosterEnabled": True,
  "NAPBrakeFactor": 1.4,
}


def _write_custom_hardware(params):
  for key, value in _CUSTOM_HARDWARE.items():
    if isinstance(value, bool):
      params.put_bool(key, value, block=True)
    else:
      params.put(key, value, block=True)
  params.put_bool("NAPForcePreAP", True, block=True)


def _assert_custom_hardware_kept(params):
  for key, value in _CUSTOM_HARDWARE.items():
    if isinstance(value, bool):
      assert params.get_bool(key) is value, key
    elif isinstance(value, str):
      got = params.get(key)
      assert (got.decode() if isinstance(got, bytes) else got) == value, key
    else:
      assert abs(float(params.get(key)) - value) < 1e-6, key
  assert params.get_bool("NAPForcePreAP") is True


def test_reset_preserves_car_hardware_and_calibration(tmp_path, monkeypatch):
  pdir = tmp_path / "params"
  bfile = tmp_path / "ev" / "settings_backup.json"
  monkeypatch.setenv("EV_SETTINGS_BACKUP_PATH", str(bfile))
  params = _FakeParams(pdir)

  _write_custom_hardware(params)
  params.put_bool("NAPRadarIgnoreSensorDirty", True)
  # Custom driving / UI settings that must go back to defaults
  params.put("EVMapSpeedAccel", 9)
  params.put("EVFollowDistanceCity", 7)
  params.put("EVFollowDistanceHwy", 2)
  params.put("NAPFollowDistance", 6)
  params.put("LongitudinalPersonality", 2)
  params.put("EVMapSpeedMode", 1)
  params.put("EVMapSpeedLookahead", 0)
  params.put("EVQuietChimesLevel", 3)
  params.put_bool("EVOnePedalLong", False)
  params.put_bool("EVGapLock", False)
  params.put_bool("EVCoopBraking", False)
  params.put_bool("EVSpeedSignLog", False)
  save_ev_settings_backup(params)

  apply_nap_factory_defaults(params)

  # Hardware setup and calibration untouched
  _assert_custom_hardware_kept(params)
  assert params.get_bool("NAPRadarIgnoreSensorDirty") is True

  # Driving / UI settings reset to locked-in defaults
  assert params.get("EVMapSpeedAccel") == 5
  assert params.get("EVFollowDistanceCity") == 4
  assert params.get("EVFollowDistanceHwy") == 4
  assert params.get("NAPFollowDistance") == 4  # legacy follow distance is a driving setting
  assert params.get("LongitudinalPersonality") == 1
  assert params.get("EVMapSpeedMode") == 3
  assert params.get("EVMapSpeedLookahead") == 2
  assert params.get("EVQuietChimesLevel") == 1
  assert params.get_bool("EVOnePedalLong") is True
  assert params.get_bool("EVGapLock") is True
  assert params.get_bool("EVSpeedSignLog") is True
  assert params.get_bool("EVAdaptiveAccel") is True

  # Backup snapshot holds the reset driving settings and the kept hardware values
  saved = json.loads(bfile.read_text(encoding="utf-8"))["params"]
  assert saved["EVMapSpeedAccel"] == 5
  assert saved["EVOnePedalLong"] is True
  assert saved["EVCoopBraking"] in (True, "True")
  assert saved["NAPPedalEnabled"] is True
  assert saved["NAPPedalCalibDone"] is True
  assert abs(saved["NAPPedalCalibZero"] - 3.5) < 1e-6
  assert saved["NAPRadarEnabled"] is True
  assert saved["NAPRadarDonorVin"] == "5YJSA1E14FF000000"
  assert saved["NAPiBoosterEnabled"] is True
  assert saved["NAPForcePreAP"] is True


def test_reset_preserves_hardware_with_compiled_cpp_params(tmp_path, monkeypatch):
  monkeypatch.setenv("EV_SETTINGS_BACKUP_PATH", str(tmp_path / "ev" / "settings_backup.json"))
  params = Params(str(tmp_path / "cpp_params"))
  _write_custom_hardware(params)
  # Blocking setup writes: an async write could otherwise land after the reset.
  params.put("EVMapSpeedAccel", 9, block=True)

  apply_nap_factory_defaults(params)

  _assert_custom_hardware_kept(params)
  assert params.get("EVMapSpeedAccel") == 5


def test_reset_copy_says_hardware_is_kept():
  root = ROOT
  nap = (root / "selfdrive/ui/layouts/settings/nap.py").read_text()
  mici = (root / "selfdrive/ui/mici/layouts/settings/nap.py").read_text()
  assert "Car hardware setup and calibration (pedal, radar, iBooster) is kept" in nap
  assert "Your car hardware setup and calibration (pedal, radar, iBooster) will be kept" in nap
  assert "keeps hardware" in mici
