"""CAN-VIN auto-match for multi-Tesla accounts and fork-switch persistence of Tesla Nav settings."""
from __future__ import annotations

from pathlib import Path

import pytest

from openpilot.selfdrive.ev.settings_backup.backup import (
  ALL_BACKED_UP_KEYS,
  restore_ev_settings_backup,
  save_ev_settings_backup,
)
from openpilot.selfdrive.ev.tesla_nav import setup_flow as flow
from openpilot.selfdrive.ev.tesla_nav.config import clean_vin, read_car_vin, save_config
from openpilot.selfdrive.nap_dash.tesla_nav_api import (
  CAN_VIN_MATCH_NOTE,
  handle_tesla_nav,
  handle_tesla_nav_exchange,
  pick_vehicle_vin,
)

CAR_VIN = "5YJSA1E26GF123456"
OTHER_VIN = "5YJ3E1EA7KF317000"
THIRD_VIN = "7SAYGDEE0PA000001"


class FakeParams:
  def __init__(self, initial=None):
    self.data = dict(initial or {})

  def get(self, key, return_default=False):
    return self.data.get(key)

  def get_bool(self, key):
    v = self.data.get(key)
    if isinstance(v, bool):
      return v
    return str(v).strip().lower() in ("1", "true") if v is not None else False

  def put(self, key, value, block=False):
    self.data[key] = value

  def put_bool(self, key, value, block=False):
    self.data[key] = bool(value)

  def remove(self, key):
    self.data.pop(key, None)


class Obj:
  def __init__(self, vin):
    self.carVin = vin


class FakeResponse:
  def __init__(self, status_code=200, json_data=None):
    self.status_code = status_code
    self._json = json_data
    self.headers = {}

  def json(self):
    return self._json


class FakeSession:
  def __init__(self, vehicles):
    self.vehicles = vehicles
    self.post_calls = []
    self.get_calls = []

  def post(self, url, **kwargs):
    self.post_calls.append(url)
    return FakeResponse(200, {"access_token": "acc", "refresh_token": "ref", "expires_in": 3600})

  def get(self, url, **kwargs):
    self.get_calls.append(url)
    return FakeResponse(200, {"response": [{"vin": v, "display_name": v, "state": "online"} for v in self.vehicles]})


def _cfg(tmp_path: Path) -> Path:
  p = tmp_path / "cfg.json"
  save_config({"client_id": "cid", "client_secret": "sec", "redirect_uri": "https://jb.github.io/callback"}, p)
  return p


# ── read_car_vin ──────────────────────────────────────────────────────────────

def test_clean_vin_rules():
  assert clean_vin(" 5yjsa1e26gf123456 ") == CAR_VIN
  assert clean_vin(b"5YJSA1E26GF123456") == CAR_VIN
  assert clean_vin("0" * 17) == ""
  assert clean_vin("") == ""
  assert clean_vin(None) == ""
  assert clean_vin("SHORT") == ""
  assert clean_vin("5YJSA1E26GF12345I") == ""  # I is never used in VINs


def test_read_car_vin_from_object_and_falls_back_to_car_params():
  assert read_car_vin(FakeParams({"CarParamsPersistent": Obj(CAR_VIN)})) == CAR_VIN
  assert read_car_vin(FakeParams({"CarParamsPersistent": Obj("0" * 17), "CarParams": Obj(OTHER_VIN)})) == OTHER_VIN
  assert read_car_vin(FakeParams({"CarParamsPersistent": Obj("0" * 17)})) == ""
  assert read_car_vin(FakeParams()) == ""
  assert read_car_vin(None) == ""


def test_read_car_vin_decodes_real_carparams_bytes():
  car = pytest.importorskip("opendbc.car.structs").car
  cp = car.CarParams.new_message()
  cp.carVin = CAR_VIN
  assert read_car_vin(FakeParams({"CarParamsPersistent": cp.to_bytes()})) == CAR_VIN


# ── Multi-vehicle selection ───────────────────────────────────────────────────

def test_pick_vehicle_vin_rules():
  two = [{"vin": OTHER_VIN}, {"vin": CAR_VIN}]
  assert pick_vehicle_vin([{"vin": OTHER_VIN}], FakeParams()) == (OTHER_VIN, "")
  assert pick_vehicle_vin(two, FakeParams({"CarParamsPersistent": Obj(CAR_VIN)})) == (CAR_VIN, CAN_VIN_MATCH_NOTE)
  assert pick_vehicle_vin(two, FakeParams({"CarParamsPersistent": Obj("0" * 17)})) == ("", "")
  assert pick_vehicle_vin(two, FakeParams({"CarParamsPersistent": Obj(THIRD_VIN)})) == ("", "")
  assert pick_vehicle_vin(two, None) == ("", "")


def _exchange(tmp_path, vehicles, params):
  cfg_p = _cfg(tmp_path)
  return handle_tesla_nav_exchange(
    {"code": "NA_123"}, params, config_path=cfg_p, status_path=tmp_path / "st.json",
    session=FakeSession(vehicles), now=1000.0,
  )


def test_exchange_multi_vehicle_matches_can_vin(tmp_path):
  res = _exchange(tmp_path, [OTHER_VIN, CAR_VIN, THIRD_VIN], FakeParams({"CarParamsPersistent": Obj(CAR_VIN)}))
  assert res["auto_selected_vin"] == CAR_VIN
  assert res["auto_select_note"] == CAN_VIN_MATCH_NOTE
  assert res["config"]["vin"] == CAR_VIN
  assert res["config"]["configured"] is True
  assert len(res["vehicles"]) == 3


@pytest.mark.parametrize("cp", [None, Obj("0" * 17), Obj(THIRD_VIN)])
def test_exchange_multi_vehicle_falls_back_to_picker_without_can_match(tmp_path, cp):
  params = FakeParams({} if cp is None else {"CarParamsPersistent": cp})
  res = _exchange(tmp_path, [OTHER_VIN, CAR_VIN], params)
  assert res["auto_selected_vin"] == ""
  assert res["auto_select_note"] == ""
  assert res["config"]["vin"] == ""
  assert [v["vin"] for v in res["vehicles"]] == [OTHER_VIN, CAR_VIN]


def test_exchange_single_vehicle_still_auto_selects(tmp_path):
  res = _exchange(tmp_path, [OTHER_VIN], FakeParams({"CarParamsPersistent": Obj(CAR_VIN)}))
  assert res["auto_selected_vin"] == OTHER_VIN
  assert res["config"]["vin"] == OTHER_VIN


def test_save_with_blank_vin_uses_can_match(tmp_path):
  cfg_p = tmp_path / "cfg.json"
  save_config({"client_id": "cid", "refresh_token": "ref", "access_token": "acc", "token_expires_at": 9e12}, cfg_p)
  res = handle_tesla_nav(
    {"action": "save", "vin": ""}, FakeParams({"CarParamsPersistent": Obj(CAR_VIN)}),
    config_path=cfg_p, status_path=tmp_path / "st.json", session=FakeSession([OTHER_VIN, CAR_VIN]),
  )
  assert res["config"]["vin"] == CAR_VIN
  assert res["auto_select_note"] == CAN_VIN_MATCH_NOTE


# ── Fork-switch persistence ───────────────────────────────────────────────────

TESLA_NAV_KEYS = ("EVTeslaNavEnabled", "EVNavTurnSlowEnabled", "EVTeslaNavSetupPrompted", "NavigationEnabled")


def test_settings_backup_includes_tesla_nav_keys():
  for key in TESLA_NAV_KEYS:
    assert key in ALL_BACKED_UP_KEYS


def test_fork_switch_restores_tesla_nav_settings_without_reprompting(tmp_path, monkeypatch):
  monkeypatch.setenv("EV_SETTINGS_BACKUP_PATH", str(tmp_path / "ev" / "settings_backup.json"))
  bfile = str(tmp_path / "ev" / "settings_backup.json")
  cfg_p = tmp_path / "ev" / "tesla_nav_config.json"
  save_config({"client_id": "cid", "refresh_token": "ref", "vin": CAR_VIN}, cfg_p)

  params = FakeParams()
  params.put_bool("EVTeslaNavEnabled", True)
  params.put_bool("EVNavTurnSlowEnabled", False)
  params.put_bool("EVTeslaNavSetupPrompted", True)
  params.put_bool("NavigationEnabled", True)
  assert save_ev_settings_backup(params, path=bfile, force=True)

  # Switch to another fork that wipes /data/params (media files under /data/media/0/ev stay).
  params.data.clear()

  # First boot back on this fork: restore happens before defaults are filled.
  assert restore_ev_settings_backup(params, path=bfile) == 4
  defaults = {"EVTeslaNavEnabled": False, "EVNavTurnSlowEnabled": True,
              "EVTeslaNavSetupPrompted": False, "NavigationEnabled": False}
  for key, default in defaults.items():
    if params.get(key) is None:
      params.put_bool(key, default)

  assert params.get_bool("EVTeslaNavEnabled") is True
  assert params.get_bool("EVNavTurnSlowEnabled") is False
  assert params.get_bool("EVTeslaNavSetupPrompted") is True
  assert params.get_bool("NavigationEnabled") is True
  assert flow.configured(cfg_p) is True
  assert flow.should_show_first_run_prompt(params, started=False, config_path=cfg_p) is False
  assert flow.toggle_needs_setup(params, True, config_path=cfg_p) is False


def test_setup_flow_mirrors_prompt_answer_to_backup(tmp_path, monkeypatch):
  import json
  bfile = tmp_path / "ev" / "settings_backup.json"
  monkeypatch.setenv("EV_SETTINGS_BACKUP_PATH", str(bfile))
  params = FakeParams()
  flow.answer_first_run_prompt(params, accepted=False)
  saved = json.loads(bfile.read_text())["params"]
  assert saved["EVTeslaNavSetupPrompted"] is True
  assert saved.get("EVTeslaNavEnabled", False) is False  # unset stays unset; default is Off
