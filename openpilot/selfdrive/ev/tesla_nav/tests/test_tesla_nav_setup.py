"""Tesla Nav Sync onboarding: first-run prompt, toggle guard, QR URL, nap_dash auto-tab."""
from __future__ import annotations

import json
import re
import shutil
import subprocess
from pathlib import Path

import pytest

from openpilot.selfdrive.ev.tesla_nav import setup_flow as flow
from openpilot.selfdrive.ev.tesla_nav.config import save_config

ROOT = Path(__file__).resolve().parents[4]


class FakeParams:
  def __init__(self, initial=None):
    self.data = dict(initial or {})

  def get_bool(self, key):
    return bool(self.data.get(key, False))

  def put_bool(self, key, val):
    self.data[key] = bool(val)


def _configured(tmp_path):
  p = tmp_path / "cfg.json"
  save_config({"client_id": "cid", "refresh_token": "ref", "vin": "5YJSA1E26GF123456"}, p)
  return p


def _unconfigured(tmp_path):
  return tmp_path / "missing.json"


# ── First-run prompt ──────────────────────────────────────────────────────────

def test_first_run_prompt_only_offroad_unconfigured_and_never_prompted(tmp_path):
  un = _unconfigured(tmp_path)
  assert flow.should_show_first_run_prompt(FakeParams(), started=False, config_path=un)
  assert not flow.should_show_first_run_prompt(FakeParams(), started=True, config_path=un)
  assert not flow.should_show_first_run_prompt(FakeParams({flow.PROMPTED_PARAM: True}), started=False, config_path=un)
  assert not flow.should_show_first_run_prompt(FakeParams(), started=False, config_path=_configured(tmp_path))


def test_first_run_no_turns_toggle_off_and_never_nags(tmp_path):
  un = _unconfigured(tmp_path)
  params = FakeParams({flow.SYNC_PARAM: True})
  assert flow.answer_first_run_prompt(params, accepted=False) is False
  assert params.get_bool(flow.SYNC_PARAM) is False
  assert params.get_bool(flow.PROMPTED_PARAM) is True
  assert not flow.should_show_first_run_prompt(params, started=False, config_path=un)


def test_first_run_yes_opens_setup_and_never_nags(tmp_path):
  un = _unconfigured(tmp_path)
  params = FakeParams()
  assert flow.answer_first_run_prompt(params, accepted=True) is True
  assert params.get_bool(flow.SYNC_PARAM) is False  # only turned on after setup finishes
  assert not flow.should_show_first_run_prompt(params, started=False, config_path=un)


def test_prompted_param_is_registered_persistent_default_off():
  text = (ROOT / "common" / "nap_params_keys.h").read_text()
  assert re.search(r'\{"EVTeslaNavSetupPrompted", \{PERSISTENT, BOOL, "0"\}\}', text)


# ── Toggle-driven setup ───────────────────────────────────────────────────────

def test_toggle_on_while_unconfigured_opens_setup(tmp_path):
  params = FakeParams()
  assert flow.toggle_needs_setup(params, True, config_path=_unconfigured(tmp_path))
  assert params.get_bool(flow.PROMPTED_PARAM) is True


def test_toggle_on_when_configured_or_turning_off_needs_no_setup(tmp_path):
  assert not flow.toggle_needs_setup(FakeParams(), True, config_path=_configured(tmp_path))
  assert not flow.toggle_needs_setup(FakeParams(), False, config_path=_unconfigured(tmp_path))


def test_cancel_reverts_toggle_off():
  params = FakeParams({flow.SYNC_PARAM: True})
  flow.cancel_setup(params)
  assert params.get_bool(flow.SYNC_PARAM) is False


def test_finish_setup_requires_configuration(tmp_path):
  params = FakeParams()
  assert flow.finish_setup(params, config_path=_unconfigured(tmp_path)) is False
  assert not params.get_bool(flow.SYNC_PARAM)
  assert not params.get_bool(flow.NAV_PARAM)
  assert flow.finish_setup(params, config_path=_configured(tmp_path)) is True
  assert params.get_bool(flow.SYNC_PARAM) is True
  assert params.get_bool(flow.NAV_PARAM) is True


def test_settings_toggle_hooks_tesla_nav_setup():
  nap = (ROOT / "selfdrive/ui/layouts/settings/nap.py").read_text()
  assert 'if k == "EVTeslaNavEnabled":' in nap
  assert "setup_flow.toggle_needs_setup" in nap
  assert "show_setup_dialog(self._params, on_close=self._after_tesla_nav_setup)" in nap
  assert 'self._params.put_bool("EVTeslaNavEnabled", False)' in nap
  main = (ROOT / "selfdrive/ui/layouts/main.py").read_text()
  assert "maybe_show_first_run_prompt()" in main


# ── QR URL ────────────────────────────────────────────────────────────────────

@pytest.mark.parametrize("ip,expected", [
  ("192.168.1.42", "http://192.168.1.42/#tesla-nav"),
  ("100.99.9.1", "http://100.99.9.1/#tesla-nav"),
  ("", "http://100.99.9.1/#tesla-nav"),
  ("127.0.0.1", "http://100.99.9.1/#tesla-nav"),
  ("169.254.3.4", "http://100.99.9.1/#tesla-nav"),
  ("not-an-ip", "http://100.99.9.1/#tesla-nav"),
])
def test_setup_url_prefers_wifi_ip_and_falls_back_to_hotspot(ip, expected):
  assert flow.setup_url(ip) == expected


def test_setup_url_without_wifi_is_valid():
  url = flow.setup_url()
  assert url.startswith("http://") and url.endswith("/#tesla-nav")


# ── nap_dash #tesla-nav auto-tab ──────────────────────────────────────────────

def _requested_tab(hash_: str, search: str):
  node = shutil.which("node")
  if node is None:
    pytest.skip("node not installed")
  assert node is not None
  html = (ROOT / "selfdrive/nap_dash/dashboard.html").read_text()
  fn = re.search(r"function requestedTeslaNavTab\(\) \{.*?\n\}", html, re.S)
  assert fn, "requestedTeslaNavTab missing"
  script = (
    "var window = {location: " + json.dumps({"hash": hash_, "search": search}) + "};\n"
    + fn.group(0) + "\nconsole.log(JSON.stringify(requestedTeslaNavTab()));"
  )
  out = subprocess.run([node, "-e", script], capture_output=True, text=True, check=True)
  return json.loads(out.stdout)


@pytest.mark.parametrize("hash_,search,expected", [
  ("#tesla-nav", "", "tesla_nav"),
  ("#tesla_nav", "", "tesla_nav"),
  ("", "?tab=tesla-nav", "tesla_nav"),
  ("", "?x=1&tab=tesla_nav", "tesla_nav"),
  ("", "", ""),
  ("#network", "", ""),
  ("", "?tab=software", ""),
])
def test_nap_dash_auto_selects_tesla_nav_tab(hash_, search, expected):
  assert _requested_tab(hash_, search) == expected


def test_nap_dash_applies_requested_tab_after_manifest():
  html = (ROOT / "selfdrive/nap_dash/dashboard.html").read_text()
  boot = html.split('getJSON("/api/manifest"', 1)[1]
  assert "requestedTeslaNavTab()" in boot
  assert 'showPanel("tesla_nav")' in html
