"""A modem reset must not take qcomgpsd down (or soft-disable openpilot).

Dec 4 2026 9:03:57 PM CT: the EG25 dropped off USB (it does every ~3-5 min on this device),
the DIAG recv() raised, qcomgpsd exited 1, manager reported it not running and selfdrived
soft-disabled openpilot with processNotRunning.
"""
from types import SimpleNamespace
from typing import cast

import pytest

from openpilot.common.serial import SerialException
from openpilot.system.manager.optional_procs import OPTIONAL_PROCESS_NAMES, missing_required_processes
from openpilot.system.manager.process_config import managed_processes
from openpilot.system.qcomgpsd import qcomgpsd
from openpilot.system.qcomgpsd.modemdiag import ModemDiag


class Stop(Exception):
  """Breaks main()'s endless receive loop."""


class FakeSerial:
  def __init__(self):
    self.closed = False

  def close(self):
    self.closed = True


class FakeDiag:
  instances: list["FakeDiag"] = []

  def __init__(self, script=()):
    self.serial = FakeSerial()
    self.script = list(script)
    FakeDiag.instances.append(self)

  def recv(self):
    step = self.script.pop(0)
    if isinstance(step, BaseException):
      raise step
    return step


@pytest.fixture(autouse=True)
def fake_modem(monkeypatch):
  FakeDiag.instances = []
  calls = SimpleNamespace(wait=0, setup=[])
  monkeypatch.setattr(qcomgpsd, "wait_for_modem", lambda: setattr(calls, "wait", calls.wait + 1))
  monkeypatch.setattr(qcomgpsd, "setup_quectel", lambda d: calls.setup.append(d))
  monkeypatch.setattr(qcomgpsd.time, "sleep", lambda s: None)
  return calls


def test_reconnect_closes_old_session_and_sets_up_a_new_one(fake_modem, monkeypatch):
  monkeypatch.setattr(qcomgpsd, "ModemDiag", lambda: FakeDiag())
  old = FakeDiag()
  new = qcomgpsd.reconnect_diag(cast(ModemDiag, old))
  assert old.serial.closed
  assert new is not old
  assert fake_modem.setup == [new]
  assert fake_modem.wait == 1


def test_reconnect_retries_until_the_modem_takes_the_setup(fake_modem, monkeypatch):
  attempts = []

  def flaky_setup(d):
    attempts.append(d)
    if len(attempts) < 3:
      raise SerialException("modem still coming up")
  monkeypatch.setattr(qcomgpsd, "setup_quectel", flaky_setup)
  monkeypatch.setattr(qcomgpsd, "ModemDiag", lambda: FakeDiag())
  new = qcomgpsd.reconnect_diag()
  assert len(attempts) == 3 and attempts[-1] is new
  assert fake_modem.wait == 3  # waits for the modem each try


def test_main_survives_a_modem_reset(fake_modem, monkeypatch):
  monkeypatch.setattr(qcomgpsd.signal, "signal", lambda *a: None)
  monkeypatch.setattr(qcomgpsd, "gpio_init", lambda *a: None)
  monkeypatch.setattr(qcomgpsd, "gpio_set", lambda *a: None)
  monkeypatch.setattr(qcomgpsd.messaging, "PubMaster", lambda *a, **k: SimpleNamespace(send=lambda *x: None))
  scripts = [
    [SerialException("DIAG port reports readiness to read but returned no data")],  # first session: modem reset
    [Stop()],                                                                       # second session: reached after reconnect
  ]
  monkeypatch.setattr(qcomgpsd, "ModemDiag", lambda: FakeDiag(scripts.pop(0)))
  with pytest.raises(Stop):
    qcomgpsd.main()
  first, second = FakeDiag.instances
  assert first.serial.closed
  assert len(fake_modem.setup) == 2 and fake_modem.setup[1] is second  # first start + reconnect


def test_a_dead_qcomgpsd_never_blocks_engagement():
  assert "qcomgpsd" in OPTIONAL_PROCESS_NAMES
  dead = SimpleNamespace(name="qcomgpsd", running=False, shouldBeRunning=True)
  card_dead = SimpleNamespace(name="card", running=False, shouldBeRunning=True)
  assert missing_required_processes([dead]) == []
  assert missing_required_processes([dead, card_dead]) == ["card"]


def test_manager_restarts_and_does_not_flag_qcomgpsd():
  p = managed_processes["qcomgpsd"]
  assert p.restart_if_crash
  assert p.optional
