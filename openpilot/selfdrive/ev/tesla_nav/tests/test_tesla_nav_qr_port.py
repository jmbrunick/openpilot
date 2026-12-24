"""Tesla Nav QR code must point at the port nap_dash actually bound (80 or 7070)."""
from __future__ import annotations

from openpilot.selfdrive.ev.tesla_nav import setup_flow as flow

IP = "10.234.4.183"


def _probe(open_ports):
  return lambda port: port in open_ports


def test_recorded_7070_confirmed_by_probe(tmp_path):
  f = tmp_path / "port"
  f.write_text("7070")
  port = flow.detect_dash_port(str(f), probe=_probe({7070}))
  assert port == 7070
  assert flow.setup_url(IP, port=port) == f"http://{IP}:7070/#tesla-nav"


def test_recorded_80_gives_plain_url(tmp_path):
  f = tmp_path / "port"
  f.write_text("80")
  port = flow.detect_dash_port(str(f), probe=_probe({80}))
  assert port == 80
  assert flow.setup_url(IP, port=port) == f"http://{IP}/#tesla-nav"


def test_stale_recorded_port_falls_back_to_listening_port(tmp_path):
  f = tmp_path / "port"
  f.write_text("80")
  assert flow.detect_dash_port(str(f), probe=_probe({7070})) == 7070


def test_no_record_probes_80_then_7070(tmp_path):
  missing = str(tmp_path / "missing")
  assert flow.detect_dash_port(missing, probe=_probe({80, 7070})) == 80
  assert flow.detect_dash_port(missing, probe=_probe({7070})) == 7070


def test_nothing_listening_defaults_to_7070_or_record(tmp_path):
  missing = str(tmp_path / "missing")
  assert flow.detect_dash_port(missing, probe=_probe(set())) == 7070
  f = tmp_path / "port"
  f.write_text("8080")
  assert flow.detect_dash_port(str(f), probe=_probe(set())) == 8080
  f.write_text("garbage")
  assert flow.detect_dash_port(str(f), probe=_probe(set())) == 7070


def test_real_socket_probe_detects_bound_7070(tmp_path, monkeypatch):
  import socket
  srv = socket.socket()
  try:
    srv.bind(("127.0.0.1", 7070))
  except OSError:
    srv.close()
    return  # port busy on this host; probe logic covered by mocked tests
  srv.listen(1)
  try:
    monkeypatch.delenv("NAP_DASH_PORT_FILE", raising=False)
    port = flow.detect_dash_port(str(tmp_path / "missing"))
    assert port == 7070
  finally:
    srv.close()
