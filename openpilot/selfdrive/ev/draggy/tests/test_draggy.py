import json
import math
import os
import threading
import urllib.request

import pytest

from openpilot.selfdrive.ev.draggy import store
from openpilot.selfdrive.ev.draggy.can_power import decode_di_torque1, kw_to_hp, motor_power_kw
from openpilot.selfdrive.ev.draggy.dash_api import DraggyError, handle_draggy, read_draggy
from openpilot.selfdrive.ev.draggy.timer import (
  ARMING, DONE, EIGHTH_MILE_M, IDLE, MPH_TO_MS, QUARTER_MILE_M, READY, V_40_MPH, V_60_MPH,
  DraggyTimer, grade_pct_from_pitch,
)

DT = 0.01
ACCEL = 4.0  # m/s^2 constant launch


def stopped(timer, t0, dur=1.0, gear="drive"):
  t = t0
  while t < t0 + dur - 1e-9:
    timer.update(t, 0.0, gear)
    t += DT
  return t


def launch(timer, t0, accel=ACCEL, until_v=None, max_t=40.0, gear="drive", power=None, pitch=None, let_off_after=None):
  """Constant-accel pull from standstill. Returns (t, list of samples)."""
  t = t0
  samples = []
  while t < t0 + max_t:
    tau = t - t0
    v = accel * tau
    if let_off_after is not None and v >= let_off_after:
      v = let_off_after - 1.5 * (tau - let_off_after / accel)
      v = max(0.0, v)
    if power is not None:
      timer.set_power(t, *power(tau))
    if pitch is not None:
      timer.set_pitch(pitch)
    timer.update(t, v, gear)
    samples.append((t, v))
    if until_v is not None and v >= until_v:
      break
    if timer.state == DONE:
      break
    t += DT
  return t, samples


def armed_ready(timer):
  t = stopped(timer, 100.0)
  assert timer.offer_visible()
  timer.command("arm", t)
  assert timer.state == READY
  return t


def test_idle_never_triggers_or_records():
  tm = DraggyTimer()
  t = stopped(tm, 0.0)
  _, _ = launch(tm, t, until_v=35.0)
  assert tm.state == IDLE
  assert tm.result is None
  assert tm.take_pending_save() is None


def test_offer_only_stopped_in_drive():
  tm = DraggyTimer()
  tm.update(0.0, 0.0, "park")
  assert not tm.offer_visible()
  tm.update(0.1, 0.0, "drive")
  assert tm.offer_visible()
  tm.update(0.2, 5.0, "drive")
  assert not tm.offer_visible()   # ignored and drove off: gone, still idle
  assert tm.state == IDLE
  tm.enabled = False
  tm.update(0.3, 0.0, "drive")
  assert not tm.offer_visible()


def test_state_transitions_full_cycle():
  tm = DraggyTimer()
  assert tm.state == IDLE
  # arm while moving -> ARMING
  tm.update(0.0, 10.0, "drive")
  tm.command("arm", 0.0)
  assert tm.state == ARMING
  assert tm.status()["message"] == "Come to a stop to arm"
  t = 0.1
  while t < 2.0 + DT:
    tm.update(t, max(0.0, 10.0 - 5.0 * t), "drive")
    t += DT
  t = stopped(tm, t, 0.3)
  assert tm.state == ARMING          # not yet 0.5 s stopped
  t = stopped(tm, t, 0.4)
  assert tm.state == READY
  assert tm.status()["message"] == "READY \u2014 Launch!"
  launch(tm, t, max_t=30.0)
  assert tm.state == DONE
  tm.command("dismiss", tm.t)
  assert tm.state == IDLE


def test_pill_tap_when_stopped_goes_ready_and_run_again():
  tm = DraggyTimer()
  t = armed_ready(tm)
  launch(tm, t, max_t=30.0)
  assert tm.state == DONE
  t = stopped(tm, tm.t + DT, 1.0)
  tm.command("again", t)
  assert tm.state == READY
  tm.command("cancel", t)
  assert tm.state == IDLE


def test_done_auto_dismiss_after_20s():
  tm = DraggyTimer()
  t = armed_ready(tm)
  launch(tm, t, max_t=30.0)
  assert tm.state == DONE
  t_done = tm.t
  tt = t_done + DT
  while tt < t_done + 19.5:
    tm.update(tt, 30.0, "drive")
    tt += 0.5
  assert tm.state == DONE
  tm.update(t_done + 20.1, 30.0, "drive")
  assert tm.state == IDLE


def analytic_time(v):
  return v / ACCEL


def test_split_interpolation_accuracy():
  tm = DraggyTimer()
  t = armed_ready(tm)
  launch(tm, t, max_t=30.0)
  res = tm.result
  assert res is not None
  assert tm.state == DONE
  assert res["reason"] == "quarter_mile"
  assert res["t_0_40_mph"] == pytest.approx(analytic_time(V_40_MPH), abs=0.005)
  assert res["t_0_60_mph"] == pytest.approx(analytic_time(V_60_MPH), abs=0.005)
  assert res["t_0_100_kph"] == pytest.approx(analytic_time(100 / 3.6), abs=0.005)
  # distance = a t^2 / 2
  assert res["t_eighth_mile"] == pytest.approx(math.sqrt(2 * EIGHTH_MILE_M / ACCEL), abs=0.01)
  assert res["t_quarter_mile"] == pytest.approx(math.sqrt(2 * QUARTER_MILE_M / ACCEL), abs=0.01)
  trap = ACCEL * math.sqrt(2 * QUARTER_MILE_M / ACCEL) / MPH_TO_MS
  assert res["trap_quarter_mph"] == pytest.approx(trap, abs=0.3)
  saved = tm.take_pending_save()
  assert saved is not None and saved["valid"]


def test_launch_start_interpolated_back_to_zero():
  # samples offset so no sample lands exactly at speed 0 after launch
  tm = DraggyTimer()
  t = armed_ready(tm)
  launch(tm, t + 0.003, max_t=30.0)
  assert tm.result["t_0_60_mph"] == pytest.approx(analytic_time(V_60_MPH), abs=0.01)


def encode_di_torque1(torque_nm, rpm):
  tq = int(round(torque_nm / 0.25)) & 0x1FFF
  rp = int(round(rpm)) & 0xFFFF
  raw = (tq << 16) | (rp << 32)
  return raw.to_bytes(8, "little")


def test_can_decode_and_peak_power():
  dat = encode_di_torque1(250.0, 6000)
  tq, rpm = decode_di_torque1(dat)
  assert tq == pytest.approx(250.0)
  assert rpm == pytest.approx(6000)
  neg = decode_di_torque1(encode_di_torque1(-80.0, 5000))
  assert neg[0] == pytest.approx(-80.0)
  assert decode_di_torque1(b"\x00\x00") is None
  kw = motor_power_kw(250.0, 6000)
  assert kw == pytest.approx(250.0 * 6000 * 2 * math.pi / 60 / 1000)
  assert kw_to_hp(kw) == pytest.approx(kw * 1.34102)

  tm = DraggyTimer()
  t = armed_ready(tm)

  def power(tau):
    d = decode_di_torque1(encode_di_torque1(300.0 if tau < 3 else 150.0, 1000 + 1500 * tau))
    return d
  launch(tm, t, max_t=30.0, power=power)
  res = tm.result
  # peak only over the run itself (launch to the 1/4-mile finish)
  n_run = int(round(res["t_quarter_mile"] / DT)) + 1
  peak = max(motor_power_kw(*(power(i * DT))) for i in range(n_run))
  assert res["peak_kw"] == pytest.approx(peak, rel=0.02)
  assert res["peak_hp"] == pytest.approx(res["peak_kw"] * 1.34102, rel=0.01)


def test_power_missing_shows_none():
  tm = DraggyTimer()
  t = armed_ready(tm)
  launch(tm, t, max_t=30.0)
  assert tm.result["peak_kw"] is None and tm.result["peak_hp"] is None


def test_grade_calculation():
  assert grade_pct_from_pitch(0.0) == 0.0
  assert grade_pct_from_pitch(math.atan(0.05)) == pytest.approx(5.0)
  tm = DraggyTimer()
  t = armed_ready(tm)
  launch(tm, t, max_t=30.0, pitch=math.atan(0.03))
  assert tm.result["avg_grade_pct"] == pytest.approx(3.0, abs=0.01)
  assert "uphill" in tm.result["note"]


def test_letoff_completion_after_40():
  tm = DraggyTimer()
  t = armed_ready(tm)
  launch(tm, t, max_t=30.0, let_off_after=22.0)   # ~49 mph then slows
  assert tm.state == DONE
  assert tm.result["reason"] == "let_off"
  assert tm.result["t_0_40_mph"] is not None
  assert tm.result["t_quarter_mile"] is None
  assert tm.result["valid"]


def test_timeout_abort_before_40():
  tm = DraggyTimer()
  t = armed_ready(tm)
  launch(tm, t, accel=0.3, max_t=35.0)
  assert tm.state == DONE
  assert tm.result["aborted"]
  assert tm.take_pending_save() is None


def test_cancel_while_armed_returns_idle():
  tm = DraggyTimer()
  t = armed_ready(tm)
  tm.command("cancel", t)
  assert tm.state == IDLE


def test_persistence_atomic_and_capped(tmp_path):
  base = str(tmp_path)
  for i in range(store.MAX_RUNS + 5):
    store.append_run({"id": str(i), "t_0_60_mph": 5.0 + i * 0.1, "peak_hp": 100 + i}, base)
  runs = store.load_runs(base)
  assert len(runs) == store.MAX_RUNS
  assert runs[0]["id"] == "5"
  assert not [n for n in os.listdir(base) if n.endswith(".tmp")]
  bests = store.personal_bests(runs)
  assert bests["t_0_60_mph"] == pytest.approx(5.5)
  assert bests["peak_hp"] == 100 + store.MAX_RUNS + 4
  store.delete_run("5", base)
  assert store.load_runs(base)[0]["id"] == "6"
  store.clear_runs(base)
  assert store.load_runs(base) == []


def test_command_files_roundtrip(tmp_path):
  base = str(tmp_path)
  assert store.send_command("arm", base)
  assert store.send_command("cancel", base)
  assert not store.send_command("bogus", base)
  cmds = [c["cmd"] for c in store.pop_commands(base)]
  assert cmds == ["arm", "cancel"]
  assert store.pop_commands(base) == []


def test_dash_api(tmp_path):
  base = str(tmp_path)
  store.append_run({"id": "a", "t_0_60_mph": 4.8, "peak_hp": 300}, base)
  out = read_draggy(None, base)
  assert out["enabled"] is True
  assert out["count"] == 1
  assert out["bests"]["t_0_60_mph"] == 4.8
  assert out["status"]["running"] is False
  out = handle_draggy({"action": "arm"}, None, base)
  assert out["ok"]
  assert [c["cmd"] for c in store.pop_commands(base)] == ["arm"]
  handle_draggy({"action": "delete", "id": "a"}, None, base)
  assert store.load_runs(base) == []
  with pytest.raises(DraggyError):
    handle_draggy({"action": "launch"}, None, base)


def test_dash_http_routes(tmp_path, monkeypatch):
  monkeypatch.setenv("EV_DATA_DIR", str(tmp_path))
  from openpilot.selfdrive.nap_dash.server import DashHTTPServer, Handler
  srv = DashHTTPServer(("127.0.0.1", 0), Handler)
  th = threading.Thread(target=srv.serve_forever, daemon=True)
  th.start()
  port = srv.server_address[1]
  try:
    with urllib.request.urlopen(f"http://127.0.0.1:{port}/api/draggy", timeout=5) as r:
      data = json.loads(r.read())
    assert "runs" in data and "bests" in data and "status" in data
    req = urllib.request.Request(f"http://127.0.0.1:{port}/api/draggy", data=json.dumps({"action": "arm"}).encode(),
                                 headers={"Content-Type": "application/json"}, method="POST")
    with urllib.request.urlopen(req, timeout=5) as r:
      data = json.loads(r.read())
    assert data["ok"] is True
    assert [c["cmd"] for c in store.pop_commands(str(tmp_path))] == ["arm"]
    req = urllib.request.Request(f"http://127.0.0.1:{port}/api/draggy", data=json.dumps({"action": "nope"}).encode(),
                                 headers={"Content-Type": "application/json"}, method="POST")
    with pytest.raises(urllib.error.HTTPError) as e:
      urllib.request.urlopen(req, timeout=5)
    assert e.value.code == 400
  finally:
    srv.shutdown()
    srv.server_close()
