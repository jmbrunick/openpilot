from openpilot.selfdrive.ev.flashing_red.detect import FlashingRedDetector, LampObs
from openpilot.selfdrive.ev.flashing_red.departure import DEPART_SPEED_MS, StopDeparture
from openpilot.selfdrive.ev.flashing_red.control import FlashingRedStop

MPH = 0.44704


def _run(seq, hz=10.0, width=1928.0):
  """seq: list of (reds, other) per frame. Returns (ever_confirmed, detector)."""
  det = FlashingRedDetector(frame_width=width)
  ever = False
  for k, (reds, other) in enumerate(seq):
    if det.update(k / hz, [LampObs(*p) for p in reds], other):
      ever = True
  return ever, det


def _beacon(seconds=8.0, hz=10.0, period=1.1, duty=0.5, alternate=True, drop=()):
  """Upper/lower flashing red. alternate: heads take turns (one always lit)."""
  seq = []
  n = int(seconds * hz)
  for k in range(n):
    t = k / hz
    phase = (t % period) / period
    reds = []
    if alternate:
      if phase < duty:
        reds.append((900.0, 300.0))   # upper
      else:
        reds.append((900.0, 340.0))   # lower
    else:
      if phase < duty:
        reds.append((900.0, 300.0))
    if k in drop:
      reds = []
    seq.append((reds, False))
  return seq


def test_steady_alternating_flashing_triggers():
  ever, det = _run(_beacon())
  assert ever
  assert det.confirmed


def test_steady_single_head_flashing_triggers():
  ever, _ = _run(_beacon(alternate=False))
  assert ever


def test_steady_flashing_at_5hz_and_4hz():
  for hz in (5.0, 4.0):
    ever, _ = _run(_beacon(seconds=10.0, hz=hz), hz=hz)
    assert ever, hz


def test_solid_red_with_dropouts_does_not_trigger():
  hz = 10.0
  seq = []
  for k in range(int(8 * hz)):
    reds = [] if k in (12, 13, 31, 50) else [(900.0, 300.0)]
    seq.append((reds, False))
  ever, _ = _run(seq, hz=hz)
  assert not ever


def test_solid_red_does_not_trigger():
  seq = [([(900.0, 300.0)], False)] * 80
  ever, _ = _run(seq)
  assert not ever


def test_red_then_green_does_not_trigger():
  hz = 10.0
  seq = []
  for k in range(int(8 * hz)):
    t = k / hz
    if t < 4.0:
      seq.append(([(900.0, 300.0)], False))
    else:
      seq.append(([], True))
  ever, det = _run(seq, hz=hz)
  assert not ever
  assert not det.confirmed


def test_flashing_with_green_seen_does_not_trigger():
  seq = _beacon()
  seq[3] = (seq[3][0], True)   # green seen before the blink pattern completes
  ever, _ = _run(seq)
  assert not ever


def test_irregular_blink_does_not_trigger():
  # red, no red, red but far too slow for a beacon (about 15 flashes / min)
  hz = 10.0
  pattern = []
  for _ in range(3):
    pattern += [True] * int(2.0 * hz) + [False] * int(2.0 * hz)
  seq = [([(900.0, 300.0)] if on else [], False) for on in pattern]
  ever, _ = _run(seq, hz=hz)
  assert not ever


def _drive(samples):
  """samples: (v_mph, brake). Returns list of release results."""
  d = StopDeparture()
  return [d.update(v * MPH, b) for v, b in samples]


def test_release_before_below_1mph_does_not_release():
  out = _drive([(8, False), (5, True), (3, True), (2, True), (1.5, False), (1.2, False)])
  assert not any(out)


def test_release_after_below_1mph_releases():
  out = _drive([(8, False), (5, True), (2, True), (0.6, True), (0.3, False)])
  assert out[-1] is True
  assert sum(out) == 1


def test_release_exactly_at_threshold_needs_below_1():
  out = _drive([(3, True), (1.0, True), (1.0, False)])
  assert not any(out)
  assert DEPART_SPEED_MS < 1.0 * MPH + 1e-9


def test_control_holds_until_departed():
  c = FlashingRedStop()
  a, hold = 0.5, False
  v = 6.0
  for _ in range(200):
    a, hold = c.step(0.05, v, 0.5, True, False)
    v = max(0.0, v + a * 0.05)
  assert v < 0.5
  assert hold
  a2, hold2 = c.step(0.05, 0.2, 0.5, True, True)
  assert not hold2
  assert a2 == 0.5
