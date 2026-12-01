"""HUD chip and ding for the red-light-in-path experiment.

Reuses stoplightd's RED LIGHT / GREEN - GO chip and light_green.wav.
Stoplightd wins when both are active. No new icon or sound file.
"""
from types import SimpleNamespace

from openpilot.selfdrive.ui.onroad.stoplight_chip import (
  GREEN_FLASH_S, GREEN_TEXT, PATH_HOLD_S, RED_RGBA, RED_TEXT, STALE_S, StoplightChip, chip_from_sm,
)
from openpilot.selfdrive.ui.stoplight_chime import (
  PATH_CLEAR_TICKS, PATH_COOLDOWN_S, STOPLIGHT_CHIME_FILE, PathDing, path_blocked_by_stoplight, should_ding,
)


def stop(red=False, green=False, gated=True, enabled=True, chime=False):
  return SimpleNamespace(enabled=enabled, gated=gated, redLight=red, green=green, chime=chime)


def path(red=False, enabled=True, streak=0):
  return SimpleNamespace(enabled=enabled, redInPath=red, streak=streak)


def test_stopped_red_and_green_flash_unchanged():
  chip = StoplightChip()
  assert chip.update(stop(red=True), 0.1, 0.0)[0] == RED_TEXT
  # A path flag present at the same time does not change the stopped-red chip.
  assert chip.update(stop(red=True), 0.1, 0.5, path(red=True, streak=3), 0.1)[0] == RED_TEXT
  assert chip.update(stop(green=True), 0.1, 1.0, path(red=True, streak=3), 0.1)[0] == GREEN_TEXT
  assert chip.update(stop(green=True), 0.1, 1.0 + GREEN_FLASH_S - 0.1)[0] == GREEN_TEXT
  assert chip.update(stop(green=True), 0.1, 1.0 + GREEN_FLASH_S + 0.6) is None
  # After the flash, a still-held path flag may show red.
  chip = StoplightChip()
  chip.update(stop(green=True), 0.1, 1.0, path(red=True, streak=2), 0.1)
  assert chip.update(stop(green=True), 0.1, 1.0 + GREEN_FLASH_S + 0.6, path(red=True, streak=4), 0.1)[0] == RED_TEXT


def test_path_red_shows_same_chip_while_moving():
  chip = StoplightChip()
  got = chip.update(None, 1e9, 0.0, path(red=True, streak=1), 0.1)
  assert got == (RED_TEXT, RED_RGBA)
  # Stoplightd idle (moving, not gated) does not hide the path flag.
  got = chip.update(stop(gated=False), 0.1, 0.2, path(red=True, streak=2), 0.1)
  assert got[0] == RED_TEXT


def test_path_hold_covers_one_hertz_gap():
  chip = StoplightChip()
  chip.update(None, 1e9, 0.0, path(red=True, streak=1), 0.0)
  # 1 Hz: the next message is a second away; the hold keeps the chip up.
  assert chip.update(None, 1e9, 1.0, path(red=False), 0.05)[0] == RED_TEXT
  assert chip.update(None, 1e9, 0.0 + PATH_HOLD_S - 0.05, path(red=False), 1.0)[0] == RED_TEXT
  assert chip.update(None, 1e9, 0.0 + PATH_HOLD_S + 0.05, path(red=False), 2.0) is None


def test_path_off_or_stale_or_disabled_shows_nothing():
  chip = StoplightChip()
  assert chip.update(None, 1e9, 0.0, path(red=True, enabled=False, streak=1), 0.1) is None
  assert chip.update(None, 1e9, 0.0, path(red=False), 0.1) is None
  assert chip.update(None, 1e9, 0.0, path(red=True, streak=1), STALE_S + 0.1) is None
  assert chip.update(None, 1e9, 0.0, None, 0.1) is None
  # A bad message is ignored, not a crash.
  assert chip.update(object(), 0.1, 0.0, object(), 0.1) is None


def test_stoplight_idle_while_stopped_wins_over_path():
  # Stopped in Drive, stoplightd has no confirmed red: do not paint a path flag
  # over that "no light" state.
  chip = StoplightChip()
  assert chip.update(stop(), 0.1, 0.0, path(red=True, streak=2), 0.1) is None


def test_chip_from_sm_reads_both_messages():
  chip = StoplightChip()
  sm = SimpleNamespace(seen={"stoplightNAP": False, "redLightPathNAP": False}, recv_time={}, __getitem__=None)
  assert chip_from_sm(chip, sm, 1.0) is None

  class SM:
    def __init__(self):
      self.seen = {"stoplightNAP": True, "redLightPathNAP": True}
      self.recv_time = {"stoplightNAP": 10.0, "redLightPathNAP": 10.0}
      self._msgs = {"stoplightNAP": stop(gated=False), "redLightPathNAP": path(red=True, streak=1)}

    def __getitem__(self, name):
      return self._msgs[name]

  assert chip_from_sm(chip, SM(), 10.1)[0] == RED_TEXT


def test_path_ding_once_on_first_latch():
  d = PathDing()
  assert d.update(path(red=True, streak=1), 0.0) is True
  assert d.update(path(red=True, streak=2), 1.0) is False
  assert d.update(path(red=True, streak=9), 2.0) is False


def test_path_ding_cooldown_and_clear_gap():
  d = PathDing()
  assert d.update(path(red=True, streak=1), 0.0) is True
  # Off for one tick is not enough; the next first-latch is still in the cooldown.
  assert d.update(path(red=False), 1.0) is False
  assert d.update(path(red=True, streak=1), 2.0) is False
  # Off for CLEAR_TICKS, but still inside the 10 s cooldown.
  for i in range(PATH_CLEAR_TICKS):
    assert d.update(path(red=False), 3.0 + i) is False
  assert d.update(path(red=True, streak=1), 6.0) is False
  # After the cooldown, a new first latch dings.
  assert d.update(path(red=False), 11.0) is False
  for i in range(PATH_CLEAR_TICKS):
    d.update(path(red=False), 12.0 + i)
  assert d.update(path(red=True, streak=1), 0.0 + PATH_COOLDOWN_S + 3.0) is True


def test_path_ding_needs_clear_gap_even_after_cooldown():
  d = PathDing()
  assert d.update(path(red=True, streak=1), 0.0) is True
  # Still red, streak kept growing past the cooldown: do not ding again for the same light.
  assert d.update(path(red=True, streak=20), PATH_COOLDOWN_S + 1.0) is False


def test_path_ding_blocked_while_stoplight_owns_the_state():
  d = PathDing()
  assert d.update(path(red=True, streak=1), 0.0, stop(red=True), 0.1) is False
  assert path_blocked_by_stoplight(stop(red=True), 0.1)
  assert path_blocked_by_stoplight(stop(green=True), 0.1)
  assert not path_blocked_by_stoplight(stop(gated=False), 0.1)
  assert not path_blocked_by_stoplight(stop(red=True), STALE_S + 1.0)
  # Once stoplightd is no longer in that state, the first latch can ding.
  assert d.update(path(red=True, streak=1), 1.0, stop(gated=False), 0.1) is True


def test_path_ding_off_when_toggle_is_off_or_message_is_bad():
  d = PathDing()
  assert d.update(path(red=True, enabled=False, streak=1), 0.0) is False
  assert d.update(object(), 0.0) is False
  assert d.update(None, 0.0) is False
  # Stoplightd's own ding helper is unchanged.
  assert should_ding(stop(chime=True))
  assert not should_ding(stop(enabled=False, chime=True))
  assert STOPLIGHT_CHIME_FILE == "light_green.wav"
