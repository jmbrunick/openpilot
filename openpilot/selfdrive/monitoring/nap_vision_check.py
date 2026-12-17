"""Vision Check: NAP overlay on comma's driver monitoring.

While engaged, after about 1–3 s of awareness drain, treat the driver as
looking on the distraction / look-away path so those alerts do not
escalate. Sleep detection stays exactly as comma ships it: this module
does not touch driverState.sleepProb, the always-on sleep filter, or
distracted_types['sleep'], and sleep warnings still fire.

One hook: call apply_vision_check() from DriverMonitoring._update_events
after the stock always-on sleep warning update.
"""
from __future__ import annotations

import os
import random

from openpilot.common.realtime import DT_DMON

PARAM_VISION_CHECK = "NAPVisionCheck"
# Legacy key name from nap-alpha. Used only by the boot migration.
LEGACY_PARAM_SIMULATE_LOOKING = "NAPDmSimulateLooking"
DEFAULT_VISION_CHECK = True

# After drain starts, wait past 1.0 s, then fire uniform in (1.0 s, 3.0 s].
# Hold until gradual recovery returns awareness to 1.0.
COUNTDOWN_MIN_S = 1.0
RANDOM_WINDOW_S = 2.0
HOLD_MIN_S = 0.5
HOLD_MAX_S = 12.0
# Same cadence as the old live-toggle poll in dmonitoringd (40 frames).
PARAM_POLL_FRAMES = 40


def _param_bool(params, name: str, default: bool) -> bool:
  if params is None:
    return default
  try:
    return bool(params.get_bool(name))
  except Exception:
    return default


def _params():
  try:
    from openpilot.common.params import Params
    return Params()
  except Exception:
    return None


def read_vision_check(params=None) -> bool:
  """Current Vision Check setting. Missing or unreadable → default On."""
  return _param_bool(params if params is not None else _params(),
                     PARAM_VISION_CHECK, DEFAULT_VISION_CHECK)


def apply_vision_check_toggle(params, on: bool) -> bool:
  """Write the Vision Check param. Used by the UI and nap_dash."""
  value = bool(on)
  if params is not None:
    params.put_bool(PARAM_VISION_CHECK, value)
  return value


def migrate_vision_check_param(params=None) -> None:
  """Copy a saved legacy value to NAPVisionCheck, then drop the old key.

  Must run before manager_init's clear_all, which deletes undeclared keys.
  Does not overwrite NAPVisionCheck if it is already set.
  """
  if params is None:
    params = _params()
  if params is None:
    return
  try:
    path = params.get_param_path()
  except Exception:
    return
  legacy = os.path.join(path, LEGACY_PARAM_SIMULATE_LOOKING)
  if not os.path.isfile(legacy):
    return
  try:
    raw = open(legacy, "rb").read().strip().lower()
    on = raw not in (b"", b"0", b"false")
  except OSError:
    on = DEFAULT_VISION_CHECK
  try:
    if params.get(PARAM_VISION_CHECK) is None:
      params.put_bool(PARAM_VISION_CHECK, on, block=True)
  except Exception:
    pass
  try:
    os.unlink(legacy)
  except OSError:
    pass


class VisionCheck:
  """Cadence and looking-path wipe. State lives here, not in comma's policy."""

  def __init__(self, enabled=None, *, rng_seed=None, poll_params=None):
    # None = follow the param (and poll). True/False = locked for tests.
    self._locked = enabled is not None
    self.enabled = DEFAULT_VISION_CHECK if enabled is None else bool(enabled)
    if not self._locked:
      self.enabled = read_vision_check(poll_params)
    self._params = poll_params
    self._poll_n = 0
    self._rng = random.Random(rng_seed)
    self._countdown_s = 0.0
    self._holding = False
    self._hold_s = 0.0
    self._redraw_interval()

  def set_enabled(self, on: bool) -> None:
    self._locked = True
    self.enabled = bool(on)
    if not self.enabled:
      self._end_hold(redraw=False)

  def _redraw_interval(self) -> None:
    """Fire time in (1.0 s, 3.0 s] after drain start: 1 s + uniform (0, 2 s]."""
    delay = (1.0 - self._rng.random()) * RANDOM_WINDOW_S
    self._fire_s = COUNTDOWN_MIN_S + delay

  def _end_hold(self, redraw=True) -> None:
    self._holding = False
    self._hold_s = 0.0
    self._countdown_s = 0.0
    if redraw:
      self._redraw_interval()

  def _maybe_refresh_param(self) -> None:
    if self._locked:
      return
    self._poll_n += 1
    if self._poll_n % PARAM_POLL_FRAMES != 1:
      return
    was = self.enabled
    self.enabled = read_vision_check(self._params)
    if was and not self.enabled:
      self._end_hold(redraw=False)

  def _apply_looking_path(self, dm) -> None:
    """Treat the driver as looking on the distraction path only.

    Leaves sleep_prob, the always-on sleep filter, and
    distracted_types['sleep'] untouched.
    """
    dm.face_detected = True
    dm.pose.low_std = True
    dm.is_model_uncertain = False
    sleep = bool(dm.distracted_types.get("sleep"))
    dm.distracted_types["pose"] = False
    dm.distracted_types["eye"] = False
    dm.distracted_types["phone"] = False
    dm.driver_distracted = False
    dm.driver_distraction_filter.x = 0.0
    dm.distracted_types["sleep"] = sleep

  def apply(self, dm, op_engaged, allow=True) -> None:
    """Run one tick. Call after the stock sleep-warning update."""
    self._maybe_refresh_param()
    if not (allow and self.enabled and op_engaged):
      if not op_engaged:
        self._end_hold(redraw=False)
      return

    # SL flagged: step aside so the stock engaged escalation runs unchanged.
    sleep = bool(dm.distracted_types.get("sleep"))

    if self._holding:
      if sleep:
        self._end_hold(redraw=True)
        return
      self._apply_looking_path(dm)
      self._hold_s += DT_DMON
      self._countdown_s = 0.0
      # Stock looking recovery requires awareness > 0 (red does not climb).
      if dm.awareness <= 0. and self._hold_s + 1e-9 >= HOLD_MIN_S:
        dm._reset_awareness()
      done = (self._hold_s + 1e-9 >= HOLD_MAX_S or
              (dm.awareness >= 1.0 - 1e-9 and self._hold_s + 1e-9 >= HOLD_MIN_S))
      if done:
        self._end_hold(redraw=True)
      return

    if sleep:
      self._countdown_s = 0.0
      return

    if dm.awareness < 1.0:
      self._countdown_s += DT_DMON
    else:
      self._countdown_s = 0.0
      return
    if (self._countdown_s > COUNTDOWN_MIN_S and
        self._countdown_s + 1e-9 >= self._fire_s):
      self._holding = True
      self._hold_s = DT_DMON
      self._apply_looking_path(dm)


def bind_vision_check(dm, enabled=None, *, rng_seed=None, poll_params=None) -> VisionCheck:
  """Attach a VisionCheck to a DriverMonitoring (tests, or a locked setting)."""
  vc = VisionCheck(enabled=enabled, rng_seed=rng_seed, poll_params=poll_params)
  dm._nap_vision_check = vc
  return vc


def apply_vision_check(dm, op_engaged, allow=True) -> None:
  """The single hook into comma's driver monitoring."""
  vc = getattr(dm, "_nap_vision_check", None)
  if vc is None:
    vc = VisionCheck()
    dm._nap_vision_check = vc
  vc.apply(dm, op_engaged, allow=allow)
