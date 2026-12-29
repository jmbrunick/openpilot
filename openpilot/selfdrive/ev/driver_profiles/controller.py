"""Session state machine for automatic zero-setup driver profiles.

Rules:
1. Identify ONCE per seat session (normally while parked, v_ego <= 0.5 m/s):
   - No profiles yet -> auto-create Driver 1 with face descriptor + baseline settings.
   - Matches existing profile -> apply that driver's settings (with anti-feedback guard)
     and lock session to that driver.
   - Unrecognized face -> hold face descriptor in memory (no throwaway profile yet)
     and lock session as UNRECOGNIZED so camera does not keep running.
   - The single initial startup scan may also complete if the car is already moving
     (cold boot while already rolling), but only after the CPU-headroom gate opens.
     Once it completes, the session is locked for the rest of the drive.
2. Never re-run face recognition once identified/locked or while in motion.
3. Settings change watcher (only safe allowlisted params, ignoring our own applies):
   - If session is IDENTIFIED -> save changed settings directly to active driver's profile
     with zero camera re-checks.
   - If session is UNRECOGNIZED -> auto-create Driver N using the seat-entry face
     descriptor + changed settings (leaving Driver 1 untouched) and lock to Driver N.
   - If an unrecognized guest never changes any setting -> no junk profile is created.
4. Seat exit (GTW_driverPresent False for debounce, or offroad) resets the session lock
   so the next driver who sits down is checked fresh.
5. Dual-occlusion / obscured-face gentle retry: if no clean face reading can be
   obtained (sunglasses AND mask/scarf covering the face, or the face is
   temporarily obscured), never create a profile, never lock as UNRECOGNIZED,
   and never give up after the 20 s / 90 s window. Instead keep the session
   IDENTIFYING in a low-priority backoff: release the cabin camera between
   checks and re-attempt about every 14 s (only when the CPU has headroom, and
   allowed while moving). A clear reading runs the normal match/apply/lock.
6. In-motion reboot latch (session_latch.json, 0600 atomic): while an identified driver
   is in motion, remember that driver (throttled writes). If the daemon restarts within
   LATCH_MAX_AGE_S and the latch says in_motion, resume that driver without any camera
   scan. Parked + seat exit / offroad clears the latch.
"""
from __future__ import annotations

import json
import os
import time
from dataclasses import dataclass
from typing import Any
from collections.abc import Callable

from openpilot.selfdrive.ev.driver_profiles.cpu_gate import CpuHeadroomGate
from openpilot.selfdrive.ev.driver_profiles.face_features import (
  FaceDescriptor,
  UnusableFace,
  is_usable_descriptor,
)
from openpilot.selfdrive.ev.driver_profiles.params_allowlist import (
  apply_tracked_settings,
  settings_diff,
  snapshot_tracked_settings,
)
from openpilot.selfdrive.ev.driver_profiles.presence import (
  PARKED_SPEED_MS,
  DriverPresenceTracker,
)
from openpilot.selfdrive.ev.driver_profiles.store import (
  DriverProfileStore,
  atomic_write_json,
  latch_path,
)

IDENTIFY_TIMEOUT_S = 20.0
STARTUP_IDENTIFY_TIMEOUT_S = 90.0
APPLY_SUPPRESS_S = 2.5
LATCH_REFRESH_S = 30.0
LATCH_MAX_AGE_S = 300.0
# Gentle backoff retry after an unusable/obscured face reading.
RETRY_INTERVAL_S = 14.0        # one re-attempt about every 12-15 s
RETRY_ATTEMPT_WINDOW_S = 2.5   # camera open at most this long per re-attempt

STATE_EMPTY = "EMPTY"
STATE_IDENTIFYING = "IDENTIFYING"
STATE_IDENTIFIED = "IDENTIFIED"
STATE_UNRECOGNIZED = "UNRECOGNIZED"


@dataclass(frozen=True)
class StepResult:
  event: str
  session_state: str
  active_profile_id: str | None
  active_profile_name: str | None
  applied_keys: tuple[str, ...] = ()
  match_score: float | None = None


class SessionLatch:
  """Small persisted marker: who was driving while the car was in motion."""

  def __init__(self, base_dir: Any) -> None:
    self.path = latch_path(base_dir)

  def read(self) -> dict[str, Any] | None:
    try:
      data = json.loads(self.path.read_text(encoding="utf-8"))
      return data if isinstance(data, dict) else None
    except Exception:
      return None

  def write(self, profile_id: str, wall_s: float) -> None:
    atomic_write_json(self.path, {
      "active_profile_id": str(profile_id),
      "in_motion": True,
      "updated_wall_s": round(float(wall_s), 3),
    }, mode=0o600)

  def clear(self) -> None:
    try:
      os.unlink(self.path)
    except FileNotFoundError:
      pass
    except OSError:
      pass

  @property
  def exists(self) -> bool:
    return self.path.exists()


class DriverProfileController:
  """Pure state machine coordinating presence, face matching, and settings sync."""

  def __init__(
    self,
    store: DriverProfileStore,
    presence: DriverPresenceTracker | None = None,
    parked_speed_ms: float = PARKED_SPEED_MS,
    identify_timeout_s: float = IDENTIFY_TIMEOUT_S,
    apply_suppress_s: float = APPLY_SUPPRESS_S,
    headroom_gate: CpuHeadroomGate | None = None,
    wall_clock: Callable[[], float] | None = None,
    startup_identify_timeout_s: float = STARTUP_IDENTIFY_TIMEOUT_S,
    latch_enabled: bool = True,
  ) -> None:
    self.store = store
    self.presence = presence or DriverPresenceTracker(parked_speed_ms=parked_speed_ms)
    self.parked_speed_ms = float(parked_speed_ms)
    self.identify_timeout_s = float(identify_timeout_s)
    self.startup_identify_timeout_s = float(startup_identify_timeout_s)
    self.apply_suppress_s = float(apply_suppress_s)
    self.headroom_gate = headroom_gate
    self.wall_clock = wall_clock or time.time  # noqa: TID251  wall seconds survive reboots
    self.latch = SessionLatch(store.base_dir) if latch_enabled else None

    self.session_state: str = STATE_EMPTY
    self.active_profile_id: str | None = None
    self.pending_unknown_descriptor: FaceDescriptor | None = None
    self._identify_started_at: float | None = None
    self._identify_active_s: float = 0.0
    self._last_scan_tick: float | None = None
    self._resume_applied = False
    self._seen_onroad = False
    self._last_known_settings: dict[str, Any] = {}
    self._suppress_watch_until: float = -1e9
    self._last_match_score: float | None = None

    # Startup one-shot: only the first scan after daemon start may run in motion.
    self._startup_scan_open = True
    self._startup_session = False

    # Latch bookkeeping
    self._resumed_from_latch = False
    self._latch_written_wall: float | None = None
    self._was_in_motion = False
    self.resumed_profile_id: str | None = self._try_resume_from_latch()

    # Gentle backoff retry bookkeeping
    self._retry_backoff = False
    self._retry_attempt_active = False
    self._next_retry_at = 0.0
    self._retry_attempt_started: float | None = None
    self._scan_attempted = False
    self._retry_count = 0

  # ------------------------------------------------------------------ helpers
  def _active_name(self) -> str | None:
    if self.active_profile_id and self.active_profile_id in self.store.profiles:
      return self.store.profiles[self.active_profile_id].name
    return None

  def _is_parked(self, v_ego: float) -> bool:
    return abs(float(v_ego)) <= self.parked_speed_ms

  @property
  def needs_camera(self) -> bool:
    """True only while actively waiting to capture the one-shot seat-entry face.

    During the gentle backoff retry the camera is released between checks and
    only needed for the short re-attempt window.
    """
    if self.session_state != STATE_IDENTIFYING:
      return False
    if self._retry_backoff:
      return self._retry_attempt_active
    if self._startup_session and self.headroom_gate is not None and not self.headroom_gate.opened:
      return False
    return True

  @property
  def retry_backoff(self) -> bool:
    return self._retry_backoff and self.session_state == STATE_IDENTIFYING

  def _reset_retry(self) -> None:
    self._retry_backoff = False
    self._retry_attempt_active = False
    self._next_retry_at = 0.0
    self._retry_attempt_started = None
    self._scan_attempted = False

  def _retry_headroom_ok(self, now: float) -> bool:
    if self.headroom_gate is None:
      return True
    try:
      return bool(self.headroom_gate.has_headroom_now(now))
    except Exception:
      return True

  def _enter_backoff(self, now: float) -> None:
    self._retry_backoff = True
    self._retry_attempt_active = False
    self._retry_attempt_started = None
    self._next_retry_at = now + RETRY_INTERVAL_S

  def status_snapshot(self) -> dict[str, Any]:
    return {
      "session_state": self.session_state,
      "active_profile_id": self.active_profile_id,
      "active_profile_name": self._active_name(),
      "seated": self.presence.seated,
      "presence_source": "gtw" if self.presence.has_gtw_signal else "fallback",
      "profiles_count": len(self.store.profiles),
      "last_match_score": round(self._last_match_score, 4) if self._last_match_score is not None else None,
      "resumed_from_latch": self._resumed_from_latch,
      "retry_backoff": self.retry_backoff,
      "retry_attempts": self._retry_count,
    }

  # ------------------------------------------------------------------ latch
  def _try_resume_from_latch(self) -> str | None:
    if self.latch is None:
      return None
    data = self.latch.read()
    if not data or not data.get("in_motion"):
      return None
    pid = data.get("active_profile_id")
    if not pid or pid not in self.store.profiles:
      self.latch.clear()
      return None
    try:
      age = float(self.wall_clock()) - float(data.get("updated_wall_s", 0.0))
    except (TypeError, ValueError):
      age = 1e9
    if age < -60.0 or age > LATCH_MAX_AGE_S:
      self.latch.clear()
      return None
    # Resume: same person is still driving after an in-motion reboot. No camera scan.
    self.session_state = STATE_IDENTIFIED
    self.active_profile_id = str(pid)
    self._resumed_from_latch = True
    self._startup_scan_open = False
    self._latch_written_wall = float(data.get("updated_wall_s", 0.0))
    self._was_in_motion = True
    # Treat the driver as already seated so the first GTW_driverPresent frame
    # (or fallback entry) is not seen as a new seat entry that restarts scanning.
    self.presence.seated = True
    self.store.active_profile_id = str(pid)
    return str(pid)

  def _update_latch(self, onroad: bool, parked: bool, seat_left: bool) -> None:
    if self.latch is None:
      return
    identified = (
      self.session_state == STATE_IDENTIFIED
      and self.active_profile_id is not None
      and self.active_profile_id in self.store.profiles
    )
    if identified and onroad and not parked and self.presence.seated:
      wall = float(self.wall_clock())
      transition = not self._was_in_motion
      due = self._latch_written_wall is None or (wall - self._latch_written_wall) >= LATCH_REFRESH_S
      if transition or due or not self.latch.exists:
        try:
          self.latch.write(self.active_profile_id, wall)
          self._latch_written_wall = wall
        except Exception:
          pass
      self._was_in_motion = True
      return
    boot_grace = self._resumed_from_latch and not self._seen_onroad
    if parked and not boot_grace and (seat_left or not onroad or not self.presence.seated):
      if self.latch.exists:
        self.latch.clear()
      self._latch_written_wall = None
    if parked:
      self._was_in_motion = False

  def on_shutdown(self, v_ego: float | None) -> None:
    """Clean shutdown (SIGTERM): refresh the latch if an identified driver is in motion."""
    if self.latch is None or v_ego is None:
      return
    if (
      self.session_state == STATE_IDENTIFIED
      and self.active_profile_id in self.store.profiles
      and not self._is_parked(v_ego)
    ):
      try:
        self.latch.write(self.active_profile_id, float(self.wall_clock()))
      except Exception:
        pass

  # ------------------------------------------------------------------ identification
  def _finish_identification(self, desc: FaceDescriptor, now: float, params: Any) -> StepResult:
    """Normal one-shot match / apply / lock for a clean face reading."""
    self._startup_scan_open = False
    self._startup_session = False
    self._retry_backoff = False
    self._retry_attempt_active = False
    current_settings = snapshot_tracked_settings(params)
    # Case A: First driver ever -> auto-baseline Driver 1
    if not self.store.profiles:
      prof = self.store.create_profile(desc, current_settings, now=now)
      self.active_profile_id = prof.id
      self.session_state = STATE_IDENTIFIED
      self._last_known_settings = dict(prof.settings)
      self._last_match_score = 1.0
      return StepResult(
        event="baseline_created",
        session_state=self.session_state,
        active_profile_id=prof.id,
        active_profile_name=prof.name,
        match_score=1.0,
      )

    # Case B: Match against existing profiles
    matched, best_score, _second = self.store.match(desc)
    self._last_match_score = best_score
    if matched is not None:
      self.active_profile_id = matched.id
      self.session_state = STATE_IDENTIFIED
      applied = apply_tracked_settings(params, matched.settings)
      # Anti-feedback-loop guard: our own apply must never trigger learning
      self._last_known_settings = snapshot_tracked_settings(params)
      self._suppress_watch_until = now + self.apply_suppress_s
      self.store.touch_seen(matched.id, descriptor=desc, now=now)
      return StepResult(
        event="profile_applied",
        session_state=self.session_state,
        active_profile_id=matched.id,
        active_profile_name=matched.name,
        applied_keys=tuple(applied),
        match_score=best_score,
      )

    # Case C: Unrecognized person -> hold descriptor, do NOT create junk profile yet
    self.pending_unknown_descriptor = desc
    self.active_profile_id = None
    self.session_state = STATE_UNRECOGNIZED
    self._last_known_settings = current_settings
    return StepResult(
      event="unrecognized_held",
      session_state=self.session_state,
      active_profile_id=None,
      active_profile_name=None,
      match_score=best_score,
    )

  def _step_retry_backoff(
    self,
    now: float,
    params: Any,
    capture_fn: Callable[[float], Any],
  ) -> StepResult | None:
    """Gentle low-priority retry while IDENTIFYING after an unusable reading.

    Camera stays released between checks. About every RETRY_INTERVAL_S, if the
    CPU has headroom, open a short attempt window (allowed while moving). A
    clean reading finishes identification and locks for the seat session.
    """
    if not self._retry_attempt_active:
      if now < self._next_retry_at:
        return None
      if not self._retry_headroom_ok(now):
        return None  # busy: keep camera released, check again next tick
      self._retry_attempt_active = True
      self._retry_attempt_started = now
      self._retry_count += 1

    reading = capture_fn(now)
    if is_usable_descriptor(reading):
      return self._finish_identification(reading, now, params)

    started = self._retry_attempt_started if self._retry_attempt_started is not None else now
    if isinstance(reading, UnusableFace) or (now - started) >= RETRY_ATTEMPT_WINDOW_S:
      # Still covered/obscured -> release camera and sleep until the next gentle retry.
      self._enter_backoff(now)
    return None

  # ------------------------------------------------------------------ step
  def step(
    self,
    now: float,
    params: Any,
    onroad: bool,
    v_ego: float,
    face_detected: bool,
    capture_fn: Callable[[float], FaceDescriptor | None],
    can_frames: list[tuple[int, bytes]] | None = None,
  ) -> StepResult:
    """Run one tick of the driver-profile state machine."""
    res = self._step(now, params, onroad, v_ego, face_detected, capture_fn, can_frames)
    self._update_latch(bool(onroad), self._is_parked(v_ego), res.event == "session_reset")
    return res

  def _step(
    self,
    now: float,
    params: Any,
    onroad: bool,
    v_ego: float,
    face_detected: bool,
    capture_fn: Callable[[float], FaceDescriptor | None],
    can_frames: list[tuple[int, bytes]] | None = None,
  ) -> StepResult:
    now = float(now)
    if can_frames:
      for addr, data in can_frames:
        self.presence.update_can_frame(addr, data, now)

    presence = self.presence.step(now=now, onroad=onroad, v_ego=v_ego, face_detected=face_detected)

    if onroad:
      self._seen_onroad = True

    # 1. Seat exit -> reset session lock cleanly for next driver
    #    A latched resume ignores offroad until the car has reported onroad once,
    #    so a brief offroad reading during boot cannot drop the resumed driver.
    if presence.seat_left and self._resumed_from_latch and not self._seen_onroad and not onroad:
      return StepResult(
        event="idle",
        session_state=self.session_state,
        active_profile_id=self.active_profile_id,
        active_profile_name=self._active_name(),
      )
    if presence.seat_left:
      self.session_state = STATE_EMPTY
      self.active_profile_id = None
      self.pending_unknown_descriptor = None
      self._identify_started_at = None
      self._last_match_score = None
      self._resumed_from_latch = False
      self._startup_session = False
      self._startup_scan_open = False
      self._reset_retry()
      self._last_known_settings = snapshot_tracked_settings(params)
      return StepResult(
        event="session_reset",
        session_state=self.session_state,
        active_profile_id=None,
        active_profile_name=None,
      )

    # 1b. Resumed from in-motion latch: apply nothing new until settings change;
    #     just finish restoring the latched driver's settings once, no camera.
    if self._resumed_from_latch and not self._resume_applied and self.session_state == STATE_IDENTIFIED and onroad:
      self._resume_applied = True
      prof = self.store.profiles.get(self.active_profile_id or "")
      applied: list[str] = []
      if prof is not None:
        applied = apply_tracked_settings(params, prof.settings)
        self._suppress_watch_until = now + self.apply_suppress_s
      self._last_known_settings = snapshot_tracked_settings(params)
      return StepResult(
        event="resumed_after_reboot",
        session_state=self.session_state,
        active_profile_id=self.active_profile_id,
        active_profile_name=self._active_name(),
        applied_keys=tuple(applied),
      )

    # 2. Seat entry -> begin one-shot identification
    if presence.seat_entered:
      self.session_state = STATE_IDENTIFYING
      self.active_profile_id = None
      self.pending_unknown_descriptor = None
      self._identify_started_at = now
      self._identify_active_s = 0.0
      self._last_scan_tick = None
      self._last_match_score = None
      self._startup_session = self._startup_scan_open
      self._reset_retry()
      self._last_known_settings = snapshot_tracked_settings(params)

    parked = self._is_parked(v_ego)

    # 3. One-shot identification. Parked normally; the single startup scan may also
    #    run while already moving (cold boot while rolling), after CPU headroom opens.
    if self.session_state == STATE_IDENTIFYING and self._retry_backoff:
      res = self._step_retry_backoff(now, params, capture_fn)
      if res is not None:
        return res
    else:
      scan_allowed = parked or (self._startup_session and self._startup_scan_open)
      if self.session_state == STATE_IDENTIFYING and not scan_allowed and not parked and self._scan_attempted:
        # The seat-entry scan started while parked but the car pulled away before a
        # clean reading arrived (e.g. face covered) -> keep gently retrying in motion.
        self._enter_backoff(now)
      if self.session_state == STATE_IDENTIFYING and scan_allowed and not self._retry_backoff:
        gate_open = True
        if self._startup_session and self.headroom_gate is not None:
          gate_open = self.headroom_gate.ready(now)
        if gate_open:
          if self._last_scan_tick is not None:
            self._identify_active_s += max(0.0, min(5.0, now - self._last_scan_tick))
          self._last_scan_tick = now
          timeout = self.startup_identify_timeout_s if self._startup_session else self.identify_timeout_s
          timed_out = self._identify_active_s > timeout
          if not timed_out:
            reading = capture_fn(now)
            self._scan_attempted = True
            if isinstance(reading, UnusableFace):
              # Sunglasses + mask/scarf: unusable reading -> gentle backoff, no lock.
              self._enter_backoff(now)
              return StepResult(
                event="face_occluded_retry",
                session_state=self.session_state,
                active_profile_id=None,
                active_profile_name=None,
              )
            if is_usable_descriptor(reading):
              return self._finish_identification(reading, now, params)
          else:
            # No clean reading within the initial window: do not give up or lock;
            # keep gently retrying at low priority for the rest of the seat session.
            self._enter_backoff(now)
            return StepResult(
              event="identify_deferred_retry",
              session_state=self.session_state,
              active_profile_id=None,
              active_profile_name=None,
            )

    # 4. Settings-change watcher (skipped during anti-feedback suppress window)
    if presence.seated and now >= self._suppress_watch_until:
      current_settings = snapshot_tracked_settings(params)
      if not self._last_known_settings:
        self._last_known_settings = current_settings
      else:
        changed = settings_diff(self._last_known_settings, current_settings)
        if changed:
          self._last_known_settings = current_settings

          # 4a. Active identified driver -> update their profile directly (zero camera re-checks!)
          if self.session_state == STATE_IDENTIFIED and self.active_profile_id:
            prof = self.store.update_profile_settings(
              self.active_profile_id,
              current_settings,
              descriptor=None,
              now=now,
            )
            if prof is not None:
              ev = "profile_updated_in_motion" if not parked else "profile_updated"
              return StepResult(
                event=ev,
                session_state=self.session_state,
                active_profile_id=prof.id,
                active_profile_name=prof.name,
              )

          # 4b. Unrecognized seated person changed a setting -> auto-create Driver N!
          if self.session_state == STATE_UNRECOGNIZED:
            desc = self.pending_unknown_descriptor
            if desc is None and parked and not self._retry_backoff:
              desc = capture_fn(now)
            if is_usable_descriptor(desc):
              prof = self.store.create_profile(desc, current_settings, now=now)
              self.active_profile_id = prof.id
              self.pending_unknown_descriptor = None
              self.session_state = STATE_IDENTIFIED
              return StepResult(
                event="new_profile_created",
                session_state=self.session_state,
                active_profile_id=prof.id,
                active_profile_name=prof.name,
              )

          # 4c. Setting changed immediately on seat entry while still IDENTIFYING (parked only)
          if self.session_state == STATE_IDENTIFYING and parked and not self._retry_backoff:
            desc = capture_fn(now)
            if is_usable_descriptor(desc):
              matched, best_score, _second = self.store.match(desc)
              self._last_match_score = best_score
              if matched is not None:
                prof = self.store.update_profile_settings(
                  matched.id,
                  current_settings,
                  descriptor=desc,
                  now=now,
                )
                if prof is not None:
                  self.active_profile_id = prof.id
                  self.session_state = STATE_IDENTIFIED
                  self._startup_scan_open = False
                  return StepResult(
                    event="profile_updated",
                    session_state=self.session_state,
                    active_profile_id=prof.id,
                    active_profile_name=prof.name,
                    match_score=best_score,
                  )
              else:
                prof = self.store.create_profile(desc, current_settings, now=now)
                self.active_profile_id = prof.id
                self.session_state = STATE_IDENTIFIED
                self._startup_scan_open = False
                return StepResult(
                  event="new_profile_created",
                  session_state=self.session_state,
                  active_profile_id=prof.id,
                  active_profile_name=prof.name,
                  match_score=best_score,
                )

    return StepResult(
      event="idle",
      session_state=self.session_state,
      active_profile_id=self.active_profile_id,
      active_profile_name=self._active_name(),
      match_score=self._last_match_score,
    )
