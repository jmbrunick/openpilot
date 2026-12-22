"""Session state machine for automatic zero-setup driver profiles.

Rules:
1. Identify ONCE per seat session while parked (v_ego <= 0.5 m/s):
   - No profiles yet -> auto-create Driver 1 with face descriptor + baseline settings.
   - Matches existing profile -> apply that driver's settings (with anti-feedback guard)
     and lock session to that driver.
   - Unrecognized face -> hold face descriptor in memory (no throwaway profile yet)
     and lock session as UNRECOGNIZED so camera does not keep running.
2. Never re-run face recognition once identified/locked or while in motion (v_ego > 0.5 m/s).
3. Settings change watcher (only safe allowlisted params, ignoring our own applies):
   - If session is IDENTIFIED -> save changed settings directly to active driver's profile
     with zero camera re-checks.
   - If session is UNRECOGNIZED -> auto-create Driver N using the seat-entry face
     descriptor + changed settings (leaving Driver 1 untouched) and lock to Driver N.
   - If an unrecognized guest never changes any setting -> no junk profile is created.
4. Seat exit (GTW_driverPresent False for debounce, or offroad) resets the session lock
   so the next driver who sits down is checked fresh.
"""
from __future__ import annotations

from dataclasses import dataclass
from typing import Any, Callable

from openpilot.selfdrive.ev.driver_profiles.face_features import FaceDescriptor
from openpilot.selfdrive.ev.driver_profiles.params_allowlist import (
  apply_tracked_settings,
  settings_diff,
  snapshot_tracked_settings,
)
from openpilot.selfdrive.ev.driver_profiles.presence import (
  PARKED_SPEED_MS,
  DriverPresenceTracker,
)
from openpilot.selfdrive.ev.driver_profiles.store import DriverProfileStore

IDENTIFY_TIMEOUT_S = 20.0
APPLY_SUPPRESS_S = 2.5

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


class DriverProfileController:
  """Pure state machine coordinating presence, face matching, and settings sync."""

  def __init__(
    self,
    store: DriverProfileStore,
    presence: DriverPresenceTracker | None = None,
    parked_speed_ms: float = PARKED_SPEED_MS,
    identify_timeout_s: float = IDENTIFY_TIMEOUT_S,
    apply_suppress_s: float = APPLY_SUPPRESS_S,
  ) -> None:
    self.store = store
    self.presence = presence or DriverPresenceTracker(parked_speed_ms=parked_speed_ms)
    self.parked_speed_ms = float(parked_speed_ms)
    self.identify_timeout_s = float(identify_timeout_s)
    self.apply_suppress_s = float(apply_suppress_s)

    self.session_state: str = STATE_EMPTY
    self.active_profile_id: str | None = None
    self.pending_unknown_descriptor: FaceDescriptor | None = None
    self._identify_started_at: float | None = None
    self._last_known_settings: dict[str, Any] = {}
    self._suppress_watch_until: float = -1e9
    self._last_match_score: float | None = None

  def _active_name(self) -> str | None:
    if self.active_profile_id and self.active_profile_id in self.store.profiles:
      return self.store.profiles[self.active_profile_id].name
    return None

  def _is_parked(self, v_ego: float) -> bool:
    return abs(float(v_ego)) <= self.parked_speed_ms

  @property
  def needs_camera(self) -> bool:
    """True only while actively waiting to capture the one-shot seat-entry face."""
    return self.session_state == STATE_IDENTIFYING

  def status_snapshot(self) -> dict[str, Any]:
    return {
      "session_state": self.session_state,
      "active_profile_id": self.active_profile_id,
      "active_profile_name": self._active_name(),
      "seated": self.presence.seated,
      "presence_source": "gtw" if self.presence.has_gtw_signal else "fallback",
      "profiles_count": len(self.store.profiles),
      "last_match_score": round(self._last_match_score, 4) if self._last_match_score is not None else None,
    }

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
    now = float(now)
    if can_frames:
      for addr, data in can_frames:
        self.presence.update_can_frame(addr, data, now)

    pres = self.presence.step(now=now, onroad=onroad, v_ego=v_ego, face_detected=face_detected)

    # 1. Seat exit -> reset session lock cleanly for next driver
    if pres.seat_left:
      self.session_state = STATE_EMPTY
      self.active_profile_id = None
      self.pending_unknown_descriptor = None
      self._identify_started_at = None
      self._last_match_score = None
      self._last_known_settings = snapshot_tracked_settings(params)
      return StepResult(
        event="session_reset",
        session_state=self.session_state,
        active_profile_id=None,
        active_profile_name=None,
      )

    # 2. Seat entry -> begin one-shot identification while parked
    if pres.seat_entered:
      self.session_state = STATE_IDENTIFYING
      self.active_profile_id = None
      self.pending_unknown_descriptor = None
      self._identify_started_at = now
      self._last_match_score = None
      self._last_known_settings = snapshot_tracked_settings(params)

    parked = self._is_parked(v_ego)

    # 3. One-shot identification while parked (NEVER runs in motion!)
    if self.session_state == STATE_IDENTIFYING and parked:
      timed_out = (
        self._identify_started_at is not None
        and (now - self._identify_started_at) > self.identify_timeout_s
      )
      if not timed_out:
        desc = capture_fn(now)
        if desc is not None:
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

    # 4. Settings-change watcher (skipped during anti-feedback suppress window)
    if pres.seated and now >= self._suppress_watch_until:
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
            if desc is None and parked:
              desc = capture_fn(now)
            if desc is not None:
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
          if self.session_state == STATE_IDENTIFYING and parked:
            desc = capture_fn(now)
            if desc is not None:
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
