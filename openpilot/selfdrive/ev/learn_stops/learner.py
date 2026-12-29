"""Slowing-window stop-sign and stoplight learner (ev-learn-stops).

Design:
  1. While slowing through ~10 to 5 mph with no mapped stop or signal covering
     the approach, capture 4-6 frames and check for BOTH stop signs and
     stoplights. Stop signs are checked ONLY in this window.
  2. At a full stop (< 2 mph) with no light confirmed yet, run a fallback check
     for STOPLIGHTS ONLY (stoplightd-style stopped detector).
  3. Exclusions: lead car within 60 m, parking lots / driveways, reverse, or
     poor GPS (> 12 m accuracy). Blinker ON is NOT excluded; the heading from
     before the turn is used.
  4. Confirmation: detector score >= 0.7, frames clustered within 10 m;
     stop signs need 3 of 4 frames, red/green lights need 2 consecutive frames,
     yellow lights need 3 consecutive frames.
  5. Persistence: first pass saved as 'pending' in map_user.sqlite (record-only
     by default); promoted to 'active' after a second agreeing drive or user
     approval. Duplicates merge within 25 m and 40 deg.
"""
from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass

from openpilot.common.constants import CV
from openpilot.selfdrive.ev.learn_stops.geometry import (
  MAX_CLUSTER_SPREAD_M,
  ProjectedObs,
  derive_signal_stop_line,
  project_observed_position,
  weighted_median_position,
)
from openpilot.selfdrive.ev.map_bundle import KIND_SIGNAL, KIND_STOP
from openpilot.selfdrive.ev.map_personal import LearnedControlRow, PersonalMapStore

PARAM_ENABLED = "EVLearnStopsEnabled"

PRE_TURN_SPEED_MS = 12.0 * CV.MPH_TO_MS
SLOW_WINDOW_HI_MS = 10.0 * CV.MPH_TO_MS
SLOW_WINDOW_LO_MS = 5.0 * CV.MPH_TO_MS
FULL_STOP_MS = 2.0 * CV.MPH_TO_MS
RESET_SPEED_MS = 14.0 * CV.MPH_TO_MS

MAX_SLOW_FRAMES = 6
MAX_STOP_FRAMES = 6
MIN_SCORE = 0.70
STOP_SIGN_MIN_HITS = 3
LIGHT_RG_CONSEC = 2
LIGHT_YELLOW_CONSEC = 3

LEAD_EXCLUDE_M = 60.0
GPS_ACC_MAX_M = 12.0
PARKING_HIGHWAYS = frozenset({"service", "parking_aisle", "driveway", "parking"})

PHASE_SLOWING = "slowing"
PHASE_STOPPED = "stopped"


@dataclass(frozen=True)
class ApproachTick:
  t: float
  lat: float
  lon: float
  heading: float
  speed_ms: float
  gps_ok: bool = True
  gps_acc_m: float = 3.0
  lead_present: bool = False
  lead_dist_m: float = 999.0
  in_reverse: bool = False
  highway: str = ""
  blinker_on: bool = False
  mapped_control_ahead: bool = False
  road_name: str = ""


@dataclass(frozen=True)
class FrameDetection:
  kind: int            # KIND_STOP or KIND_SIGNAL
  score: float
  forward_m: float
  lateral_m: float
  color: str = ""      # "", "red", "green", "yellow"
  thumb_path: str = ""


def is_ignored_yellow(d: FrameDetection) -> bool:
  return d.color.lower() == "flashing_yellow"


class SlowStopLearner:
  """State machine that learns missing stop signs & stoplights during unmapped approaches."""

  def __init__(
    self,
    store: PersonalMapStore,
    drive_id: str,
    *,
    enabled: bool = True,
    record_only: bool = True,
  ) -> None:
    self.store = store
    self.drive_id = drive_id
    self.enabled = enabled
    self.record_only = record_only

    self._pre_turn_heading: float | None = None
    self._approach_heading: float | None = None
    self._approach_road: str = ""
    self._slow_frames = 0
    self._stop_frames = 0
    self._stop_obs: list[ProjectedObs] = []
    self._sig_obs: list[ProjectedObs] = []
    self._sig_consec_color: str = ""
    self._sig_consec_count: int = 0
    self._confirmed_stop = False
    self._confirmed_signal = False
    self._prev_speed: float | None = None

  def _reset_approach(self) -> None:
    self._approach_heading = None
    self._approach_road = ""
    self._slow_frames = 0
    self._stop_frames = 0
    self._stop_obs.clear()
    self._sig_obs.clear()
    self._sig_consec_color = ""
    self._sig_consec_count = 0
    self._confirmed_stop = False
    self._confirmed_signal = False

  @staticmethod
  def exclusion_reason(tick: ApproachTick) -> str | None:
    if tick.in_reverse:
      return "reverse"
    if not tick.gps_ok or not math.isfinite(tick.gps_acc_m) or tick.gps_acc_m > GPS_ACC_MAX_M:
      return "poor_gps"
    if tick.lead_present and tick.lead_dist_m < LEAD_EXCLUDE_M:
      return "lead_near"
    if tick.highway.lower() in PARKING_HIGHWAYS:
      return "parking_or_driveway"
    if tick.mapped_control_ahead:
      return "already_mapped"
    return None

  def _record_signal_frame(self, obs: ProjectedObs | None) -> bool:
    if obs is None:
      self._sig_consec_color = ""
      self._sig_consec_count = 0
      return False
    color = obs.color.lower()
    if color == self._sig_consec_color and color in ("red", "green", "yellow"):
      self._sig_consec_count += 1
    else:
      self._sig_consec_color = color
      self._sig_consec_count = 1
    self._sig_obs.append(obs)
    needed = LIGHT_YELLOW_CONSEC if color == "yellow" else LIGHT_RG_CONSEC
    return self._sig_consec_count >= needed

  def _commit_stop(self, now: float) -> LearnedControlRow | None:
    res = weighted_median_position(
      self._stop_obs,
      min_consistent=STOP_SIGN_MIN_HITS,
      max_spread_m=MAX_CLUSTER_SPREAD_M,
    )
    if res is None:
      return None
    obs_lat, obs_lon, _spread, best_score, best_thumb = res
    heading = self._approach_heading if self._approach_heading is not None else 0.0
    self._confirmed_stop = True
    return self.store.upsert_learned_control(
      kind=KIND_STOP,
      lat=obs_lat,
      lon=obs_lon,
      heading=heading,
      drive=self.drive_id,
      status="pending",
      road_name=self._approach_road,
      thumb_path=best_thumb,
      score=best_score,
      now=now,
      auto_promote_passes=999999 if self.record_only else 2,
    )

  def _commit_signal(self, now: float) -> LearnedControlRow | None:
    color = self._sig_consec_color
    min_n = LIGHT_YELLOW_CONSEC if color == "yellow" else LIGHT_RG_CONSEC
    color_obs = [o for o in self._sig_obs if o.color.lower() == color]
    res = weighted_median_position(
      color_obs,
      min_consistent=min_n,
      max_spread_m=MAX_CLUSTER_SPREAD_M,
    )
    if res is None:
      return None
    sig_lat, sig_lon, _spread, best_score, best_thumb = res
    heading = self._approach_heading if self._approach_heading is not None else 0.0
    sl_lat, sl_lon = derive_signal_stop_line(sig_lat, sig_lon, heading)
    self._confirmed_signal = True
    return self.store.upsert_learned_control(
      kind=KIND_SIGNAL,
      lat=sig_lat,
      lon=sig_lon,
      heading=heading,
      stop_line_lat=sl_lat,
      stop_line_lon=sl_lon,
      drive=self.drive_id,
      status="pending",
      road_name=self._approach_road,
      thumb_path=best_thumb,
      score=best_score,
      now=now,
      auto_promote_passes=999999 if self.record_only else 2,
    )

  def step(
    self,
    tick: ApproachTick,
    frame_checker: Callable[[str], list[FrameDetection]],
  ) -> list[LearnedControlRow]:
    """Process one tick; returns any newly recorded/updated LearnedControlRow(s)."""
    if not self.enabled:
      return []

    # Track pre-turn heading while cruising above 12 mph and not turning with blinker
    if tick.gps_ok and tick.speed_ms >= PRE_TURN_SPEED_MS and not tick.blinker_on:
      self._pre_turn_heading = float(tick.heading % 360.0)

    if tick.speed_ms >= RESET_SPEED_MS:
      self._reset_approach()
      self._prev_speed = tick.speed_ms
      return []

    reason = self.exclusion_reason(tick)
    if reason is not None:
      if reason in ("reverse", "already_mapped"):
        self._reset_approach()
      self._prev_speed = tick.speed_ms
      return []

    slowing = self._prev_speed is None or tick.speed_ms <= self._prev_speed + 0.5
    self._prev_speed = tick.speed_ms

    # Lock pre-turn heading as soon as we enter the slowing window
    if self._approach_heading is None:
      self._approach_heading = (
        self._pre_turn_heading if self._pre_turn_heading is not None else float(tick.heading % 360.0)
      )
      self._approach_road = tick.road_name

    saved: list[LearnedControlRow] = []

    # Phase 1: Slowing window (10 -> 5 mph): check BOTH stop signs and stoplights.
    # Stop signs are checked ONLY in this window.
    if SLOW_WINDOW_LO_MS <= tick.speed_ms <= SLOW_WINDOW_HI_MS and slowing and self._slow_frames < MAX_SLOW_FRAMES:
      self._slow_frames += 1
      dets = frame_checker(PHASE_SLOWING)
      sig_this_frame: ProjectedObs | None = None
      dets = [d for d in dets if not is_ignored_yellow(d)]
      for d in dets:
        if d.score < MIN_SCORE or d.forward_m <= 0.5:
          continue
        olat, olon = project_observed_position(tick.lat, tick.lon, tick.heading, d.forward_m, d.lateral_m)
        pobs = ProjectedObs(olat, olon, d.forward_m, d.score, d.color, d.thumb_path)
        if d.kind == KIND_STOP and not self._confirmed_stop:
          self._stop_obs.append(pobs)
        elif d.kind == KIND_SIGNAL and not self._confirmed_signal:
          if sig_this_frame is None or pobs.score > sig_this_frame.score:
            sig_this_frame = pobs

      if not self._confirmed_stop and len(self._stop_obs) >= STOP_SIGN_MIN_HITS:
        row = self._commit_stop(tick.t)
        if row is not None:
          saved.append(row)

      if not self._confirmed_signal and self._record_signal_frame(sig_this_frame):
        row = self._commit_signal(tick.t)
        if row is not None:
          saved.append(row)

    # Phase 2: Full stop fallback (< 2 mph): STOPLIGHTS ONLY (never stop signs).
    elif tick.speed_ms < FULL_STOP_MS and not self._confirmed_signal and self._stop_frames < MAX_STOP_FRAMES:
      self._stop_frames += 1
      dets = frame_checker(PHASE_STOPPED)
      sig_this_frame = None
      dets = [d for d in dets if not is_ignored_yellow(d)]
      for d in dets:
        # Enforce stoplights-only at full stop even if caller passes a stop sign
        if d.kind != KIND_SIGNAL or d.score < MIN_SCORE or d.forward_m <= 0.5:
          continue
        olat, olon = project_observed_position(tick.lat, tick.lon, tick.heading, d.forward_m, d.lateral_m)
        pobs = ProjectedObs(olat, olon, d.forward_m, d.score, d.color, d.thumb_path)
        if sig_this_frame is None or pobs.score > sig_this_frame.score:
          sig_this_frame = pobs

      if self._record_signal_frame(sig_this_frame):
        row = self._commit_signal(tick.t)
        if row is not None:
          saved.append(row)

    return saved
