#!/usr/bin/env python3
"""Lightweight EV daemon for automatic zero-setup driver profiles.

Subscribes to carState, driverStateV2, and can (for GTW_driverPresent).
Lazily connects to the cabin camera (VISION_STREAM_CABIN) ONLY during the
one-shot seat-entry identification (or the single startup scan after a cold boot
while already rolling, once the CPU-headroom gate opens) and during the short
gentle re-attempt windows while a covered face (sunglasses + mask/scarf) is
being re-checked, then releases it so
CPU usage while driving is essentially zero. Runs at the lowest OS priority.
"""
from __future__ import annotations

import signal
import time
from typing import Any

from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.ev.driver_profiles.controller import DriverProfileController
from openpilot.selfdrive.ev.driver_profiles.cpu_gate import CpuHeadroomGate, set_low_priority
from openpilot.selfdrive.ev.driver_profiles.face_features import (
  extract_face_reading,
  extract_y_plane_from_nv12,
  face_bbox_from_driver_state,
)
from openpilot.selfdrive.ev.driver_profiles.store import (
  DriverProfileStore,
  atomic_write_json,
  status_path,
)

LOOP_DT_S = 0.5  # 2 Hz outer loop; settings checked at ~1 Hz
SETTINGS_CHECK_INTERVAL_S = 1.0
RECV_TIMEOUT_MS = 100


class CabinFrameGrabber:
  """Lazy VisionIpcClient for VISION_STREAM_CABIN; only connected while parked & identifying."""

  def __init__(self) -> None:
    self._client: Any = None
    self._next_connect = 0.0

  def close(self) -> None:
    self._client = None

  def _ensure(self, now: float) -> bool:
    if self._client is not None:
      try:
        if self._client.is_connected():
          return True
      except Exception:
        pass
      self._client = None
    if now < self._next_connect:
      return False
    self._next_connect = now + 1.0
    try:
      from msgq.visionipc import VisionIpcClient
      from openpilot.cereal.visionipc import VisionStreamType
      client = VisionIpcClient("camerad", VisionStreamType.VISION_STREAM_CABIN, True)
      if client.connect(False) is not True:
        return False
      self._client = client
      return True
    except Exception:
      return False

  def grab_descriptor(self, driver_state_msg: Any, now: float) -> Any:
    """Grab one cabin Y-plane frame and extract a central-face reading if face is clear.

    Returns a FaceDescriptor, an UnusableFace when both the eyes and the
    nose/mouth are covered (sunglasses + mask/scarf), or None otherwise.
    """
    if driver_state_msg is None:
      return None
    try:
      is_rhd = float(driver_state_msg.wheelOnRightProb) > 0.5
      driver_data = driver_state_msg.rightDriverData if is_rhd else driver_state_msg.leftDriverData
    except Exception:
      return None
    if not self._ensure(now):
      return None
    try:
      buf = self._client.recv(timeout_ms=RECV_TIMEOUT_MS)
    except Exception:
      self._client = None
      return None
    if buf is None:
      return None
    gray = extract_y_plane_from_nv12(buf)
    if gray is None:
      return None
    h, w = gray.shape[:2]
    bbox = face_bbox_from_driver_state(driver_data, frame_width=w, frame_height=h)
    if bbox is None:
      return None
    try:
      sg_prob = float(driver_data.sunglassesProb)
    except Exception:
      sg_prob = 0.0
    return extract_face_reading(gray, bbox, sunglasses_prob=sg_prob, now=now)


def _write_status(controller: DriverProfileController) -> None:
  try:
    atomic_write_json(status_path(controller.store.base_dir), controller.status_snapshot(), mode=0o600)
  except Exception:
    pass


def main() -> None:
  import openpilot.cereal.messaging as messaging

  stop = False

  def _handle_sig(*_args: Any) -> None:
    nonlocal stop
    stop = True

  signal.signal(signal.SIGTERM, _handle_sig)
  signal.signal(signal.SIGINT, _handle_sig)

  prio = set_low_priority()

  params = Params()
  store = DriverProfileStore()
  controller = DriverProfileController(store=store, headroom_gate=CpuHeadroomGate())
  grabber = CabinFrameGrabber()

  sm = messaging.SubMaster(["carState", "driverStateV2"])
  can_sock = messaging.sub_sock("can", conflate=False)

  last_status_key: tuple[Any, ...] | None = None
  last_step_t = 0.0

  cloudlog.info(f"driver_profilesd: started (low_priority={prio}, resumed={controller.resumed_profile_id})")
  last_v_ego: float | None = None
  try:
    while not stop:
      now = time.monotonic()
      if not params.get_bool("EVDriverProfilesEnabled"):
        grabber.close()
        time.sleep(1.0)
        continue

      sm.update(0)

      # Drain raw CAN frames for GTW_status (0x348)
      can_frames: list[tuple[int, bytes]] = []
      try:
        for msg in messaging.drain_sock(can_sock):
          for cf in msg.can:
            if cf.address == 0x348:
              can_frames.append((int(cf.address), bytes(cf.dat)))
      except Exception:
        pass

      v_ego = 0.0
      if sm.updated["carState"] or sm.alive["carState"]:
        try:
          v_ego = float(sm["carState"].vEgo)
          last_v_ego = v_ego
        except Exception:
          v_ego = 0.0

      ds_msg = sm["driverStateV2"] if sm.alive["driverStateV2"] else None
      face_detected = False
      if ds_msg is not None:
        try:
          is_rhd = float(ds_msg.wheelOnRightProb) > 0.5
          ddata = ds_msg.rightDriverData if is_rhd else ds_msg.leftDriverData
          face_detected = float(ddata.faceProb) >= 0.70
        except Exception:
          face_detected = False

      onroad = not params.get_bool("IsOffroad")

      # Rate-limit settings & state-machine step to ~1 Hz unless CAN seat event or identifying
      if can_frames or controller.needs_camera or (now - last_step_t) >= SETTINGS_CHECK_INTERVAL_S:
        last_step_t = now
        res = controller.step(
          now=now,
          params=params,
          onroad=onroad,
          v_ego=v_ego,
          face_detected=face_detected,
          capture_fn=lambda t: grabber.grab_descriptor(ds_msg, t),
          can_frames=can_frames,
        )
        if not controller.needs_camera:
          grabber.close()

        status_key = (res.session_state, res.active_profile_id, len(store.profiles))
        if res.event != "idle" or status_key != last_status_key:
          last_status_key = status_key
          _write_status(controller)
          if res.event != "idle":
            cloudlog.info(
              f"driver_profilesd: event={res.event} state={res.session_state} "
              f"profile={res.active_profile_id} applied={len(res.applied_keys)}"
            )

      time.sleep(LOOP_DT_S)
  finally:
    grabber.close()
    # Keep the in-motion latch fresh across a clean restart while driving.
    controller.on_shutdown(last_v_ego)


if __name__ == "__main__":
  main()
