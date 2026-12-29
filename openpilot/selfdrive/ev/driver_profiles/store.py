"""Fork-switch-safe private persistence for auto driver profiles.

Stores profiles and rolling face descriptors under /data/media/0/ev/driver_profiles/
with atomic 0600 file writes (0700 directory) so profiles survive fork switches
and stay private on the device.
"""
from __future__ import annotations

import json
import os
import tempfile
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from openpilot.selfdrive.ev.driver_profiles.face_features import (
  FaceDescriptor,
  compare_descriptors,
)
from openpilot.selfdrive.ev.driver_profiles.params_allowlist import (
  filter_allowed_settings,
)
from openpilot.selfdrive.ev.settings_backup.backup import ev_data_dir

STORE_VERSION = 1
MAX_EXEMPLARS = 8
DEFAULT_MATCH_THRESHOLD = 0.72
DEFAULT_MIN_MARGIN = 0.04


def profiles_dir() -> Path:
  env = os.environ.get("EV_DRIVER_PROFILES_DIR")
  if env:
    return Path(env)
  return Path(ev_data_dir()) / "driver_profiles"


def profiles_path(base_dir: Path | None = None) -> Path:
  return (base_dir or profiles_dir()) / "profiles.json"


def status_path(base_dir: Path | None = None) -> Path:
  return (base_dir or profiles_dir()) / "status.json"


def latch_path(base_dir: Path | None = None) -> Path:
  return (base_dir or profiles_dir()) / "session_latch.json"


def atomic_write_json(path: Path, payload: dict[str, Any], mode: int = 0o600) -> None:
  """Write JSON atomically with restricted permissions (0600) and fsync."""
  path.parent.mkdir(parents=True, exist_ok=True)
  try:
    os.chmod(path.parent, 0o700)
  except OSError:
    pass
  data = json.dumps(payload, indent=2, sort_keys=True).encode("utf-8")
  fd, tmp_name = tempfile.mkstemp(prefix=f".{path.name}.", suffix=".tmp", dir=str(path.parent))
  try:
    os.chmod(tmp_name, mode)
    with os.fdopen(fd, "wb") as f:
      f.write(data)
      f.flush()
      os.fsync(f.fileno())
    os.replace(tmp_name, path)
    os.chmod(path, mode)
  except Exception:
    try:
      os.unlink(tmp_name)
    except OSError:
      pass
    raise


@dataclass
class DriverProfile:
  id: str
  name: str
  created_at: float
  updated_at: float
  last_seen_at: float
  settings: dict[str, Any] = field(default_factory=dict)
  exemplars: list[FaceDescriptor] = field(default_factory=list)
  # Release Mode: run the live ev-release feature set for this driver (alpha-only features off/hidden).
  release_mode: bool = False

  def add_exemplar(self, desc: FaceDescriptor, max_exemplars: int = MAX_EXEMPLARS) -> None:
    """Append a descriptor, preserving diversity (clear + occluded) within rolling cap."""
    self.exemplars.append(desc)
    if len(self.exemplars) <= max_exemplars:
      return
    # Evict the oldest exemplar while trying to keep at least one clear and one occluded
    clear_idxs = [i for i, e in enumerate(self.exemplars[:-1]) if e.eye_occlusion < 0.35]
    occ_idxs = [i for i, e in enumerate(self.exemplars[:-1]) if e.eye_occlusion >= 0.35]
    if len(clear_idxs) > 1 and (len(occ_idxs) <= 1 or clear_idxs[0] < occ_idxs[0]):
      evict_idx = clear_idxs[0]
    elif len(occ_idxs) > 1:
      evict_idx = occ_idxs[0]
    else:
      evict_idx = 0
    self.exemplars.pop(evict_idx)

  def score_against(self, desc: FaceDescriptor) -> float:
    """Similarity score against this profile's rolling exemplars (top-2 blend)."""
    if not self.exemplars:
      return -1.0
    scores = sorted((compare_descriptors(desc, ex) for ex in self.exemplars), reverse=True)
    if len(scores) == 1:
      return scores[0]
    return float(0.65 * scores[0] + 0.35 * scores[1])

  def to_dict(self) -> dict[str, Any]:
    return {
      "id": self.id,
      "name": self.name,
      "created_at": round(float(self.created_at), 3),
      "updated_at": round(float(self.updated_at), 3),
      "last_seen_at": round(float(self.last_seen_at), 3),
      "settings": filter_allowed_settings(self.settings),
      "exemplars": [ex.to_dict() for ex in self.exemplars],
      "release_mode": bool(self.release_mode),
    }

  def public_summary(self) -> dict[str, Any]:
    """Metadata-only view for optional UI/nap_dash (omits raw feature vectors)."""
    return {
      "id": self.id,
      "name": self.name,
      "created_at": round(float(self.created_at), 3),
      "updated_at": round(float(self.updated_at), 3),
      "last_seen_at": round(float(self.last_seen_at), 3),
      "settings_count": len(self.settings),
      "exemplars_count": len(self.exemplars),
      "settings": filter_allowed_settings(self.settings),
      "release_mode": bool(self.release_mode),
    }

  @classmethod
  def from_dict(cls, data: dict[str, Any]) -> DriverProfile:
    return cls(
      id=str(data["id"]),
      name=str(data.get("name") or data["id"]),
      created_at=float(data.get("created_at", 0.0)),
      updated_at=float(data.get("updated_at", 0.0)),
      last_seen_at=float(data.get("last_seen_at", 0.0)),
      settings=filter_allowed_settings(dict(data.get("settings") or {})),
      exemplars=[FaceDescriptor.from_dict(e) for e in (data.get("exemplars") or [])],
      release_mode=bool(data.get("release_mode", False)),
    )


class DriverProfileStore:
  """Manages auto-learned driver profiles on disk with 0600 atomic writes."""

  def __init__(
    self,
    base_dir: Path | None = None,
    match_threshold: float = DEFAULT_MATCH_THRESHOLD,
    min_margin: float = DEFAULT_MIN_MARGIN,
    max_exemplars: int = MAX_EXEMPLARS,
  ) -> None:
    self.base_dir = Path(base_dir) if base_dir is not None else profiles_dir()
    self.match_threshold = float(match_threshold)
    self.min_margin = float(min_margin)
    self.max_exemplars = int(max_exemplars)
    self.next_driver_num = 1
    self.active_profile_id: str | None = None
    self.profiles: dict[str, DriverProfile] = {}
    self.load()

  @property
  def file_path(self) -> Path:
    return profiles_path(self.base_dir)

  def load(self) -> None:
    self.profiles.clear()
    self.next_driver_num = 1
    self.active_profile_id = None
    if not self.file_path.exists():
      return
    try:
      raw = json.loads(self.file_path.read_text(encoding="utf-8"))
    except Exception:
      return
    if not isinstance(raw, dict):
      return
    self.next_driver_num = max(1, int(raw.get("next_driver_num", 1)))
    act = raw.get("active_profile_id")
    self.active_profile_id = str(act) if act else None
    for item in raw.get("profiles") or []:
      try:
        prof = DriverProfile.from_dict(item)
        self.profiles[prof.id] = prof
      except Exception:
        continue
    if self.active_profile_id not in self.profiles:
      self.active_profile_id = None

  def save(self) -> None:
    payload = {
      "version": STORE_VERSION,
      "next_driver_num": self.next_driver_num,
      "active_profile_id": self.active_profile_id,
      "profiles": [p.to_dict() for p in self.profiles.values()],
    }
    atomic_write_json(self.file_path, payload, mode=0o600)

  def create_profile(
    self,
    descriptor: FaceDescriptor,
    settings: dict[str, Any],
    now: float | None = None,
    name: str | None = None,
  ) -> DriverProfile:
    ts = float(now if now is not None else time.time())  # noqa: TID251
    num = self.next_driver_num
    self.next_driver_num += 1
    pid = f"driver_{num}"
    while pid in self.profiles:
      num = self.next_driver_num
      self.next_driver_num += 1
      pid = f"driver_{num}"
    prof = DriverProfile(
      id=pid,
      name=(name.strip() if name and name.strip() else f"Driver {num}"),
      created_at=ts,
      updated_at=ts,
      last_seen_at=ts,
      settings=filter_allowed_settings(settings),
      exemplars=[descriptor],
    )
    self.profiles[pid] = prof
    self.active_profile_id = pid
    self.save()
    return prof

  def update_profile_settings(
    self,
    profile_id: str,
    settings: dict[str, Any],
    descriptor: FaceDescriptor | None = None,
    now: float | None = None,
  ) -> DriverProfile | None:
    prof = self.profiles.get(profile_id)
    if prof is None:
      return None
    ts = float(now if now is not None else time.time())  # noqa: TID251
    prof.settings.update(filter_allowed_settings(settings))
    prof.updated_at = ts
    prof.last_seen_at = ts
    if descriptor is not None:
      prof.add_exemplar(descriptor, max_exemplars=self.max_exemplars)
    self.active_profile_id = profile_id
    self.save()
    return prof

  def touch_seen(
    self,
    profile_id: str,
    descriptor: FaceDescriptor | None = None,
    now: float | None = None,
  ) -> None:
    prof = self.profiles.get(profile_id)
    if prof is None:
      return
    ts = float(now if now is not None else time.time())  # noqa: TID251
    prof.last_seen_at = ts
    if descriptor is not None:
      prof.add_exemplar(descriptor, max_exemplars=self.max_exemplars)
    self.active_profile_id = profile_id
    self.save()

  def match(self, descriptor: FaceDescriptor) -> tuple[DriverProfile | None, float, float]:
    """Return (matched_profile_or_None, best_score, second_best_score)."""
    if not self.profiles:
      return (None, -1.0, -1.0)
    scored = sorted(
      ((prof.score_against(descriptor), prof) for prof in self.profiles.values()),
      key=lambda item: item[0],
      reverse=True,
    )
    best_score, best_prof = scored[0]
    second_score = scored[1][0] if len(scored) > 1 else -1.0
    if best_score < self.match_threshold:
      return (None, best_score, second_score)
    if len(scored) > 1 and (best_score - second_score) < self.min_margin:
      return (None, best_score, second_score)
    return (best_prof, best_score, second_score)

  def list_summaries(self) -> list[dict[str, Any]]:
    return [p.public_summary() for p in self.profiles.values()]

  def rename_profile(self, profile_id: str, new_name: str) -> DriverProfile | None:
    prof = self.profiles.get(profile_id)
    if prof is None:
      return None
    cleaned = " ".join(str(new_name or "").strip().split())[:40]
    if not cleaned:
      return None
    prof.name = cleaned
    prof.updated_at = float(time.time())  # noqa: TID251
    self.save()
    return prof

  def set_release_mode(self, profile_id: str, enabled: bool) -> DriverProfile | None:
    prof = self.profiles.get(profile_id)
    if prof is None:
      return None
    prof.release_mode = bool(enabled)
    prof.updated_at = float(time.time())  # noqa: TID251
    self.save()
    return prof

  def delete_profile(self, profile_id: str) -> bool:
    if profile_id not in self.profiles:
      return False
    del self.profiles[profile_id]
    if self.active_profile_id == profile_id:
      self.active_profile_id = None
    self.save()
    return True

  def reset_all(self) -> None:
    self.profiles.clear()
    self.next_driver_num = 1
    self.active_profile_id = None
    self.save()
