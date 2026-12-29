"""Low-priority scheduling + CPU-headroom gate for the startup one-shot face scan.

The one-shot driver check waits until the comma is not busy with boot/startup
work, so it never competes with real-time driving processes. Everything here is
injectable so unit tests can simulate load without touching /proc.
"""
from __future__ import annotations

import os
from collections.abc import Callable

# 1-minute load average per CPU at or below this counts as "plenty of headroom".
DEFAULT_MAX_LOAD_PER_CPU = 0.70
# Generous upper bound: after this long the scan proceeds even if load stays high.
DEFAULT_HEADROOM_TIMEOUT_S = 120.0
# Re-sample /proc at most this often.
DEFAULT_SAMPLE_INTERVAL_S = 1.0


def read_load_per_cpu() -> float | None:
  """1-minute load average divided by CPU count, or None if unavailable."""
  try:
    load1 = os.getloadavg()[0]
  except (OSError, AttributeError):
    return None
  cpus = os.cpu_count() or 1
  return float(load1) / float(max(1, cpus))


class CpuHeadroomGate:
  """Returns True once the system has CPU headroom (or the generous timeout passed)."""

  def __init__(
    self,
    load_reader: Callable[[], float | None] | None = None,
    max_load_per_cpu: float = DEFAULT_MAX_LOAD_PER_CPU,
    timeout_s: float = DEFAULT_HEADROOM_TIMEOUT_S,
    sample_interval_s: float = DEFAULT_SAMPLE_INTERVAL_S,
  ) -> None:
    self.load_reader = load_reader or read_load_per_cpu
    self.max_load_per_cpu = float(max_load_per_cpu)
    self.timeout_s = float(timeout_s)
    self.sample_interval_s = float(sample_interval_s)
    self._first_wait_at: float | None = None
    self._last_sample_at: float = -1e9
    self._last_ok: bool = False
    self.opened: bool = False
    self.last_load: float | None = None

  def has_headroom_now(self, now: float) -> bool:
    """Current-load check for gentle backoff retries (never latches, no timeout override).

    Re-samples at most every sample_interval_s. Unreadable load -> do not block.
    """
    now = float(now)
    if (now - self._last_sample_at) >= self.sample_interval_s:
      self._last_sample_at = now
      try:
        self.last_load = self.load_reader()
      except Exception:
        self.last_load = None
      self._instant_ok = self.last_load is None or float(self.last_load) <= self.max_load_per_cpu
    return bool(getattr(self, "_instant_ok", True))

  def ready(self, now: float) -> bool:
    now = float(now)
    if self.opened:
      return True
    if self._first_wait_at is None:
      self._first_wait_at = now
    if (now - self._first_wait_at) >= self.timeout_s:
      self.opened = True
      return True
    if (now - self._last_sample_at) >= self.sample_interval_s:
      self._last_sample_at = now
      try:
        self.last_load = self.load_reader()
      except Exception:
        self.last_load = None
      # Unreadable load -> do not block the scan.
      self._last_ok = self.last_load is None or float(self.last_load) <= self.max_load_per_cpu
    if self._last_ok:
      self.opened = True
    return self.opened


def set_low_priority() -> dict[str, bool]:
  """Best-effort lowest OS priority: nice 19 + SCHED_IDLE (fallback SCHED_BATCH)."""
  result = {"nice": False, "sched": False}
  try:
    current = os.nice(0)
    os.nice(max(0, 19 - current))
    result["nice"] = True
  except Exception:
    pass
  for name in ("SCHED_IDLE", "SCHED_BATCH"):
    policy = getattr(os, name, None)
    if policy is None or not hasattr(os, "sched_setscheduler"):
      continue
    try:
      os.sched_setscheduler(0, policy, os.sched_param(0))
      result["sched"] = True
      break
    except Exception:
      continue
  return result
