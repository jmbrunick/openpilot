"""Lane-specific signal head selector for ding filtering and cautious auto-resume.

Pure Python + numpy shape helper. No cereal, no VisionIPC.

Two distinct outputs are maintained:
  1. Auto-resume (lane_green): strict.
     - intent == 'off': locks onto the most central non-arrow red head and
       requires that SAME head to turn into a confirmed 'round' green, with
       no disagreeing central round head still red. Never fires on arrows.
     - intent == 'left': requires a confirmed red head to turn into a
       confirmed 'left' green arrow (3 consecutive frames). Plain round green
       or bloomed/unknown shape stays False.
     - intent in ('right', 'hazard'): always False.
  2. Lane-aware ding / HUD override (own_head_seen, own_red, own_green, own_chime):
     - When his own lane's light is seen (e.g. a left-turn head with left
       blinker on, or a straight head with blinker off), ding and flip HUD
       only when THAT lane's head turns green. For the ding only, a confirmed
       left-turn head that blooms at night still dings when it turns green.
     - When his own lane's light is not seen (blocked by a vehicle ahead, or
       a permissive round-only left turn), own_head_seen is False so stoplightd
       falls back to StoplightTracker's normal ding/HUD. That fallback NEVER
       sets lane_green.
"""
from __future__ import annotations

from collections import Counter
from dataclasses import dataclass
from typing import Any

from openpilot.selfdrive.ev.lane_green.shape import classify_lamp_shape, extract_crop
from openpilot.selfdrive.stoplightd import tracker as tk

VALID_INTENTS = frozenset({"off", "left", "right", "hazard"})


@dataclass
class LaneDecision:
  lane_red: bool = False
  lane_green: bool = False
  lane_intent: str = "off"
  lane_shape: str = ""
  lane_reason: str = ""
  own_head_seen: bool = False
  own_red: bool = False
  own_green: bool = False
  own_chime: bool = False
  own_reason: str = ""


def _same_head(r: dict, g, scale: float) -> bool:
  dx = g.x - r["x"]
  dy = g.y - r["y"]
  s = max(float(r["size"]), 10.0 * scale)
  # Same vertical housing; allow the fifth section of a combined left-turn head.
  if (abs(dx) <= max(8.0 * scale, 0.3 * s)
      and max(20.0 * scale, 0.45 * s) <= dy <= max(3.2 * s + 12.0 * scale, 4.8 * s if s < 40.0 * scale else 0.0)):
    return True
  return abs(dy) <= max(6.0 * scale, 0.3 * s) and max(20.0 * scale, 1.2 * s) <= abs(dx) <= 3.5 * s


class LaneLightSelector:
  """Per-stop lane-specific signal head tracker."""

  def __init__(self, scale: float = 1.0, height: float = tk.REF_HEIGHT):
    self.scale = scale
    self.height = height
    self.reset()

  def reset(self) -> None:
    self.heads: list[dict[str, Any]] = []
    self.greens: list[dict[str, Any]] = []
    self.locked: dict[str, Any] | None = None
    self.intent: str = "off"
    self.lane_green_latched: bool = False
    self.lane_green_shape: str = ""
    self.lane_green_reason: str = ""
    self.own_green_latched: bool = False
    self.own_chime_sent: bool = False
    self.own_green_reason: str = ""
    self.last = LaneDecision()

  def _shape_red(self, h: dict) -> str:
    c: Counter[str] = h["red"]
    if not c:
      return "unknown"
    return c.most_common(1)[0][0]

  def _cent(self, h: dict) -> float:
    mid = 0.5 * tk.REF_WIDTH * self.scale
    return abs(h["x"] - mid) / max(mid, 1.0)

  def _left_turn_heads(self, conf: list[dict]) -> list[dict]:
    """Return confirmed left-turn heads: explicit red 'left' arrows if any, else leftmost split head."""
    arrows = [h for h in conf if self._shape_red(h) == "left"]
    if arrows:
      return arrows
    if len(conf) < 2:
      return []
    leftmost = min(conf, key=lambda h: h["x"])
    s = max(float(leftmost["size"]), 12.0 * self.scale)
    if leftmost["x"] > 0.55 * tk.REF_WIDTH * self.scale:
      return []
    for o in conf:
      if o is leftmost:
        continue
      if (o["x"] - leftmost["x"] >= max(100.0 * self.scale, 2.5 * s)
          and abs(o["y"] - leftmost["y"]) <= 220.0 * self.scale):
        return [leftmost]
    return []

  def update(self, now: float, lamps: list, intent: str,
             y_full=None, v_half=None) -> LaneDecision:
    intent = intent if intent in VALID_INTENTS else "off"
    if intent != self.intent:
      # Blinker changed while stopped: drop the previous head lock and green latch.
      self.intent = intent
      self.locked = None
      self.lane_green_latched = False
      self.lane_green_shape = ""
      self.lane_green_reason = ""
      self.own_green_latched = False
      self.own_chime_sent = False
      self.own_green_reason = ""

    sc = self.scale
    reds, greens = tk.lamp_filter(lamps, sc, self.height)

    for l in reds:
      cand = [h for h in self.heads
              if abs(h["x"] - l.x) < max(18.0 * sc, 0.6 * h["size"])
              and abs(h["y"] - l.y) < max(18.0 * sc, 0.6 * h["size"])
              and h.get("updated") != now]
      if cand:
        h = min(cand, key=lambda h: abs(h["x"] - l.x) + abs(h["y"] - l.y))
        if now - h["last"] > 3.0:
          h.update(x=l.x, y=l.y, size=l.size, first=now, hits=0, trans=None, red=Counter())
        h["hits"] += 1
        h["last"] = now
        h["updated"] = now
        h["x"] = 0.8 * h["x"] + 0.2 * l.x
        h["y"] = 0.8 * h["y"] + 0.2 * l.y
        h["size"] = 0.8 * h["size"] + 0.2 * l.size
      else:
        h: dict[str, Any] = {
          "x": l.x, "y": l.y, "size": l.size, "first": now, "last": now, "hits": 1,
          "trans": None, "red": Counter(), "updated": now,
        }
        self.heads.append(h)
      if sum(h["red"].values()) < 8 or h["hits"] % 5 == 0:
        sh = classify_lamp_shape(l, extract_crop(y_full, v_half, l.x, l.y))
        h["red"][sh] += 1

    for l in greens:
      cand = [g for g in self.greens
              if abs(g["x"] - l.x) < max(18.0 * sc, 0.6 * l.size)
              and abs(g["y"] - l.y) < max(18.0 * sc, 0.6 * l.size)
              and g["last"] != now]
      if cand:
        g = min(cand, key=lambda g: abs(g["x"] - l.x) + abs(g["y"] - l.y))
        if now - g["last"] > 1.5:
          g.update(first=now, hits=0, shapes=Counter(), recent=[])
        g.update(x=l.x, y=l.y, last=now, hits=g["hits"] + 1)
      else:
        g: dict[str, Any] = {
          "x": l.x, "y": l.y, "first": now, "last": now, "hits": 1,
          "shapes": Counter(), "recent": [],
        }
        self.greens.append(g)
      sh = classify_lamp_shape(l, extract_crop(y_full, v_half, l.x, l.y))
      g["shapes"][sh] += 1
      g["recent"] = (g["recent"] + [sh])[-4:]
      for h in self.heads:
        if h["hits"] < 4 or h["last"] - h["first"] < 0.6:
          continue
        if now - h["last"] < 0.35:
          continue
        if not (h["last"] - 0.25 <= g["first"] <= h["last"] + 1.0):
          continue
        if not (0.0 <= now - h["last"] <= 3.0):
          if not h["trans"] or not any(z is g for z in h["trans"]):
            continue
        if _same_head(h, l, sc):
          if h["trans"] is None:
            h["trans"] = []
          if not any(z is g for z in h["trans"]):
            h["trans"].append(g)

    self.greens = [g for g in self.greens if now - g["last"] <= 2.0]
    self.heads = [h for h in self.heads if now - h["last"] <= 4.0]
    if len(self.heads) > tk.MAX_TRACKS:
      self.heads.sort(key=lambda h: h["last"], reverse=True)
      self.heads = self.heads[:tk.MAX_TRACKS]

    dec = self._decide(now, has_luma=y_full is not None)
    self.last = dec
    return dec

  def _decide(self, now: float, *, has_luma: bool = True) -> LaneDecision:
    sc = self.scale
    conf = [h for h in self.heads if h["hits"] >= 4 and h["last"] - h["first"] >= 0.6]
    live_conf = [h for h in conf if now - h["last"] <= 1.2]

    # Lock onto a straight candidate during red (excluding directional arrows).
    if self.locked is None or not any(h is self.locked for h in conf):
      pool = [h for h in conf if now - h["last"] < 0.4]
      if self.intent == "off":
        pool = [h for h in pool if self._shape_red(h) not in ("left", "right")]
      elif self.intent == "left":
        arrows = [h for h in pool if self._shape_red(h) == "left"]
        if arrows:
          pool = arrows
      if pool:
        stable = [h for h in pool if now - h["first"] >= 1.0]
        if stable:
          self.locked = min(stable, key=self._cent)

    # --- 1. Own-lane ding / HUD logic (with fallback when own lane not seen) ---
    own_head_seen = False
    own_red = False
    own_chime = False
    own_reason = self.own_green_reason

    if has_luma and self.intent == "left":
      left_heads = self._left_turn_heads(conf)
      if left_heads or self.own_green_latched:
        own_head_seen = True
        own_red = any(now - h["last"] <= 1.2 for h in left_heads)
        if not self.own_green_latched:
          for h in sorted(left_heads, key=self._cent):
            if not h["trans"]:
              continue
            active = [g for g in h["trans"] if g["last"] == now and g["hits"] >= 2]
            if active:
              g = active[0]
              self.own_green_latched = True
              self.own_green_reason = f"lane_left:red({h['x']:.0f},{h['y']:.0f})->green({g['x']:.0f},{g['y']:.0f})"
              own_reason = self.own_green_reason
              if not self.own_chime_sent:
                self.own_chime_sent = True
                own_chime = True
              break
    elif has_luma and self.intent == "off":
      straight_heads = [h for h in conf if self._shape_red(h) not in ("left", "right")]
      arrow_heads = [h for h in conf if self._shape_red(h) in ("left", "right")]
      if (straight_heads and arrow_heads) or self.own_green_latched:
        own_head_seen = True
        own_red = any(now - h["last"] <= 1.2 for h in straight_heads)
        if not self.own_green_latched:
          for h in sorted(straight_heads, key=self._cent):
            if not h["trans"]:
              continue
            active = [g for g in h["trans"] if g["last"] == now and g["hits"] >= 2]
            if active:
              g = active[0]
              self.own_green_latched = True
              self.own_green_reason = f"lane_off:red({h['x']:.0f},{h['y']:.0f})->green({g['x']:.0f},{g['y']:.0f})"
              own_reason = self.own_green_reason
              if not self.own_chime_sent:
                self.own_chime_sent = True
                own_chime = True
              break

    # --- 2. Strict lane_green for cautious no-lead auto-resume ---
    if self.intent == "off":
      lane_red = (self.locked is not None and any(h is self.locked for h in live_conf)
                  and self._shape_red(self.locked) not in ("left", "right"))
      candidates = [self.locked] if (self.locked is not None and any(h is self.locked for h in conf)) else []
    elif self.intent == "left":
      lane_red = any(h["x"] < tk.REF_WIDTH * sc * 0.8 for h in live_conf)
      candidates = list(conf)
    else:
      lane_red = False
      candidates = []

    reason = self.lane_green_reason
    shape_out = self.lane_green_shape
    if not self.lane_green_latched and self.intent in ("off", "left"):
      for h in sorted(candidates, key=self._cent):
        if not h["trans"]:
          continue
        active = [g for g in h["trans"] if g["last"] == now and g["hits"] >= 3]
        if not active:
          continue
        for g in active:
          rec = g["recent"]
          sh = Counter(rec).most_common(1)[0][0]
          if rec.count(sh) < 3:
            continue
          ok = False
          if self.intent == "off":
            ok = sh == "round" and self._shape_red(h) not in ("left", "right")
            conflict = [
              o for o in conf
              if o is not h and now - o["last"] < 0.3
              and self._shape_red(o) == "round"
              and abs(o["y"] - h["y"]) < 120.0 * sc
              and self._cent(o) < 0.35
            ]
            if conflict:
              ok = False
              reason = "hold:conflict_red"
          elif self.intent == "left":
            dy_head = float(g["y"]) - float(h["y"])
            s_head = max(float(h["size"]), 10.0 * sc)
            fifth_section = dy_head >= 2.8 * s_head and abs(float(g["x"]) - float(h["x"])) <= max(8.0 * sc, 0.3 * s_head)
            red_is_left = self._shape_red(h) == "left"
            ok = sh == "left" and h["x"] < tk.REF_WIDTH * sc * 0.8 and (red_is_left or fifth_section)
            if not ok:
              if sh == "round":
                reason = "hold:permissive_round"
              elif sh == "left":
                reason = "hold:unconfirmed_red_arrow"
          if ok:
            self.lane_green_latched = True
            self.lane_green_shape = sh
            self.lane_green_reason = f"go:{sh}:red({h['x']:.0f},{h['y']:.0f})->green({g['x']:.0f},{g['y']:.0f})"
            reason = self.lane_green_reason
            shape_out = sh
            break
        if self.lane_green_latched:
          break

    return LaneDecision(
      lane_red=lane_red and not self.lane_green_latched,
      lane_green=self.lane_green_latched,
      lane_intent=self.intent,
      lane_shape=shape_out,
      lane_reason=reason,
      own_head_seen=own_head_seen,
      own_red=own_red and not self.own_green_latched,
      own_green=self.own_green_latched,
      own_chime=own_chime,
      own_reason=own_reason,
    )
