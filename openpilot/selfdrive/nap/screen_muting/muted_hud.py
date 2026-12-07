"""What the muted screen writes: MAX (set) speed and the speed limit, small and dim.

Pure functions, no raylib. hud_text() reads the same fields the normal HUD reads
(carState.vCruiseCluster, liveMapDataNAP.speedLimit) and applies the same rules,
so the numbers always match the normal screen. layout() turns them into text
items that muted_view.py draws.
"""
from __future__ import annotations

from dataclasses import dataclass

from openpilot.selfdrive.nap.screen_muting.screen_muting import MUTED_SILVER, MUTED_SILVER_LABEL

SET_SPEED_NA = 255  # carState.vCruiseCluster value for "no cruise set"
KPH_TO_MPH = 0.621371
MS_TO_KPH = 3.6
MS_TO_MPH = 2.2369362920544
CRUISE_DISABLED_CHAR = "–"  # same dash the normal MAX box shows

# Sizes at 1.0 scale (the comma 3X, 2160x1080). The comma four passes a smaller scale.
LABEL_SIZE = 30
NUMBER_SIZE = 72
MARGIN_X = 70
MARGIN_Y = 50
LIMIT_COLUMN_X = 230
NUMBER_DROP = 34


@dataclass(frozen=True)
class HudText:
  max_text: str | None = None    # None = nothing to show (cruise not available)
  limit_text: str | None = None  # None = no valid map limit


@dataclass(frozen=True)
class TextItem:
  text: str
  size: int
  x: float
  y: float
  color: tuple[int, int, int, int]
  bold: bool


def hud_text(sm, is_metric: bool, car_state_seen: bool = True) -> HudText:
  """MAX and limit strings for the muted screen, or empty when there is nothing to show."""
  if not car_state_seen:
    return HudText()

  set_speed = float(sm["carState"].vCruiseCluster)  # always km/h
  cruise_available = set_speed != -1
  if not cruise_available:
    return HudText()  # like the normal HUD: no MAX box and no limit sign
  cruise_set = 0 < set_speed < SET_SPEED_NA
  if cruise_set and not is_metric:
    set_speed *= KPH_TO_MPH
  max_text = str(round(set_speed)) if cruise_set else CRUISE_DISABLED_CHAR

  limit_text = None
  try:
    if sm.valid.get("liveMapDataNAP", False):
      md = sm["liveMapDataNAP"]
      if md.speedLimitValid and md.speedLimit > 0:
        limit_text = str(round(md.speedLimit * (MS_TO_KPH if is_metric else MS_TO_MPH)))
  except Exception:
    limit_text = None
  return HudText(max_text, limit_text)


def layout(text: HudText, x: float, y: float, scale: float = 1.0) -> list[TextItem]:
  """Small dim-silver MAX block, then LIMIT block to its right, top-left of the screen."""
  items: list[TextItem] = []
  label = max(1, round(LABEL_SIZE * scale))
  number = max(1, round(NUMBER_SIZE * scale))
  x0 = x + MARGIN_X * scale
  y0 = y + MARGIN_Y * scale
  drop = NUMBER_DROP * scale
  if text.max_text is not None:
    items.append(TextItem("MAX", label, x0, y0, MUTED_SILVER_LABEL, False))
    items.append(TextItem(text.max_text, number, x0, y0 + drop, MUTED_SILVER, True))
  if text.limit_text is not None:
    lx = x0 + LIMIT_COLUMN_X * scale
    items.append(TextItem("LIMIT", label, lx, y0, MUTED_SILVER_LABEL, False))
    items.append(TextItem(text.limit_text, number, lx, y0 + drop, MUTED_SILVER, True))
  return items
