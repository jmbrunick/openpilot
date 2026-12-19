"""What the muted screen writes: MAX (set) speed, the speed limit, the gap lock tile and the
current speed, all small and dim silver.

Pure functions, no raylib. hud_text() reads the same fields the normal HUD reads
(carState.vCruiseCluster, liveMapDataNAP.speedLimit, carState.vEgo and
longitudinalPlan.gapLockM) and applies the same rules, so the numbers always
match the normal screen. The gap lock tile text comes from the normal tile's own
helper (gap_lock.gap_lock_hud_chip, "LOCK 30m"). layout() turns them into text
and outline items that muted_view.py draws.

Positions: MAX / LIMIT top-left, gap lock tile under MAX (where the normal 3X
screen puts it), current speed on the left side, vertically centered.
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

# Gap lock tile: the normal 3X chip under MAX (172x58, 36 px bold), dim silver.
TILE_FONT_SIZE = 36
TILE_MIN_WIDTH = 172
TILE_HEIGHT = 58
TILE_PAD_X = 28
TILE_GAP_Y = 14  # between the MAX number and the tile

# Current speed, left side, vertically centered: the same font size as the current
# speed on the normal main driving screen (3X hud_renderer FONT_SIZES.current_speed).
# Comma four: its normal driving screen has no current-speed readout, and a 176 px
# number does not fit its 240 px tall screen, so it is scaled by the muted-view
# scale (0.55 -> 97). It goes to the right of the MAX / LIMIT columns there,
# because the gap lock tile under MAX reaches down to the vertical middle on the left.
SPEED_NUMBER_SIZE = 176
SPEED_UNIT_SIZE = 26  # the small unit label stays small
SPEED_MARGIN_X = 70
SPEED_UNIT_GAP = 10
SPEED_AFTER_LIMIT_GAP = 40  # comma four: gap between the LIMIT column and the speed
SMALL_LAYOUT_SCALE = 0.9  # below this the muted view is the comma four


@dataclass(frozen=True)
class HudText:
  max_text: str | None = None    # None = nothing to show (cruise not available)
  limit_text: str | None = None  # None = no valid map limit
  speed_text: str | None = None  # current speed, None = car state not seen yet
  unit_text: str | None = None   # "mph" / "km/h"
  gap_lock_text: str | None = None  # the normal tile's text, None = gap lock not engaged


@dataclass(frozen=True)
class TextItem:
  text: str
  size: int
  x: float
  y: float
  color: tuple[int, int, int, int]
  bold: bool
  anchor: str = "topleft"  # "centerleft": y is the vertical middle of the text


@dataclass(frozen=True)
class TileItem:
  """Outline-only rounded tile (no fill), like the normal gap lock chip, in dim silver."""
  text: str
  size: int
  x: float
  y: float
  min_width: float
  height: float
  pad_x: float
  color: tuple[int, int, int, int]


_default_gap_lock_chip = None


def _load_gap_lock_chip():
  """The normal screen's tile text helper. Imported lazily: gap_lock imports opendbc."""
  global _default_gap_lock_chip
  if _default_gap_lock_chip is None:
    try:
      from openpilot.selfdrive.controls.lib.gap_lock import gap_lock_hud_chip
      _default_gap_lock_chip = gap_lock_hud_chip
    except Exception:
      _default_gap_lock_chip = False
  return _default_gap_lock_chip or None


def _fallback_gap_lock_chip(meters) -> str | None:
  """Only if the normal helper cannot be imported. Same text: "LOCK 30m"."""
  try:
    value = float(meters)
  except (TypeError, ValueError):
    return None
  if not value > 0.0:
    return None
  return f"LOCK {int(round(value))}m"


def gap_lock_text(sm, chip=None) -> str | None:
  """The gap lock tile text, from the same helper and field the normal HUD uses."""
  try:
    if not sm.valid.get("longitudinalPlan", False):
      return None
    meters = getattr(sm["longitudinalPlan"], "gapLockM", 0.0)
  except Exception:
    return None
  chip = chip or _load_gap_lock_chip() or _fallback_gap_lock_chip
  try:
    return chip(meters)
  except Exception:
    return None


def current_speed_text(car_state, is_metric: bool) -> tuple[str | None, str | None]:
  """Current speed and unit, same source as the normal HUD: wheel speed vEgo."""
  conversion = MS_TO_KPH if is_metric else MS_TO_MPH
  try:
    speed = max(0.0, float(car_state.vEgo) * conversion)
  except (AttributeError, TypeError, ValueError):
    return None, None
  return str(round(speed)), ("km/h" if is_metric else "mph")


def hud_text(sm, is_metric: bool, car_state_seen: bool = True, gap_lock_chip=None) -> HudText:
  """MAX and limit strings for the muted screen, or empty when there is nothing to show."""
  if not car_state_seen:
    return HudText()

  speed_text, unit_text = current_speed_text(sm["carState"], is_metric)  # shown even with cruise off
  set_speed = float(sm["carState"].vCruiseCluster)  # always km/h
  cruise_available = set_speed != -1
  if not cruise_available:
    # like the normal HUD: no MAX box, no limit sign, no gap lock tile
    return HudText(speed_text=speed_text, unit_text=unit_text)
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
  return HudText(max_text, limit_text, speed_text, unit_text, gap_lock_text(sm, gap_lock_chip))


def _text_width(text: str, size: float) -> float:
  """Rough width of bold digits, for placing things beside them."""
  return len(text) * size * 0.62


def layout(text: HudText, x: float, y: float, scale: float = 1.0,
           width: float = 0.0, height: float = 0.0) -> list:
  """Small dim-silver MAX block, then LIMIT block to its right, top-left of the screen.
  Gap lock tile under MAX. Current speed on the left side, vertically centered
  in the width x height area (top-left x, y).
  """
  items: list = []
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

  if text.gap_lock_text is not None and text.max_text is not None:
    tile_y = y0 + drop + number + TILE_GAP_Y * scale
    items.append(TileItem(text.gap_lock_text, max(1, round(TILE_FONT_SIZE * scale)), x0, tile_y,
                          TILE_MIN_WIDTH * scale, TILE_HEIGHT * scale, TILE_PAD_X * scale, MUTED_SILVER))

  if text.speed_text is not None and height > 0:
    small = scale < SMALL_LAYOUT_SCALE
    speed_size = max(1, round(SPEED_NUMBER_SIZE * (scale if small else 1.0)))
    unit_size = max(1, round(SPEED_UNIT_SIZE * scale))
    sx = x + SPEED_MARGIN_X * scale
    if small:
      # right of the LIMIT column (LIMIT starts LIMIT_COLUMN_X right of MAX)
      limit_w = _text_width(text.limit_text or "88", number)
      sx = x0 + LIMIT_COLUMN_X * scale + limit_w + SPEED_AFTER_LIMIT_GAP * scale
    middle = y + height / 2
    items.append(TextItem(text.speed_text, speed_size, sx, middle, MUTED_SILVER, True, "centerleft"))
    # sits on the same baseline just right of the speed number; the view measures the number width
    items.append(TextItem(text.unit_text or "", unit_size, sx, middle, MUTED_SILVER_LABEL, False, "unit"))
  return items
