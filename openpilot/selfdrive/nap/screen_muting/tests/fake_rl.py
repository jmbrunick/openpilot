"""A recording stand-in for raylib_nb, so the muted view can be tested and drawn without a GPU.

Only what muted_view.py calls. Every draw call is appended to `calls` as
(name, args). install() swaps the fakes into sys.modules; uninstall() puts the real ones back.
"""
from __future__ import annotations

import importlib
import sys
import types
from dataclasses import dataclass

_MISSING = object()
_SWAPPED = ("raylib_nb", "openpilot.system.ui.lib.application",
            "openpilot.selfdrive.nap.screen_muting.muted_view")


@dataclass
class Rectangle:
  x: float = 0
  y: float = 0
  width: float = 0
  height: float = 0


@dataclass
class Vector2:
  x: float = 0
  y: float = 0


@dataclass
class Color:
  r: int = 0
  g: int = 0
  b: int = 0
  a: int = 255


class Recorder:
  BLACK = Color(0, 0, 0, 255)
  Rectangle = Rectangle
  Vector2 = Vector2
  Color = Color

  def __init__(self):
    self.calls: list[tuple[str, tuple]] = []

  def draw_rectangle_rec(self, rect, color):
    self.calls.append(("rect", (rect, color)))

  def draw_text_ex(self, font, text, pos, size, spacing, color):
    self.calls.append(("text", (font, text, pos, size, color)))

  def draw_rectangle_rounded_lines_ex(self, rect, roundness, segments, thickness, color):
    self.calls.append(("rounded_outline", (rect, thickness, color)))

  def measure_text_ex(self, font, text, size, spacing):
    return Vector2(len(text) * size * 0.55, float(size))

  def begin_scissor_mode(self, x, y, w, h):
    self.calls.append(("scissor_begin", (x, y, w, h)))

  def end_scissor_mode(self):
    self.calls.append(("scissor_end", ()))

  def names(self):
    return [name for name, _ in self.calls]

  def texts(self):
    return [args[1] for name, args in self.calls if name == "text"]


class FontWeight:
  BOLD = "bold"
  MEDIUM = "medium"


class _GuiApp:
  def font(self, weight):
    return weight


def install():
  """Returns (recorder, muted_view module imported against the fakes)."""
  saved = {name: sys.modules.get(name, _MISSING) for name in _SWAPPED}
  rec = Recorder()
  sys.modules["raylib_nb"] = rec  # the recorder doubles as the module object
  app = types.ModuleType("openpilot.system.ui.lib.application")
  app.FontWeight = FontWeight
  app.gui_app = _GuiApp()
  sys.modules["openpilot.system.ui.lib.application"] = app
  sys.modules.pop("openpilot.selfdrive.nap.screen_muting.muted_view", None)
  module = importlib.import_module("openpilot.selfdrive.nap.screen_muting.muted_view")
  return rec, module, saved


def uninstall(saved):
  for name, mod in saved.items():
    if mod is _MISSING:
      sys.modules.pop(name, None)
    else:
      sys.modules[name] = mod
