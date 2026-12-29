"""TICI EV submenu: Speed Limits & Signs (merged Map Speed Limit + Speed Sign Reader)."""
from openpilot.common.params import Params
from openpilot.selfdrive.nap import speed_units
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.list_view import toggle_item, multiple_button_item, button_item, text_item
from openpilot.system.ui.widgets.scroller_tici import Scroller
from openpilot.selfdrive.ev.settings_backup import save_ev_settings_backup
from openpilot.selfdrive.ui.layouts.settings.nap_content import (
  DOWNLOAD_US_MAPS_INSTRUCTIONS,
  INSTALL_SPEED_SIGN_WEIGHTS_INSTRUCTIONS,
  MAP_SPEED_LOOKAHEAD, MAP_SPEED_LOOKAHEAD_DESCRIPTION, MAP_SPEED_LOOKAHEAD_LABELS,
  MAP_SPEED_MODE_DESCRIPTION, MAP_SPEED_MODES, MAP_SPEED_MODE_LABELS,
  MAP_SPEED_OFFSET_DESCRIPTION, MAP_SPEED_OFFSETS_MPH,
  NAP_SIGN_OTHERS,
  NAP_SPEED_LIMIT_OSM_FALLBACK,
  EV_MAX_SPEED_UPDATES_MAP,
  NAP_SPEED_LIMIT_PREFER_OSM,
  NAP_SPEED_SIGN_AUTO_CONFIRM,
  NAP_SPEED_SIGN_AUTO_CONFIRM_NIGHT,
  NAP_SPEED_SIGN_CONSTRUCTION_TEMP,
  NAP_SPEED_SIGN_LOG,
  NAP_TESLA_LIMIT_PRIMARY,
  REFRESH_MAPS_INSTRUCTIONS,
  SIGN_OTHERS_DESCRIPTION,
  SPEED_LIMIT_OSM_FALLBACK_DESCRIPTION,
  MAX_SPEED_UPDATES_MAP_DESCRIPTION,
  SPEED_LIMIT_PREFER_OSM_DESCRIPTION,
  SPEED_SIGN_AUTO_CONFIRM_DESCRIPTION,
  SPEED_SIGN_AUTO_CONFIRM_NIGHT_DESCRIPTION,
  SPEED_SIGN_CONSTRUCTION_TEMP_DESCRIPTION,
  SPEED_SIGN_LOG_DESCRIPTION,
  TESLA_LIMIT_PRIMARY_DESCRIPTION,
)
from openpilot.selfdrive.mapd.fetch_maps import installed_db_summary, installed_revision_summary
from openpilot.selfdrive.mapd.roundabout_status import installed_ring_summary
from openpilot.selfdrive.speedsignd.install import install_status_summary
from openpilot.selfdrive.ui.ui_state import ui_state


class SpeedLimitsSignsLayout(Widget):
  """Nested EV page merging Map Speed Limit and Speed Sign Reader."""

  def __init__(self, on_back, on_download, on_refresh, on_install_weights=None):
    super().__init__()
    self._params = Params()
    self._on_back = on_back
    self._on_download = on_download
    self._on_refresh = on_refresh
    self._on_install_weights = on_install_weights
    self._toggle_map = {}
    self._build_items()
    self._scroller = Scroller(self._all_items, line_separator=True, spacing=0)

  def _add_toggle(self, param_key: str, title: str, description: str):
    def cb(state, key=param_key):
      self._params.put_bool(key, state)
      save_ev_settings_backup(self._params)

    item = toggle_item(
      title,
      description=description,
      initial_state=self._params.get_bool(param_key),
      callback=cb,
    )
    self._toggle_map[param_key] = item
    self._all_items.append(item)

  def _build_items(self):
    self._all_items = []
    self._all_items.append(button_item(
      "Back To",
      "EV",
      description="Return to Endless Voyage settings.",
      callback=self._on_back,
    ))

    # ── Map Speed Limit ──
    map_mode = int(self._params.get("EVMapSpeedMode", return_default=True) or 3)
    self._mode_buttons = multiple_button_item(
      "Map Speed (MAX)",
      MAP_SPEED_MODE_DESCRIPTION,
      buttons=MAP_SPEED_MODE_LABELS,
      button_width=150,
      selected_index=max(0, min(3, map_mode)),
      callback=self._on_mode,
    )
    self._all_items.append(self._mode_buttons)

    offset_mph = int(self._params.get("EVMapSpeedOffsetMph", return_default=True) or 0)
    self._offset_buttons = multiple_button_item(
      "Map Speed Offset",
      MAP_SPEED_OFFSET_DESCRIPTION,
      buttons=[speed_units.units_text("-5 mph", "-5 km/h"), "0", speed_units.units_text("+5 mph", "+5 km/h")],
      button_width=150,
      selected_index=self._offset_index(offset_mph),
      callback=self._on_offset,
    )
    self._all_items.append(self._offset_buttons)

    lookahead = int(self._params.get("EVMapSpeedLookahead", return_default=True) or 2)
    self._lookahead_buttons = multiple_button_item(
      "Lookahead",
      MAP_SPEED_LOOKAHEAD_DESCRIPTION,
      buttons=MAP_SPEED_LOOKAHEAD_LABELS,
      button_width=150,
      selected_index=self._lookahead_index(lookahead),
      callback=self._on_lookahead,
    )
    self._all_items.append(self._lookahead_buttons)

    # ── Speed Sign Reader ──
    self._add_toggle(
      NAP_SPEED_SIGN_LOG,
      "Speed Sign Reader",
      SPEED_SIGN_LOG_DESCRIPTION,
    )

    self._add_toggle(
      NAP_SPEED_SIGN_AUTO_CONFIRM,
      "Auto-Confirm Speed Signs",
      SPEED_SIGN_AUTO_CONFIRM_DESCRIPTION,
    )

    self._add_toggle(
      NAP_SPEED_SIGN_AUTO_CONFIRM_NIGHT,
      "Auto-Confirm at Night",
      SPEED_SIGN_AUTO_CONFIRM_NIGHT_DESCRIPTION,
    )

    self._add_toggle(
      NAP_SPEED_SIGN_CONSTRUCTION_TEMP,
      "Construction Sign Temp Limit",
      SPEED_SIGN_CONSTRUCTION_TEMP_DESCRIPTION,
    )

    self._add_toggle(
      NAP_TESLA_LIMIT_PRIMARY,
      "Tesla Map Limit First",
      TESLA_LIMIT_PRIMARY_DESCRIPTION,
    )

    self._add_toggle(
      NAP_SPEED_LIMIT_PREFER_OSM,
      "Speed Limit Source: OSM",
      SPEED_LIMIT_PREFER_OSM_DESCRIPTION,
    )

    self._add_toggle(
      NAP_SPEED_LIMIT_OSM_FALLBACK,
      speed_units.units_text("OSM When Maps Differ > 20 mph", "OSM When Maps Differ > 30 km/h"),
      SPEED_LIMIT_OSM_FALLBACK_DESCRIPTION,
    )

    self._add_toggle(
      EV_MAX_SPEED_UPDATES_MAP,
      "Max Speed Updates Map Limit",
      MAX_SPEED_UPDATES_MAP_DESCRIPTION,
    )

    self._add_toggle(
      NAP_SIGN_OTHERS,
      "Other Signs (display only)",
      SIGN_OTHERS_DESCRIPTION,
    )

    # ── Map Data & Sign Weights ──
    self._refresh_btn = button_item(
      "Refresh maps",
      "Start",
      description=REFRESH_MAPS_INSTRUCTIONS.split("\n", 1)[0],
      callback=self._on_refresh,
    )
    self._refresh_btn.action_item.set_enabled(ui_state.is_offroad)
    self._all_items.append(self._refresh_btn)

    self._download_btn = button_item(
      "Download US Maps",
      "Start",
      description=DOWNLOAD_US_MAPS_INSTRUCTIONS.split("\n", 1)[0],
      callback=self._on_download,
    )
    self._download_btn.action_item.set_enabled(ui_state.is_offroad)
    self._all_items.append(self._download_btn)

    self._db_status = text_item(
      "OSM Map Data",
      installed_db_summary,
      description="US OpenStreetMap maxspeed ways (ODbL). Download after flash; Refresh overlays live OSM within 100 miles.",
    )
    self._all_items.append(self._db_status)

    self._ring_status = text_item(
      "Roundabout data",
      installed_ring_summary,
      description="Roundabout rings in the map pack. If this says Missing, run Refresh maps (offroad, on Wi-Fi) or the"
                  + " roundabout slow-down cannot fire.",
    )
    self._all_items.append(self._ring_status)

    self._revision_status = text_item(
      "Map revision",
      installed_revision_summary,
      description="Published US pack revision. Refresh maps does not bump this number.",
    )
    self._all_items.append(self._revision_status)

    self._weights_status = text_item(
      "Speed Sign Weights",
      install_status_summary,
      description=speed_units.units_text(
        "YOLO ONNX at /data/media/0/nap/speed_sign.onnx. "
        + "Missing → onroad SIGN shows NO WT and will not read roadside signs. "
        + "runtime missing — tap Install weights means the plate shows NO RT. "
        + "Install weights unpacks onnxruntime into /data/media/0/nap/pylib. "
        + "Installed → blank plate until a confirmed mph.",
        "YOLO ONNX at /data/media/0/nap/speed_sign.onnx. "
        + "Missing → onroad SIGN shows NO WT and will not read roadside signs. "
        + "runtime missing — tap Install weights means the plate shows NO RT. "
        + "Install weights unpacks onnxruntime into /data/media/0/nap/pylib. "
        + "Installed → blank plate until a confirmed speed."),
    )
    self._all_items.append(self._weights_status)

    self._install_weights_btn = button_item(
      "Install weights",
      "Start",
      description=INSTALL_SPEED_SIGN_WEIGHTS_INSTRUCTIONS.split("\n", 1)[0],
      callback=self._on_install_weights,
    )
    self._install_weights_btn.action_item.set_enabled(ui_state.is_offroad)
    self._all_items.append(self._install_weights_btn)

  def _offset_index(self, offset_mph: int) -> int:
    if offset_mph in MAP_SPEED_OFFSETS_MPH:
      return MAP_SPEED_OFFSETS_MPH.index(offset_mph)
    return 1

  def _lookahead_index(self, value: int) -> int:
    if value in MAP_SPEED_LOOKAHEAD:
      return MAP_SPEED_LOOKAHEAD.index(value)
    return 2

  def _on_mode(self, index: int):
    self._params.put("EVMapSpeedMode", MAP_SPEED_MODES[index])
    save_ev_settings_backup(self._params)

  def _on_offset(self, index: int):
    self._params.put("EVMapSpeedOffsetMph", int(MAP_SPEED_OFFSETS_MPH[index]))
    save_ev_settings_backup(self._params)

  def _on_lookahead(self, index: int):
    self._params.put("EVMapSpeedLookahead", MAP_SPEED_LOOKAHEAD[index])
    save_ev_settings_backup(self._params)

  def refresh(self):
    map_mode = int(self._params.get("EVMapSpeedMode", return_default=True) or 0)
    self._mode_buttons.action_item.set_selected_button(max(0, min(3, map_mode)))
    offset_mph = int(self._params.get("EVMapSpeedOffsetMph", return_default=True) or 0)
    self._offset_buttons.action_item.set_selected_button(self._offset_index(offset_mph))
    lookahead = int(self._params.get("EVMapSpeedLookahead", return_default=True) or 2)
    self._lookahead_buttons.action_item.set_selected_button(self._lookahead_index(lookahead))
    for key, item in self._toggle_map.items():
      item.action_item.set_state(self._params.get_bool(key))
    if speed_units.ui_metric():
      # US sign reader + its auto-confirm stay off while Use Metric System is on.
      for key in (NAP_SPEED_SIGN_LOG, NAP_SPEED_SIGN_AUTO_CONFIRM):
        if key in self._toggle_map:
          self._toggle_map[key].action_item.set_state(False)
    self._refresh_btn.action_item.set_enabled(ui_state.is_offroad)
    self._download_btn.action_item.set_enabled(ui_state.is_offroad)
    self._install_weights_btn.action_item.set_enabled(ui_state.is_offroad)

  def show_event(self):
    self._scroller.show_event()
    self.refresh()

  def _render(self, rect):
    self._scroller.render(rect)


# Backwards-compatible alias
MapSpeedLimitLayout = SpeedLimitsSignsLayout
