"""mici EV submenu: Speed Limits & Signs (merged Map Speed Limit + Speed Sign Reader)."""
from openpilot.common.params import Params
from openpilot.selfdrive.nap import speed_units
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.widgets.scroller import NavScroller
from openpilot.selfdrive.ev.settings_backup import save_ev_settings_backup
from openpilot.selfdrive.ui.mici.widgets.big_multi_value_param import BigMultiValueParamToggle
from openpilot.selfdrive.ui.mici.widgets.button import BigButton, BigParamControl
from openpilot.selfdrive.ui.mici.layouts.settings.nap_script import launch_script
from openpilot.selfdrive.ui.layouts.settings.nap_content import (
  DOWNLOAD_US_MAPS_INSTRUCTIONS,
  INSTALL_SPEED_SIGN_WEIGHTS_INSTRUCTIONS,
  MAP_SPEED_LOOKAHEAD, MAP_SPEED_LOOKAHEAD_LABELS,
  MAP_SPEED_MODES, MAP_SPEED_MODE_LABELS, MAP_SPEED_OFFSETS_MPH,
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
)
from openpilot.selfdrive.mapd.fetch_maps import installed_db_summary, installed_revision_summary
from openpilot.selfdrive.mapd.roundabout_status import installed_ring_summary
from openpilot.selfdrive.speedsignd.install import install_status_summary
from openpilot.selfdrive.ui.ui_state import ui_state


class SpeedLimitsSignsLayoutMici(NavScroller):
  def __init__(self):
    super().__init__()
    self._params = Params()

    def on_save(_checked=None):
      save_ev_settings_backup(self._params)

    self._map_mode = map_mode = BigMultiValueParamToggle(
      "map speed (max)",
      "EVMapSpeedMode",
      values=MAP_SPEED_MODES,
      labels=[s.lower() for s in MAP_SPEED_MODE_LABELS],
      default_value=3,
      toggle_callback=on_save,
    )
    self._map_offset = map_offset = BigMultiValueParamToggle(
      "map speed offset",
      "EVMapSpeedOffsetMph",
      values=list(MAP_SPEED_OFFSETS_MPH),
      labels=["-5 mph", "0", "+5 mph"],
      default_value=0,
      toggle_callback=on_save,
    )
    self._map_lookahead = map_lookahead = BigMultiValueParamToggle(
      "lookahead",
      "EVMapSpeedLookahead",
      values=list(MAP_SPEED_LOOKAHEAD),
      labels=[s.lower() for s in MAP_SPEED_LOOKAHEAD_LABELS],
      default_value=2,
      toggle_callback=on_save,
    )

    speed_sign_reader = BigParamControl("speed sign reader", NAP_SPEED_SIGN_LOG, toggle_callback=on_save)
    auto_confirm = BigParamControl("auto-confirm speed signs", NAP_SPEED_SIGN_AUTO_CONFIRM, toggle_callback=on_save)
    auto_confirm_night = BigParamControl("auto-confirm at night", NAP_SPEED_SIGN_AUTO_CONFIRM_NIGHT, toggle_callback=on_save)
    construction_temp = BigParamControl("construction sign temp limit", NAP_SPEED_SIGN_CONSTRUCTION_TEMP, toggle_callback=on_save)
    tesla_limit_first = BigParamControl("tesla map limit first", NAP_TESLA_LIMIT_PRIMARY, toggle_callback=on_save)
    prefer_osm = BigParamControl("speed limit source: osm", NAP_SPEED_LIMIT_PREFER_OSM, toggle_callback=on_save)
    prefer_osm.set_value("Off — Tesla first; On — OSM instead")
    self._osm_fallback = osm_fallback = BigParamControl("osm when maps differ > 20", NAP_SPEED_LIMIT_OSM_FALLBACK, toggle_callback=on_save)
    osm_fallback.set_value("On — OSM if Tesla and OSM differ by > 20 mph")
    max_speed_map = BigParamControl("max speed updates map limit", EV_MAX_SPEED_UPDATES_MAP, toggle_callback=on_save)
    max_speed_map.set_value("On — stalk MAX change is used now, pull the engage stalk within 5 s to save it to the map")
    sign_others = BigParamControl("other signs (display only)", NAP_SIGN_OTHERS, toggle_callback=on_save)

    self._map_db_status = BigButton("osm map data", installed_db_summary())
    self._map_rings = BigButton("roundabouts", installed_ring_summary())
    self._map_revision = BigButton("map revision", installed_revision_summary())
    refresh_maps_btn = BigButton("refresh maps", "start")
    refresh_maps_btn.set_click_callback(
      lambda: launch_script("Refresh maps", REFRESH_MAPS_INSTRUCTIONS,
                            "scripts.nap.refresh_osm_maps"))
    refresh_maps_btn.set_enabled(ui_state.is_offroad)
    download_maps_btn = BigButton("download us maps", "start")
    download_maps_btn.set_click_callback(
      lambda: launch_script("Download US Maps", DOWNLOAD_US_MAPS_INSTRUCTIONS,
                            "scripts.nap.fetch_osm_maps"))
    download_maps_btn.set_enabled(ui_state.is_offroad)

    self._weights_status = BigButton("speed sign weights", install_status_summary())
    install_weights_btn = BigButton("install weights", "start")
    install_weights_btn.set_click_callback(
      lambda: launch_script("Install weights", INSTALL_SPEED_SIGN_WEIGHTS_INSTRUCTIONS,
                            "scripts.nap.install_speed_sign_weights"))
    install_weights_btn.set_enabled(ui_state.is_offroad)

    self._toggles = (
      speed_sign_reader, auto_confirm, auto_confirm_night, construction_temp,
      tesla_limit_first, prefer_osm, osm_fallback, max_speed_map, sign_others,
    )
    self._scroller.add_widgets([
      map_mode,
      map_offset,
      map_lookahead,
      speed_sign_reader,
      auto_confirm,
      auto_confirm_night,
      construction_temp,
      tesla_limit_first,
      prefer_osm,
      osm_fallback,
      max_speed_map,
      sign_others,
      refresh_maps_btn,
      download_maps_btn,
      self._map_db_status,
      self._map_rings,
      self._map_revision,
      self._weights_status,
      install_weights_btn,
    ])

  def _refresh_units(self):
    # km/h mode (IsMetric): offset steps and the OSM-fallback text read in km/h.
    metric = speed_units.ui_metric()
    unit = speed_units.unit_label(metric)
    opts = self._map_offset._options
    opts[0], opts[2] = f"-5 {unit}", f"+5 {unit}"
    v = str(self._map_offset.value)
    idx = 0 if v.startswith("-5") else (2 if v.startswith("+5") else 1)
    self._map_offset.set_value(opts[idx])
    self._osm_fallback.set_value(f"On — OSM if Tesla and OSM differ by > {30 if metric else 20} {unit}")

  def show_event(self):
    super().show_event()
    self._map_mode.refresh()
    self._map_offset.refresh()
    self._refresh_units()
    self._map_lookahead.refresh()
    for toggle in self._toggles:
      toggle.refresh()
    self._map_db_status.set_value(installed_db_summary())
    self._map_rings.set_value(installed_ring_summary())
    self._map_revision.set_value(installed_revision_summary())
    self._weights_status.set_value(install_status_summary())


MapSpeedLimitLayoutMici = SpeedLimitsSignsLayoutMici


def open_map_speed_limit_menu(page: SpeedLimitsSignsLayoutMici | None = None) -> SpeedLimitsSignsLayoutMici:
  panel = page or SpeedLimitsSignsLayoutMici()
  gui_app.push_widget(panel)
  return panel
