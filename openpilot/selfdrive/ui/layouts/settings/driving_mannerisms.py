"""TICI EV Driving submenus: Speed & Following, Steering, and Alerts & Display."""
from openpilot.common.params import Params
from openpilot.selfdrive.nap import speed_units
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.list_view import toggle_item, multiple_button_item, button_item
from openpilot.system.ui.widgets.scroller_tici import Scroller
from openpilot.selfdrive.controls.lib.hypermile import apply_hypermile_toggle
from openpilot.selfdrive.ev.settings_backup import (
  save_ev_settings_backup,
  sync_ev_one_pedal_mirror,
)
from openpilot.selfdrive.ui.layouts.settings.nap_content import (
  ADAPTIVE_ACCEL_DESCRIPTION,
  CONE_LINE_HOLD_DESCRIPTION,
  OBSTACLE_CHIME_DESCRIPTION,
  STOPLIGHT_CHIME_DESCRIPTION,
  QUIET_CHIMES_DESCRIPTION,
  QUIET_CHIMES_LEVEL_DEFAULT,
  QUIET_CHIMES_LEVEL_DESCRIPTION,
  QUIET_CHIMES_LEVEL_LABELS,
  SCREEN_MUTING_DESCRIPTION,
  DRIVER_LAT_HANDOFF_DESCRIPTION,
  LOW_VIS_BACKOFF_DESCRIPTION,
  FOLLOW_DISTANCE_CITY_DESCRIPTION,
  FOLLOW_DISTANCE_HWY_DESCRIPTION,
  HYPERMILE_DESCRIPTION,
  HYPERMILE_HILL_CLIMB_DESCRIPTION,
  HYPERMILE_STEP_DOWN_DESCRIPTION,
  MAP_SPEED_ACCEL, MAP_SPEED_ACCEL_DEFAULT, MAP_SPEED_ACCEL_DESCRIPTION,
  MAP_SPEED_ACCEL_LABELS,
  NAP_CONE_LINE_HOLD,
  NAP_OBSTACLE_CHIME,
  NAP_STOPLIGHT_CHIME,
  NAP_QUIET_CHIMES,
  NAP_QUIET_CHIMES_LEVEL,
  NAP_SCREEN_MUTING,
  NAP_MODEL_SPEED,
  MODEL_SPEED_DESCRIPTION,
  NAP_DRIVER_LAT_HANDOFF,
  EV_LAT_HANDOFF_MODE,
  LAT_HANDOFF_MODE_DEFAULT,
  LAT_HANDOFF_MODE_LABELS,
  LAT_HANDOFF_MODE_DESCRIPTION,
  NAP_LOW_VIS_BACKOFF,
  NAP_HYPERMILE,
  NAP_HYPERMILE_HILL_CLIMB,
  NAP_HYPERMILE_STEP_DOWN,
  NAP_GAP_LOCK,
  EV_COOP_BRAKING,
  EV_UPHILL_ROLLBACK_HOLD,
  NAP_ONE_PEDAL_LONG,
  GAP_LOCK_DESCRIPTION,
  COOP_BRAKING_DESCRIPTION,
  UPHILL_ROLLBACK_HOLD_DESCRIPTION,
  ONE_PEDAL_LONG_DESCRIPTION,
)
from openpilot.selfdrive.ui.layouts.settings.nap_lateral import (
  NAP_ROUNDABOUT_ASSIST, ROUNDABOUT_ASSIST_DESCRIPTION,
  NAP_ROUNDABOUT_TEMPLATE, ROUNDABOUT_TEMPLATE_DESCRIPTION,
  NAP_ROUNDABOUT_CAP20, ROUNDABOUT_CAP20_DESCRIPTION,
)


class SpeedFollowingLayout(Widget):
  """EV submenu: Speed & Following controls."""

  def __init__(self, on_back):
    super().__init__()
    self._params = Params()
    self._on_back = on_back
    self._build_items()
    self._scroller = Scroller(self._all_items, line_separator=True, spacing=0)

  def _build_items(self):
    self._all_items = []
    self._all_items.append(button_item(
      "Back To",
      "EV",
      description="Return to Endless Voyage settings.",
      callback=self._on_back,
    ))

    accel = int(self._params.get("EVMapSpeedAccel", return_default=True) or MAP_SPEED_ACCEL_DEFAULT)
    self._accel_buttons = multiple_button_item(
      "Acceleration",
      MAP_SPEED_ACCEL_DESCRIPTION,
      buttons=MAP_SPEED_ACCEL_LABELS,
      button_width=72,
      selected_index=self._accel_index(accel),
      callback=self._on_accel,
    )
    self._all_items.append(self._accel_buttons)

    self._adaptive_accel = toggle_item(
      "Adaptive Accel",
      description=ADAPTIVE_ACCEL_DESCRIPTION,
      initial_state=self._params.get_bool("EVAdaptiveAccel"),
      callback=self._on_adaptive_accel,
    )
    self._all_items.append(self._adaptive_accel)

    from openpilot.selfdrive.controls.lib.follow_distance import migrate_follow_distance_params
    migrate_follow_distance_params(self._params)
    city = self._params.get("EVFollowDistanceCity", return_default=True)
    hwy = self._params.get("EVFollowDistanceHwy", return_default=True)
    self._follow_city_buttons = multiple_button_item(
      "City Follow Distance",
      FOLLOW_DISTANCE_CITY_DESCRIPTION,
      buttons=["1", "2", "3", "4", "5", "6", "7"],
      button_width=80,
      selected_index=max(0, min(6, city - 1)),
      callback=self._on_follow_distance_city,
    )
    self._all_items.append(self._follow_city_buttons)

    self._follow_hwy_buttons = multiple_button_item(
      "Highway Follow Distance",
      FOLLOW_DISTANCE_HWY_DESCRIPTION,
      buttons=["1", "2", "3", "4", "5", "6", "7"],
      button_width=80,
      selected_index=max(0, min(6, hwy - 1)),
      callback=self._on_follow_distance_hwy,
    )
    self._all_items.append(self._follow_hwy_buttons)

    self._one_pedal = toggle_item(
      "One-Pedal Long",
      description=ONE_PEDAL_LONG_DESCRIPTION,
      initial_state=self._params.get_bool(NAP_ONE_PEDAL_LONG),
      callback=self._on_one_pedal,
    )
    self._all_items.append(self._one_pedal)

    self._coop_braking = toggle_item(
      "Co-op Braking",
      description=COOP_BRAKING_DESCRIPTION,
      initial_state=self._params.get_bool(EV_COOP_BRAKING),
      callback=self._on_coop_braking,
    )
    self._all_items.append(self._coop_braking)

    self._uphill_rollback_hold = toggle_item(
      "Uphill Rollback Hold (Alpha)",
      description=UPHILL_ROLLBACK_HOLD_DESCRIPTION,
      initial_state=self._params.get_bool(EV_UPHILL_ROLLBACK_HOLD),
      callback=self._on_uphill_rollback_hold,
    )
    self._all_items.append(self._uphill_rollback_hold)

    self._gap_lock = toggle_item(
      "Gap lock",
      description=GAP_LOCK_DESCRIPTION,
      initial_state=self._gap_lock_on(),
      callback=self._on_gap_lock,
    )
    self._all_items.append(self._gap_lock)

    self._model_speed = toggle_item(
      "Model speed (Pre-AP)",
      description=MODEL_SPEED_DESCRIPTION,
      initial_state=self._params.get_bool(NAP_MODEL_SPEED),
      callback=self._on_model_speed,
    )
    self._all_items.append(self._model_speed)

    self._hypermile = toggle_item(
      "Hypermile",
      description=HYPERMILE_DESCRIPTION,
      initial_state=self._params.get_bool(NAP_HYPERMILE),
      callback=self._on_hypermile,
    )
    self._all_items.append(self._hypermile)

    self._step_down = toggle_item(
      "Step Down Speed",
      description=HYPERMILE_STEP_DOWN_DESCRIPTION,
      initial_state=self._params.get_bool(NAP_HYPERMILE_STEP_DOWN),
      callback=self._on_step_down,
    )
    self._all_items.append(self._step_down)

    self._hill_climb = toggle_item(
      "Hill Climb",
      description=HYPERMILE_HILL_CLIMB_DESCRIPTION,
      initial_state=self._params.get_bool(NAP_HYPERMILE_HILL_CLIMB),
      callback=self._on_hill_climb,
    )
    self._all_items.append(self._hill_climb)

  def _on_hypermile(self, state):
    apply_hypermile_toggle(self._params, bool(state))
    save_ev_settings_backup(self._params)
    self.refresh()

  def _on_step_down(self, state):
    self._params.put_bool(NAP_HYPERMILE_STEP_DOWN, state)
    save_ev_settings_backup(self._params)

  def _on_hill_climb(self, state):
    self._params.put_bool(NAP_HYPERMILE_HILL_CLIMB, state)
    save_ev_settings_backup(self._params)

  def _on_adaptive_accel(self, state):
    self._params.put_bool("EVAdaptiveAccel", state)
    save_ev_settings_backup(self._params)

  def _accel_index(self, value: int) -> int:
    if value in MAP_SPEED_ACCEL:
      return MAP_SPEED_ACCEL.index(value)
    return MAP_SPEED_ACCEL.index(MAP_SPEED_ACCEL_DEFAULT)

  def _on_accel(self, index: int):
    self._params.put("EVMapSpeedAccel", MAP_SPEED_ACCEL[index])
    save_ev_settings_backup(self._params)

  def _on_follow_distance_city(self, index: int):
    self._params.put("EVFollowDistanceCity", index + 1)
    save_ev_settings_backup(self._params)

  def _on_follow_distance_hwy(self, index: int):
    self._params.put("EVFollowDistanceHwy", index + 1)
    save_ev_settings_backup(self._params)

  def _on_model_speed(self, state):
    self._params.put_bool(NAP_MODEL_SPEED, state)
    save_ev_settings_backup(self._params)

  def _gap_lock_on(self) -> bool:
    try:
      return self._params.get_bool(NAP_GAP_LOCK) is True
    except Exception:
      return True

  def _on_gap_lock(self, state):
    try:
      self._params.put_bool(NAP_GAP_LOCK, state)
      save_ev_settings_backup(self._params)
    except Exception:
      pass

  def _on_coop_braking(self, state):
    self._params.put_bool(EV_COOP_BRAKING, state)
    save_ev_settings_backup(self._params)

  def _on_uphill_rollback_hold(self, state):
    self._params.put_bool(EV_UPHILL_ROLLBACK_HOLD, state)
    save_ev_settings_backup(self._params)

  def _on_one_pedal(self, state):
    self._params.put_bool(NAP_ONE_PEDAL_LONG, state)
    sync_ev_one_pedal_mirror(self._params)
    save_ev_settings_backup(self._params)

  def refresh(self):
    hypermile_on = self._params.get_bool(NAP_HYPERMILE)
    self._hypermile.action_item.set_state(hypermile_on)
    self._step_down.action_item.set_state(self._params.get_bool(NAP_HYPERMILE_STEP_DOWN))
    self._step_down.set_visible(hypermile_on)
    self._hill_climb.action_item.set_state(self._params.get_bool(NAP_HYPERMILE_HILL_CLIMB))
    self._hill_climb.set_visible(hypermile_on)
    self._uphill_rollback_hold.action_item.set_state(self._params.get_bool(EV_UPHILL_ROLLBACK_HOLD))
    self._adaptive_accel.action_item.set_state(self._params.get_bool("EVAdaptiveAccel"))
    accel = int(self._params.get("EVMapSpeedAccel", return_default=True) or MAP_SPEED_ACCEL_DEFAULT)
    self._accel_buttons.action_item.set_selected_button(self._accel_index(accel))
    city = self._params.get("EVFollowDistanceCity", return_default=True)
    hwy = self._params.get("EVFollowDistanceHwy", return_default=True)
    self._follow_city_buttons.action_item.set_selected_button(max(0, min(6, city - 1)))
    self._follow_hwy_buttons.action_item.set_selected_button(max(0, min(6, hwy - 1)))
    self._model_speed.action_item.set_state(self._params.get_bool(NAP_MODEL_SPEED))
    self._one_pedal.action_item.set_state(self._params.get_bool(NAP_ONE_PEDAL_LONG))
    self._gap_lock.action_item.set_state(self._gap_lock_on())

  def show_event(self):
    self._scroller.show_event()
    self.refresh()

  def _render(self, rect):
    self._scroller.render(rect)


class SteeringLayout(Widget):
  """EV submenu: Steering controls."""

  def __init__(self, on_back):
    super().__init__()
    self._params = Params()
    self._on_back = on_back
    self._build_items()
    self._scroller = Scroller(self._all_items, line_separator=True, spacing=0)

  def _build_items(self):
    self._all_items = []
    self._all_items.append(button_item(
      "Back To",
      "EV",
      description="Return to Endless Voyage settings.",
      callback=self._on_back,
    ))

    self._lat_handoff = toggle_item(
      "Soft Lateral Handoff",
      description=DRIVER_LAT_HANDOFF_DESCRIPTION,
      initial_state=self._params.get_bool(NAP_DRIVER_LAT_HANDOFF),
      callback=self._on_lat_handoff,
    )
    self._all_items.append(self._lat_handoff)

    self._lat_handoff_mode = multiple_button_item(
      "Handoff Style",
      LAT_HANDOFF_MODE_DESCRIPTION,
      buttons=LAT_HANDOFF_MODE_LABELS,
      button_width=150,
      selected_index=self._lat_handoff_mode_index(),
      callback=self._on_lat_handoff_mode,
    )
    self._all_items.append(self._lat_handoff_mode)

    self._low_vis = toggle_item(
      "Low Visibility Back-off",
      description=LOW_VIS_BACKOFF_DESCRIPTION,
      initial_state=self._params.get_bool(NAP_LOW_VIS_BACKOFF),
      callback=self._on_low_vis,
    )
    self._all_items.append(self._low_vis)

    self._cone_hold = toggle_item(
      "Hold my line near cones",
      description=CONE_LINE_HOLD_DESCRIPTION,
      initial_state=self._params.get_bool(NAP_CONE_LINE_HOLD),
      callback=self._on_cone_hold,
    )
    self._all_items.append(self._cone_hold)

    self._rb_assist = toggle_item(
      "Roundabout Steering Assist",
      description=ROUNDABOUT_ASSIST_DESCRIPTION,
      initial_state=self._params.get_bool(NAP_ROUNDABOUT_ASSIST),
      callback=self._on_rb_assist,
    )
    self._all_items.append(self._rb_assist)

    self._rb_template = toggle_item(
      "Roundabout Template Steering",
      description=ROUNDABOUT_TEMPLATE_DESCRIPTION,
      initial_state=self._params.get_bool(NAP_ROUNDABOUT_TEMPLATE),
      callback=self._on_rb_template,
    )
    self._all_items.append(self._rb_template)

    self._rb_cap20 = toggle_item(
      speed_units.units_text("Roundabout 20 mph Cap", "Roundabout 30 km/h Cap"),
      description=ROUNDABOUT_CAP20_DESCRIPTION,
      initial_state=self._params.get_bool(NAP_ROUNDABOUT_CAP20),
      callback=self._on_rb_cap20,
    )
    self._all_items.append(self._rb_cap20)

  def _on_lat_handoff(self, state):
    self._params.put_bool(NAP_DRIVER_LAT_HANDOFF, state)
    save_ev_settings_backup(self._params)

  def _lat_handoff_mode_index(self) -> int:
    try:
      mode = int(self._params.get(EV_LAT_HANDOFF_MODE, return_default=True))
    except (TypeError, ValueError):
      return LAT_HANDOFF_MODE_DEFAULT
    if 0 <= mode < len(LAT_HANDOFF_MODE_LABELS):
      return mode
    return LAT_HANDOFF_MODE_DEFAULT

  def _on_lat_handoff_mode(self, index: int):
    self._params.put(EV_LAT_HANDOFF_MODE, int(index))
    save_ev_settings_backup(self._params)

  def _on_low_vis(self, state):
    self._params.put_bool(NAP_LOW_VIS_BACKOFF, state)
    save_ev_settings_backup(self._params)

  def _on_cone_hold(self, state):
    self._params.put_bool(NAP_CONE_LINE_HOLD, state)
    save_ev_settings_backup(self._params)

  def _on_rb_assist(self, state):
    self._params.put_bool(NAP_ROUNDABOUT_ASSIST, state)
    save_ev_settings_backup(self._params)

  def _on_rb_template(self, state):
    self._params.put_bool(NAP_ROUNDABOUT_TEMPLATE, state)
    save_ev_settings_backup(self._params)

  def _on_rb_cap20(self, state):
    self._params.put_bool(NAP_ROUNDABOUT_CAP20, state)
    save_ev_settings_backup(self._params)

  def refresh(self):
    self._lat_handoff.action_item.set_state(self._params.get_bool(NAP_DRIVER_LAT_HANDOFF))
    self._lat_handoff_mode.action_item.set_selected_button(self._lat_handoff_mode_index())
    self._low_vis.action_item.set_state(self._params.get_bool(NAP_LOW_VIS_BACKOFF))
    self._cone_hold.action_item.set_state(self._params.get_bool(NAP_CONE_LINE_HOLD))
    self._rb_assist.action_item.set_state(self._params.get_bool(NAP_ROUNDABOUT_ASSIST))
    self._rb_template.action_item.set_state(self._params.get_bool(NAP_ROUNDABOUT_TEMPLATE))
    self._rb_cap20.action_item.set_state(self._params.get_bool(NAP_ROUNDABOUT_CAP20))

  def show_event(self):
    self._scroller.show_event()
    self.refresh()

  def _render(self, rect):
    self._scroller.render(rect)


class AlertsDisplayLayout(Widget):
  """EV submenu: Alerts & Display controls."""

  def __init__(self, on_back):
    super().__init__()
    self._params = Params()
    self._on_back = on_back
    self._build_items()
    self._scroller = Scroller(self._all_items, line_separator=True, spacing=0)

  def _build_items(self):
    self._all_items = []
    self._all_items.append(button_item(
      "Back To",
      "EV",
      description="Return to Endless Voyage settings.",
      callback=self._on_back,
    ))

    self._obstacle_chime = toggle_item(
      "Live object detection chime",
      description=OBSTACLE_CHIME_DESCRIPTION,
      initial_state=self._params.get_bool(NAP_OBSTACLE_CHIME),
      callback=self._on_obstacle_chime,
    )
    self._all_items.append(self._obstacle_chime)

    self._stoplight_chime = toggle_item(
      "Green light chime",
      description=STOPLIGHT_CHIME_DESCRIPTION,
      initial_state=self._params.get_bool(NAP_STOPLIGHT_CHIME),
      callback=self._on_stoplight_chime,
    )
    self._all_items.append(self._stoplight_chime)

    self._quiet_chimes = toggle_item(
      "Quiet Chimes",
      description=QUIET_CHIMES_DESCRIPTION,
      initial_state=self._params.get_bool(NAP_QUIET_CHIMES),
      callback=self._on_quiet_chimes,
    )
    self._all_items.append(self._quiet_chimes)

    self._quiet_chimes_level = multiple_button_item(
      "Quiet Chimes Volume",
      QUIET_CHIMES_LEVEL_DESCRIPTION,
      buttons=QUIET_CHIMES_LEVEL_LABELS,
      button_width=150,
      selected_index=self._quiet_chimes_level_index(),
      callback=self._on_quiet_chimes_level,
    )
    self._quiet_chimes_level.set_visible(lambda: self._params.get_bool(NAP_QUIET_CHIMES))
    self._all_items.append(self._quiet_chimes_level)

    self._screen_muting = toggle_item(
      "Screen Muting",
      description=SCREEN_MUTING_DESCRIPTION,
      initial_state=self._params.get_bool(NAP_SCREEN_MUTING),
      callback=self._on_screen_muting,
    )
    self._all_items.append(self._screen_muting)

  def _on_obstacle_chime(self, state):
    self._params.put_bool(NAP_OBSTACLE_CHIME, state)
    save_ev_settings_backup(self._params)

  def _on_stoplight_chime(self, state):
    self._params.put_bool(NAP_STOPLIGHT_CHIME, state)
    save_ev_settings_backup(self._params)

  def _on_quiet_chimes(self, state):
    self._params.put_bool(NAP_QUIET_CHIMES, state)
    save_ev_settings_backup(self._params)

  def _quiet_chimes_level_index(self) -> int:
    try:
      level = int(self._params.get(NAP_QUIET_CHIMES_LEVEL, return_default=True))
    except (TypeError, ValueError):
      return QUIET_CHIMES_LEVEL_DEFAULT
    if 0 <= level < len(QUIET_CHIMES_LEVEL_LABELS):
      return level
    return QUIET_CHIMES_LEVEL_DEFAULT

  def _on_quiet_chimes_level(self, index: int):
    self._params.put(NAP_QUIET_CHIMES_LEVEL, int(index))
    save_ev_settings_backup(self._params)

  def _on_screen_muting(self, state):
    self._params.put_bool(NAP_SCREEN_MUTING, state)
    save_ev_settings_backup(self._params)

  def refresh(self):
    self._obstacle_chime.action_item.set_state(self._params.get_bool(NAP_OBSTACLE_CHIME))
    self._stoplight_chime.action_item.set_state(self._params.get_bool(NAP_STOPLIGHT_CHIME))
    self._quiet_chimes.action_item.set_state(self._params.get_bool(NAP_QUIET_CHIMES))
    self._quiet_chimes_level.action_item.set_selected_button(self._quiet_chimes_level_index())
    self._screen_muting.action_item.set_state(self._params.get_bool(NAP_SCREEN_MUTING))

  def show_event(self):
    self._scroller.show_event()
    self.refresh()

  def _render(self, rect):
    self._scroller.render(rect)


# Backwards-compatible alias
DrivingMannerismsLayout = SpeedFollowingLayout
