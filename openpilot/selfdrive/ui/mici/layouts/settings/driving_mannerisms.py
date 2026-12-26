"""mici EV Driving submenus: Speed & Following, Steering, and Alerts & Display."""
from openpilot.common.params import Params
from openpilot.selfdrive.nap import speed_units
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.widgets.scroller import NavScroller
from openpilot.selfdrive.ui.mici.widgets.big_multi_value_param import BigMultiValueParamToggle
from openpilot.selfdrive.ui.mici.widgets.button import BigParamControl
from openpilot.selfdrive.controls.lib.hypermile import apply_hypermile_toggle
from openpilot.selfdrive.ev.settings_backup import (
  save_ev_settings_backup,
  sync_ev_one_pedal_mirror,
)
from openpilot.selfdrive.ui.layouts.settings.nap_content import (
  FOLLOW_DISTANCE_DEFAULT,
  FOLLOW_DISTANCE_LABELS,
  FOLLOW_DISTANCE_VALUES,
  MAP_SPEED_ACCEL, MAP_SPEED_ACCEL_DEFAULT, MAP_SPEED_ACCEL_LABELS,
  NAP_CONE_LINE_HOLD,
  NAP_OBSTACLE_CHIME,
  NAP_STOPLIGHT_CHIME,
  NAP_QUIET_CHIMES,
  NAP_QUIET_CHIMES_LEVEL,
  QUIET_CHIMES_LEVEL_DEFAULT,
  QUIET_CHIMES_LEVEL_LABELS,
  NAP_SCREEN_MUTING,
  NAP_MODEL_SPEED,
  NAP_DRIVER_LAT_HANDOFF,
  EV_LAT_HANDOFF_MODE,
  LAT_HANDOFF_MODE_DEFAULT,
  LAT_HANDOFF_MODE_LABELS,
  NAP_LOW_VIS_BACKOFF,
  NAP_FOLLOW_DISTANCE_CITY,
  NAP_FOLLOW_DISTANCE_HWY,
  NAP_HYPERMILE,
  NAP_HYPERMILE_HILL_CLIMB,
  NAP_HYPERMILE_STEP_DOWN,
  NAP_GAP_LOCK,
  EV_COOP_BRAKING,
  EV_UPHILL_ROLLBACK_HOLD,
  NAP_ONE_PEDAL_LONG,
)
from openpilot.selfdrive.ui.layouts.settings.nap_lateral import (
  NAP_ROUNDABOUT_ASSIST, NAP_ROUNDABOUT_CAP20, NAP_ROUNDABOUT_TEMPLATE,
)


class SpeedFollowingLayoutMici(NavScroller):
  def __init__(self):
    super().__init__()
    self._params = Params()

    def on_hypermile(checked):
      apply_hypermile_toggle(self._params, bool(checked))
      save_ev_settings_backup(self._params)
      self._accel.refresh()

    def on_one_pedal(_checked):
      sync_ev_one_pedal_mirror(self._params)
      save_ev_settings_backup(self._params)

    def on_save(_checked=None):
      save_ev_settings_backup(self._params)

    self._accel = BigMultiValueParamToggle(
      "acceleration",
      "EVMapSpeedAccel",
      values=list(MAP_SPEED_ACCEL),
      labels=MAP_SPEED_ACCEL_LABELS,
      default_value=MAP_SPEED_ACCEL_DEFAULT,
      toggle_callback=on_save,
    )

    adaptive_accel = BigParamControl("adaptive accel", "EVAdaptiveAccel", toggle_callback=on_save)
    adaptive_accel.set_value("Softer near a lead")

    self._follow_distance_city = BigMultiValueParamToggle(
      "city follow distance",
      NAP_FOLLOW_DISTANCE_CITY,
      values=FOLLOW_DISTANCE_VALUES,
      labels=FOLLOW_DISTANCE_LABELS,
      default_value=FOLLOW_DISTANCE_DEFAULT,
      toggle_callback=on_save,
    )

    self._follow_distance_hwy = BigMultiValueParamToggle(
      "highway follow distance",
      NAP_FOLLOW_DISTANCE_HWY,
      values=FOLLOW_DISTANCE_VALUES,
      labels=FOLLOW_DISTANCE_LABELS,
      default_value=FOLLOW_DISTANCE_DEFAULT,
      toggle_callback=on_save,
    )

    one_pedal = BigParamControl("one-pedal long", NAP_ONE_PEDAL_LONG, toggle_callback=on_one_pedal)
    one_pedal.set_value("On default — gas pause stays until SET")

    coop_braking = BigParamControl("co-op braking", EV_COOP_BRAKING, toggle_callback=on_save)
    coop_braking.set_value("On default — brake while slowing pauses, release resumes")

    uphill_hold = BigParamControl("uphill rollback hold", EV_UPHILL_ROLLBACK_HOLD, toggle_callback=on_save)
    uphill_hold.set_value("Off default (Alpha) — gentle uphill hold behind stopped car")

    gap_lock = BigParamControl("gap lock", NAP_GAP_LOCK, toggle_callback=on_save)
    gap_lock.set_value("On default — 2 s engage hold keeps radar meters")

    model_speed = BigParamControl("model speed", NAP_MODEL_SPEED, toggle_callback=on_save)
    model_speed.set_value("On — Pre-AP: model eases for lights, signs, bends")

    hypermile = BigParamControl("hypermile", NAP_HYPERMILE, toggle_callback=on_hypermile)
    hypermile.set_value("Off default — early light eco, not max regen")

    step_down = BigParamControl("step down speed", NAP_HYPERMILE_STEP_DOWN, toggle_callback=on_save)
    step_down.set_value("Off — scaled drop, −15 at 80 when On")
    step_down.set_visible(lambda: self._params.get_bool(NAP_HYPERMILE))

    hill_climb = BigParamControl("hill climb", NAP_HYPERMILE_HILL_CLIMB, toggle_callback=on_save)
    hill_climb.set_value("On — grade hold on climbs; light crest ease")
    hill_climb.set_visible(lambda: self._params.get_bool(NAP_HYPERMILE))

    self._toggles = (adaptive_accel, one_pedal, coop_braking, uphill_hold, gap_lock, model_speed, hypermile, step_down, hill_climb)
    self._scroller.add_widgets([
      self._accel,
      adaptive_accel,
      self._follow_distance_city,
      self._follow_distance_hwy,
      one_pedal,
      coop_braking,
      uphill_hold,
      gap_lock,
      model_speed,
      hypermile,
      step_down,
      hill_climb,
    ])

  def show_event(self):
    super().show_event()
    from openpilot.selfdrive.controls.lib.follow_distance import migrate_follow_distance_params
    migrate_follow_distance_params(self._params)
    self._accel.refresh()
    self._follow_distance_city._load_value()
    self._follow_distance_hwy._load_value()
    for toggle in self._toggles:
      toggle.refresh()


class SteeringLayoutMici(NavScroller):
  def __init__(self):
    super().__init__()
    self._params = Params()

    def on_save(_checked=None):
      save_ev_settings_backup(self._params)

    lat_handoff = BigParamControl("soft lateral handoff", NAP_DRIVER_LAT_HANDOFF, toggle_callback=on_save)
    lat_handoff.set_value("On — free-wheel yield; Off if false-yield")

    lat_handoff_mode = BigMultiValueParamToggle(
      "handoff style",
      EV_LAT_HANDOFF_MODE,
      values=list(range(len(LAT_HANDOFF_MODE_LABELS))),
      labels=[s.lower() for s in LAT_HANDOFF_MODE_LABELS],
      default_value=LAT_HANDOFF_MODE_DEFAULT,
      toggle_callback=on_save,
    )

    low_vis = BigParamControl("low visibility back-off", NAP_LOW_VIS_BACKOFF, toggle_callback=on_save)
    low_vis.set_value("On — ease lateral and show Low visibility")

    cone_hold = BigParamControl("hold my line near cones", NAP_CONE_LINE_HOLD, toggle_callback=on_save)
    cone_hold.set_value("On — keep your line after a push past cones")

    roundabout = BigParamControl("roundabout steering", NAP_ROUNDABOUT_ASSIST, toggle_callback=on_save)
    roundabout.set_value("Off — GPS blend on a mapped ring")

    rb_template = BigParamControl("roundabout template", NAP_ROUNDABOUT_TEMPLATE, toggle_callback=on_save)
    rb_template.set_value("On — your line on a mapped ring")

    self._rb_cap20 = rb_cap20 = BigParamControl("roundabout 20 mph cap", NAP_ROUNDABOUT_CAP20, toggle_callback=on_save)
    rb_cap20.set_value("On — 4.0 m/s² on the ring, ≤ 21 mph")

    self._toggles = (lat_handoff, lat_handoff_mode, low_vis, cone_hold, roundabout, rb_template, rb_cap20)
    self._scroller.add_widgets(list(self._toggles))

  def show_event(self):
    super().show_event()
    for toggle in self._toggles:
      toggle.refresh()
    metric = speed_units.ui_metric()
    self._rb_cap20.set_text("roundabout 30 km/h cap" if metric else "roundabout 20 mph cap")
    self._rb_cap20.set_value("On — 4.0 m/s² on the ring, ≤ 34 km/h" if metric else "On — 4.0 m/s² on the ring, ≤ 21 mph")


class AlertsDisplayLayoutMici(NavScroller):
  def __init__(self):
    super().__init__()
    self._params = Params()

    def on_save(_checked=None):
      save_ev_settings_backup(self._params)

    obstacle_chime = BigParamControl("live object detection chime", NAP_OBSTACLE_CHIME, toggle_callback=on_save)
    obstacle_chime.set_value("On — solid objects in the lane; animals or people near the road")

    stoplight_chime = BigParamControl("green light chime", NAP_STOPLIGHT_CHIME, toggle_callback=on_save)
    stoplight_chime.set_value("On — ding when the red turns green while stopped")

    quiet_chimes = BigParamControl("quiet chimes", NAP_QUIET_CHIMES, toggle_callback=on_save)
    quiet_chimes.set_value("On — everyday chimes quieter; Take Control and collision stay loud")

    quiet_chimes_level = BigMultiValueParamToggle(
      "quiet chimes volume",
      NAP_QUIET_CHIMES_LEVEL,
      values=list(range(len(QUIET_CHIMES_LEVEL_LABELS))),
      labels=list(QUIET_CHIMES_LEVEL_LABELS),
      default_value=QUIET_CHIMES_LEVEL_DEFAULT,
      toggle_callback=on_save,
    )
    quiet_chimes_level.set_visible(lambda: self._params.get_bool(NAP_QUIET_CHIMES))

    screen_muting = BigParamControl("screen muting", NAP_SCREEN_MUTING, toggle_callback=on_save)
    screen_muting.set_value("On — dark screen while driving; tap to wake 40 s")

    self._toggles = (obstacle_chime, stoplight_chime, quiet_chimes, quiet_chimes_level, screen_muting)
    self._scroller.add_widgets(list(self._toggles))

  def show_event(self):
    super().show_event()
    for toggle in self._toggles:
      toggle.refresh()


DrivingMannerismsLayoutMici = SpeedFollowingLayoutMici


def open_driving_mannerisms_menu(page: SpeedFollowingLayoutMici | None = None) -> SpeedFollowingLayoutMici:
  panel = page or SpeedFollowingLayoutMici()
  gui_app.push_widget(panel)
  return panel
