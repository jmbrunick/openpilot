"""NAP settings panel for the comma 4 / mici UI tree.

Mirrors selfdrive/ui/layouts/settings/nap.py for the BigButton/NavScroller
vocabulary used on the comma 4. The controls are the same ones as the 3X
NAP page, including speed-limit source, emergency disable, and reset.
"""
from openpilot.common.params import Params
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.widgets.scroller import NavScroller
from openpilot.selfdrive.ui.mici.widgets.big_multi_value_param import BigMultiValueParamToggle
from openpilot.selfdrive.ui.mici.widgets.button import BigButton, BigParamControl
from openpilot.selfdrive.ui.mici.widgets.dialog import BigConfirmationDialog, BigDialog, BigInputDialog
from openpilot.selfdrive.ui.mici.layouts.settings.nap_script import launch_script
from openpilot.selfdrive.ui.layouts.settings.nap_content import (
  BACKUP_EPAS_INSTRUCTIONS,
  CALIBRATE_PEDAL_INSTRUCTIONS,
  FLASH_EPAS_INSTRUCTIONS,
  HIGH_LOW_BEAM_LABELS,
  HIGH_LOW_BEAM_VALUES,
  PEDAL_CAN_BUS_VALUES,
  RADAR_OFFSET_MAX,
  RADAR_OFFSET_MIN,
  RESTORE_EPAS_INSTRUCTIONS,
  apply_nap_factory_defaults,
  WIPER_SPEED_LABELS,
  WIPER_SPEED_VALUES,
  WIPER_SENSITIVITY_DEFAULT,
  WIPER_SENSITIVITY_LABELS,
  WIPER_SENSITIVITY_VALUES,
)
from openpilot.selfdrive.ui.mici.layouts.settings.driving_mannerisms import (
  AlertsDisplayLayoutMici,
  SpeedFollowingLayoutMici,
  SteeringLayoutMici,
)
from openpilot.selfdrive.ui.mici.layouts.settings.map_speed import SpeedLimitsSignsLayoutMici
from openpilot.selfdrive.ev.settings_backup import save_ev_settings_backup
# Button value is install_status_summary. weights_status_summary is the weights-only label.
from openpilot.selfdrive.car.tesla.preap_body_controls import (
  NAP_HIGH_LOW_BEAM,
  NAP_WIPER_SENSITIVITY,
  NAP_WIPER_SPEED,
  register_nap_body_params,
)
from openpilot.selfdrive.ui.radar.radar_view import RadarMonitorDialog
from openpilot.selfdrive.ui.ui_state import ui_state
from opendbc.car.tesla.preap.nap_params import NAPParamKeys

register_nap_body_params()


def _reboot_dialog() -> None:
  def confirm():
    Params().put_bool("DoReboot", True)
  icon = gui_app.texture("icons_mici/settings/device/reboot.png", 64, 70)
  gui_app.push_widget(BigConfirmationDialog("slide to\nreboot now", icon, confirm))


def _reboot_on_toggle(_):
  _reboot_dialog()


def _confirm_then_flash(slider_title: str, runner_title: str, instructions: str, module: str):
  """Slide-to-confirm dialog before launching a destructive EPAS script.

  Adds a deliberate gesture before an irreversible firmware operation.
  Read-only operations (extract, calibration, test) skip this.
  """
  def confirm():
    launch_script(runner_title, instructions, module)
  icon = gui_app.texture("icons_mici/buttons/button_circle_red.png", 180, 180)
  gui_app.push_widget(BigConfirmationDialog(slider_title, icon, confirm, red=True))


class RadarSettingsLayoutMici(NavScroller):
  def __init__(self):
    super().__init__()
    self._params = Params()

    radar_enabled = BigParamControl("radar enabled", NAPParamKeys.RADAR_ENABLED,
                                    toggle_callback=_reboot_on_toggle)
    radar_enabled.set_enabled(ui_state.is_offroad)

    ignore_hw_fail = BigParamControl("ignore radar hardware fail", NAPParamKeys.RADAR_IGNORE_HW_FAIL)

    def on_radar_hud(checked):
      ui_state.radar_hud = checked

    radar_hud = BigParamControl("radar HUD", NAPParamKeys.RADAR_HUD, toggle_callback=on_radar_hud)

    radar_offset_btn = BigButton("radar lateral offset", self._radar_offset_label())
    radar_offset_btn.set_click_callback(lambda: self._open_radar_offset_input(radar_offset_btn))

    donor_vin_btn = BigButton("donor radar vin", self._radar_vin_label())
    donor_vin_btn.set_click_callback(lambda: self._open_radar_vin_input(donor_vin_btn))

    read_vin_btn = BigButton("read vin", self._read_vin_label())
    read_vin_btn.set_click_callback(lambda: self._on_read_vin(read_vin_btn))

    radar_position = BigMultiValueParamToggle(
      "donor radar position",
      NAPParamKeys.RADAR_POSITION,
      values=[0, 1, 2],
      labels=["0", "1", "2"],
      default_value=0,
    )

    radar_epas = BigMultiValueParamToggle(
      "donor epas type",
      NAPParamKeys.RADAR_EPAS_TYPE,
      values=[0, 1, 2, 3, 4],
      labels=["0", "1", "2", "3", "4"],
      default_value=0,
    )

    live_radar_btn = BigButton("live radar", "open")
    live_radar_btn.set_click_callback(lambda: gui_app.push_widget(RadarMonitorDialog()))

    self._scroller.add_widgets([
      radar_enabled,
      ignore_hw_fail,
      radar_hud,
      radar_offset_btn,
      donor_vin_btn,
      read_vin_btn,
      radar_position,
      radar_epas,
      live_radar_btn,
    ])

  def _radar_offset_label(self) -> str:
    raw = self._params.get(NAPParamKeys.RADAR_OFFSET, return_default=True)
    try:
      return f"{float(raw or 0):+.2f}m"
    except (TypeError, ValueError):
      return "+0.00m"

  def _radar_vin_label(self) -> str:
    raw = self._params.get(NAPParamKeys.RADAR_DONOR_VIN, return_default=True) or ""
    if isinstance(raw, bytes):
      raw = raw.decode("ascii", errors="ignore")
    vin = "".join(ch for ch in str(raw).upper() if ch.isalnum())
    return vin if len(vin) == 17 else "not set"

  def _read_vin_label(self) -> str:
    return "reading..." if self._params.get_bool(NAPParamKeys.RADAR_READ_VIN) else "read"

  def _open_radar_offset_input(self, btn: BigButton) -> None:
    raw = self._params.get(NAPParamKeys.RADAR_OFFSET, return_default=True)
    try:
      default_text = f"{float(raw or 0):.2f}"
    except (TypeError, ValueError):
      default_text = "0.00"

    def on_confirm(text: str) -> None:
      try:
        v = float(text)
      except (TypeError, ValueError):
        return
      v = max(RADAR_OFFSET_MIN, min(RADAR_OFFSET_MAX, v))
      try:
        self._params.put(NAPParamKeys.RADAR_OFFSET, v)
      except Exception:
        return
      btn.set_value(self._radar_offset_label())

    gui_app.push_widget(BigInputDialog(
      f"radar offset (m, {RADAR_OFFSET_MIN} to {RADAR_OFFSET_MAX})",
      default_text=default_text,
      confirm_callback=on_confirm,
    ))

  def _open_radar_vin_input(self, btn: BigButton) -> None:
    current = self._radar_vin_label()

    def on_confirm(text: str) -> None:
      vin = "".join(ch for ch in (text or "").upper() if ch.isalnum())
      try:
        self._params.put(NAPParamKeys.RADAR_DONOR_VIN, vin if len(vin) == 17 else "")
      except Exception:
        return
      btn.set_value(self._radar_vin_label())

    gui_app.push_widget(BigInputDialog(
      "donor radar vin",
      default_text="" if current == "not set" else current,
      minimum_length=0,
      confirm_callback=on_confirm,
    ))

  def _on_read_vin(self, btn: BigButton) -> None:
    if ui_state.engaged:
      gui_app.push_widget(BigDialog("disengage first", "VIN read is blocked while engaged."))
      return

    def confirm():
      self._params.put_bool(NAPParamKeys.RADAR_READ_VIN, True)
      btn.set_value(self._read_vin_label())

    icon = gui_app.texture("icons_mici/buttons/button_circle_red.png", 180, 180)
    gui_app.push_widget(BigConfirmationDialog("slide to\nread vin", icon, confirm))


class NAPLayoutMici(NavScroller):
  def __init__(self):
    super().__init__()
    self._params = Params()
    self._params.put_bool(NAPParamKeys.FORCE_PRE_AP, True)

    def on_save(_checked=None):
      save_ev_settings_backup(self._params)

    # ── Driving submenus ─────────────────────────────
    self._speed_following_page = SpeedFollowingLayoutMici()
    speed_following_btn = BigButton("speed & following", "open")
    speed_following_btn.set_click_callback(lambda: gui_app.push_widget(self._speed_following_page))

    self._steering_page = SteeringLayoutMici()
    steering_btn = BigButton("steering", "open")
    steering_btn.set_click_callback(lambda: gui_app.push_widget(self._steering_page))

    self._alerts_display_page = AlertsDisplayLayoutMici()
    alerts_display_btn = BigButton("alerts & display", "open")
    alerts_display_btn.set_click_callback(lambda: gui_app.push_widget(self._alerts_display_page))

    # ── Speed Limits & Signs ─────────────────────────
    self._speed_limits_page = SpeedLimitsSignsLayoutMici()
    speed_limits_btn = BigButton("speed limits & signs", "open")
    speed_limits_btn.set_click_callback(lambda: gui_app.push_widget(self._speed_limits_page))

    # ── Hardware & Car Setup ─────────────────────────
    def on_pedal_toggle(checked):
      save_ev_settings_backup(self._params)
      _reboot_on_toggle(checked)

    pedal_enabled = BigParamControl("pedal interceptor", NAPParamKeys.PEDAL_ENABLED,
                                    toggle_callback=on_pedal_toggle)
    pedal_enabled.set_enabled(ui_state.is_offroad)

    pedal_can_bus = BigMultiValueParamToggle(
      "pedal can bus",
      NAPParamKeys.PEDAL_CAN_BUS,
      values=PEDAL_CAN_BUS_VALUES,
      labels=["bus 0", "bus 2"],
      default_value=2,
      toggle_callback=on_pedal_toggle,
    )
    pedal_can_bus.set_enabled(ui_state.is_offroad)

    pedal_calib_status = BigButton(
      "pedal calibration",
      "calibrated" if self._params.get_bool(NAPParamKeys.PEDAL_CALIB_DONE) else "not calibrated",
    )

    calibrate_pedal_btn = BigButton("calibrate pedal", "start")
    calibrate_pedal_btn.set_click_callback(
      lambda: launch_script("Pedal Calibration", CALIBRATE_PEDAL_INSTRUCTIONS,
                            "scripts.nap.calibrate_pedal"))
    calibrate_pedal_btn.set_enabled(ui_state.is_offroad)

    radar_settings_btn = BigButton("radar settings", "open")
    radar_settings_btn.set_click_callback(lambda: gui_app.push_widget(RadarSettingsLayoutMici()))

    force_pre_ap = BigParamControl("force pre-ap mode", NAPParamKeys.FORCE_PRE_AP)
    force_pre_ap.set_enabled(False)

    # ── Car ──────────────────────────────────────────
    wiper_control = BigMultiValueParamToggle(
      "wiper control",
      NAP_WIPER_SPEED,
      values=WIPER_SPEED_VALUES,
      labels=WIPER_SPEED_LABELS,
      default_value=0,
      toggle_callback=on_save,
    )

    wiper_sensitivity = BigMultiValueParamToggle(
      "wiper sensitivity",
      NAP_WIPER_SENSITIVITY,
      values=WIPER_SENSITIVITY_VALUES,
      labels=WIPER_SENSITIVITY_LABELS,
      default_value=WIPER_SENSITIVITY_DEFAULT,
      toggle_callback=on_save,
    )

    high_low_beam = BigMultiValueParamToggle(
      "high / low beam",
      NAP_HIGH_LOW_BEAM,
      values=HIGH_LOW_BEAM_VALUES,
      labels=HIGH_LOW_BEAM_LABELS,
      default_value=0,
      toggle_callback=on_save,
    )

    # ── Actions ──────────────────────────────────────
    backup_epas_btn = BigButton("backup epas", "extract")
    backup_epas_btn.set_click_callback(
      lambda: launch_script("Backup EPAS Firmware", BACKUP_EPAS_INSTRUCTIONS,
                            "scripts.nap.extract_epas"))
    backup_epas_btn.set_enabled(ui_state.is_offroad)

    flash_epas_btn = BigButton("flash epas", "flash")
    flash_epas_btn.set_click_callback(
      lambda: _confirm_then_flash(
        "slide to\nflash epas",
        "Flash EPAS Firmware", FLASH_EPAS_INSTRUCTIONS, "scripts.nap.flash_epas",
      ))
    flash_epas_btn.set_enabled(ui_state.is_offroad)

    restore_epas_btn = BigButton("restore epas", "restore")
    restore_epas_btn.set_click_callback(
      lambda: _confirm_then_flash(
        "slide to\nrestore epas",
        "Restore EPAS Firmware", RESTORE_EPAS_INSTRUCTIONS, "scripts.nap.restore_epas",
      ))
    restore_epas_btn.set_enabled(ui_state.is_offroad)

    emergency_disable_btn = BigButton("emergency disable", "disable")
    emergency_disable_btn.set_click_callback(self._on_emergency_disable)

    reset_defaults_btn = BigButton("reset to defaults", "keeps hardware setup")
    reset_defaults_btn.set_click_callback(self._on_reset_defaults)
    reset_defaults_btn.set_enabled(ui_state.is_offroad)

    self._pedal_enabled = pedal_enabled
    self._pedal_calib_status = pedal_calib_status
    self._live_controls = (
      pedal_enabled, pedal_can_bus,
      wiper_control, wiper_sensitivity, high_low_beam, force_pre_ap,
    )

    self._scroller.add_widgets([
      speed_following_btn,
      steering_btn,
      alerts_display_btn,
      speed_limits_btn,
      pedal_enabled,
      pedal_can_bus,
      pedal_calib_status,
      calibrate_pedal_btn,
      radar_settings_btn,
      force_pre_ap,
      wiper_control,
      wiper_sensitivity,
      high_low_beam,
      backup_epas_btn,
      flash_epas_btn,
      restore_epas_btn,
      emergency_disable_btn,
      reset_defaults_btn,
    ])

  def _on_emergency_disable(self) -> None:
    def confirm():
      self._params.put_bool(NAPParamKeys.PEDAL_ENABLED, False)
      self._params.put_bool(NAPParamKeys.PEDAL_CALIB_DONE, False)
      save_ev_settings_backup(self._params)
      self._pedal_enabled.refresh()
      self._pedal_calib_status.set_value(self._pedal_calib_text())

    icon = gui_app.texture("icons_mici/buttons/button_circle_red.png", 180, 180)
    gui_app.push_widget(BigConfirmationDialog(
      "slide to\ndisable pedal", icon, confirm, red=True,
    ))

  def _pedal_calib_text(self) -> str:
    return "calibrated" if self._params.get_bool(NAPParamKeys.PEDAL_CALIB_DONE) else "not calibrated"

  def _on_reset_defaults(self) -> None:
    def confirm():
      apply_nap_factory_defaults(self._params)
      self._refresh_live()

    icon = gui_app.texture("icons_mici/buttons/button_circle_red.png", 180, 180)
    gui_app.push_widget(BigConfirmationDialog(
      "slide to reset\nev settings\n(keeps hardware)", icon, confirm, red=True,
    ))

  def _refresh_live(self) -> None:
    for control in self._live_controls:
      control.refresh()
    self._pedal_calib_status.set_value(self._pedal_calib_text())

  def show_event(self):
    super().show_event()
    self._refresh_live()
