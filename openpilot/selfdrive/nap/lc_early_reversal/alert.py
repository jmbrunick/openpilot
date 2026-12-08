"""Short "Lane change cancelled" alert for an early-reversal abort (selfdrived side).

DesireHelper flags the abort in modelV2.meta.laneChangeSignalsRemaining (CANCEL_NOTICE_SIGNAL,
only while laneChangeState is off; no capnp change). selfdrived adds EventName.laneChange for it
and this callback, installed over the stock "Changing Lanes" alert, shows the cancel text.
"""
from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.selfdrive.nap.lc_early_reversal.early_reversal import CANCEL_NOTICE_SIGNAL
from openpilot.selfdrive.selfdrived.events import EVENTS, ET, Alert, Priority

AlertSize = log.SelfdriveState.AlertSize
AlertStatus = log.SelfdriveState.AlertStatus
VisualAlert = car.CarControl.HUDControl.VisualAlert
AudibleAlert = car.CarControl.HUDControl.AudibleAlert
EventName = log.OnroadEvent.EventName
LaneChangeState = log.LaneChangeState

CANCELLED_ALERT = Alert("Lane change cancelled", "", AlertStatus.userPrompt, AlertSize.small,
                        Priority.LOW, VisualAlert.none, AudibleAlert.none, .1)


def early_reversal_notice(meta) -> bool:
  try:
    return meta.laneChangeState == LaneChangeState.off and meta.laneChangeSignalsRemaining == CANCEL_NOTICE_SIGNAL
  except Exception:
    return False


def install_early_reversal_alert(events=EVENTS) -> None:
  stock = events[EventName.laneChange][ET.WARNING]
  if getattr(stock, "_nap_early_reversal", False):
    return

  def alert(CP, CS, sm, metric, soft_disable_time, personality):
    try:
      if early_reversal_notice(sm['modelV2'].meta):
        return CANCELLED_ALERT
    except Exception:
      pass
    return stock(CP, CS, sm, metric, soft_disable_time, personality) if callable(stock) else stock

  alert._nap_early_reversal = True
  events[EventName.laneChange][ET.WARNING] = alert
