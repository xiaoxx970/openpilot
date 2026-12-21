from openpilot.cereal import custom, log
from opendbc.car.structs import car
from openpilot.sunnypilot.selfdrive.selfdrived.events_base import (
  ET, Alert, AlertCallbackType, EventsBase, ImmediateDisableAlert, NoEntryAlert, NormalPermanentAlert, Priority,
)


EventNameIC = custom.OnroadEventIC.EventName
EVENT_NAME_IC = {value: name for name, value in EventNameIC.schema.enumerants.items()}
AlertSize = log.SelfdriveState.AlertSize
AlertStatus = log.SelfdriveState.AlertStatus
AudibleAlert = log.SelfdriveState.AudibleAlert
VisualAlert = car.CarControl.HUDControl.VisualAlert


class EventsIC(EventsBase):
  def __init__(self):
    super().__init__()
    self.event_counters = dict.fromkeys(EVENTS_IC, 0)

  def get_events_mapping(self) -> dict[int, dict[str, Alert | AlertCallbackType]]:
    return EVENTS_IC

  def get_event_name(self, event: int) -> str:
    return EVENT_NAME_IC[event]

  def get_event_msg_type(self):
    return custom.OnroadEventIC.Event


EVENTS_IC: dict[int, dict[str, Alert | AlertCallbackType]] = {
  EventNameIC.steerFaultWarning: {
    ET.WARNING: Alert(
      "Steering Fault May Be Imminent",
      "",
      AlertStatus.userPrompt, AlertSize.small,
      Priority.LOW, VisualAlert.steerRequired, AudibleAlert.prompt, 1.8),
  },
  EventNameIC.dashcamModeRadDisEngOn: {
    ET.PERMANENT: NormalPermanentAlert("Dashcam Mode - Radar Deactivation Failed",
                                       "Engine is running. Retry during ignition.",
                                       priority=Priority.LOWEST),
  },
  EventNameIC.radarDisableFailed: {
    ET.NO_ENTRY: NoEntryAlert("Radar Deactivation Failed"),
    ET.IMMEDIATE_DISABLE: ImmediateDisableAlert("Radar Deactivation Failed"),
    ET.PERMANENT: Alert(
      "Radar Deactivation Failed",
      "Retry during ignition",
      AlertStatus.userPrompt, AlertSize.mid,
      Priority.HIGH, VisualAlert.none, AudibleAlert.warningImmediateSystem, .1),
  },
  # The radar's own ACC disagreed with TSK and faulted. openpilot keeps its radar leads, but the radar no longer
  # asks for an engine restart when the lead pulls away from a stop, until ignition off.
  EventNameIC.radarAccFault: {
    ET.PERMANENT: Alert(
      "Radar ACC Fault",
      "No auto engine restart until ignition off",
      AlertStatus.userPrompt, AlertSize.mid,
      Priority.LOW, VisualAlert.none, AudibleAlert.prompt, 6.),
  },
  # The car switched its cruise main switch off with no button press. MADS drops with it and stays off until the
  # driver presses the main switch again.
  EventNameIC.carMainCruiseOff: {
    ET.PERMANENT: Alert(
      "Car Turned Cruise Off",
      "Press the main switch to turn it back on",
      AlertStatus.userPrompt, AlertSize.mid,
      Priority.MID, VisualAlert.none, AudibleAlert.prompt, 6.),
  },
}
