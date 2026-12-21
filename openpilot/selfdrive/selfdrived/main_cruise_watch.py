from opendbc.car import structs
from openpilot.common.realtime import DT_CTRL

ButtonType = structs.CarState.ButtonEvent.Type
GearShifter = structs.CarState.GearShifter

# VW reports the momentary main switch as cancel, about 0.1 s before cruise goes unavailable
MAIN_CRUISE_BUTTONS = (ButtonType.mainCruise, ButtonType.cancel)
PRESS_FRAMES = int(1.0 / DT_CTRL)
CONFIRM_FRAMES = int(0.5 / DT_CTRL)
# Hard braking takes cruise out of available as well, but it comes back by itself once the brake is released
HARD_BRAKE_ACCEL = -3.0  # m/s^2


class MainCruiseWatch:
  """Finds the car switching cruise off by itself: available drops in drive with no main switch or cancel press.

  Seen on a Golf 8 on 2026-12-19 and 2026-12-20 (TSK_Status 2 -> 0 at 3 and 7 km/h). MADS goes with it, and only the
  main switch brings it back. The drop is confirmed for 0.5 s, so that an ACC fault, which has its own alert, is not
  reported as this.
  """
  def __init__(self):
    self.reset()

  def reset(self) -> None:
    self.available_prev = False
    self.frames_since_press = PRESS_FRAMES + 1
    self.frames_since_hard_brake = PRESS_FRAMES + 1
    self.confirm_frames = 0
    self.drop: dict | None = None

  def update(self, CS, enabled: bool, mads_enabled: bool) -> dict | None:
    """Returns the state of the car at the drop, once, when the drop is confirmed."""
    pressed = any(be.type in MAIN_CRUISE_BUTTONS for be in CS.buttonEvents)
    self.frames_since_press = 0 if pressed else self.frames_since_press + 1
    self.frames_since_hard_brake = 0 if CS.aEgo < HARD_BRAKE_ACCEL else self.frames_since_hard_brake + 1

    available = CS.cruiseState.available
    if self.available_prev and not available and self.frames_since_press > PRESS_FRAMES and CS.gearShifter == GearShifter.drive:
      self.confirm_frames = 0
      self.drop = {
        "vEgo": round(CS.vEgo, 2), "aEgo": round(CS.aEgo, 2), "brakePressed": CS.brakePressed, "gasPressed": CS.gasPressed,
        "steeringAngleDeg": round(CS.steeringAngleDeg, 1), "enabled": enabled, "madsEnabled": mads_enabled,
        "hardBrake": self.frames_since_hard_brake <= PRESS_FRAMES,
      }
    self.available_prev = available

    if self.drop is None:
      return None
    if available or pressed or CS.accFaulted or CS.gearShifter != GearShifter.drive:
      self.drop = None
      return None
    self.confirm_frames += 1
    if self.confirm_frames <= CONFIRM_FRAMES:
      return None
    drop, self.drop = self.drop, None
    return drop
