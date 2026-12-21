import unittest

from opendbc.car import structs
from openpilot.selfdrive.selfdrived.events import ET
from openpilot.selfdrive.selfdrived.events_ic import EventNameIC, EventsIC
from openpilot.selfdrive.selfdrived.main_cruise_watch import CONFIRM_FRAMES, PRESS_FRAMES, MainCruiseWatch

ButtonType = structs.CarState.ButtonEvent.Type
GearShifter = structs.CarState.GearShifter


def car_state(available=True, button=None, pressed=True, gear=GearShifter.drive, a_ego=0., fault=False):
  CS = structs.CarState()
  CS.vEgo = 2.
  CS.aEgo = a_ego
  CS.gearShifter = gear
  CS.accFaulted = fault
  CS.cruiseState.available = available
  if button is not None:
    CS.buttonEvents = [structs.CarState.ButtonEvent(type=button, pressed=pressed)]
  return CS


class TestMainCruiseWatch(unittest.TestCase):
  def setUp(self):
    self.watch = MainCruiseWatch()
    self.run_frames(PRESS_FRAMES * 2)

  def run_frames(self, frames, **kwargs):
    drops = [self.watch.update(car_state(**kwargs), False, True) for _ in range(frames)]
    return [d for d in drops if d is not None]

  def test_drop_without_press_reported_once(self):
    self.assertEqual(self.run_frames(CONFIRM_FRAMES, available=False), [])
    drops = self.run_frames(PRESS_FRAMES * 5, available=False)
    self.assertEqual(len(drops), 1)
    self.assertTrue(drops[0]["madsEnabled"])
    self.assertFalse(drops[0]["hardBrake"])

  def test_reported_again_after_recovery(self):
    self.assertEqual(len(self.run_frames(PRESS_FRAMES, available=False)), 1)
    self.run_frames(PRESS_FRAMES * 2)
    self.assertEqual(len(self.run_frames(PRESS_FRAMES, available=False)), 1)

  def test_button_press_not_reported(self):
    for button in (ButtonType.cancel, ButtonType.mainCruise):
      with self.subTest(button=button):
        self.run_frames(PRESS_FRAMES * 2)
        self.run_frames(1, button=button)
        self.run_frames(9)
        self.assertEqual(self.run_frames(PRESS_FRAMES * 3, available=False), [])

  def test_press_seen_after_drop_not_reported(self):
    self.run_frames(5, available=False)
    self.run_frames(1, available=False, button=ButtonType.cancel)
    self.assertEqual(self.run_frames(PRESS_FRAMES * 3, available=False), [])

  def test_other_button_reported(self):
    self.run_frames(1, button=ButtonType.accelCruise)
    self.assertEqual(len(self.run_frames(PRESS_FRAMES, available=False)), 1)

  def test_fault_not_reported(self):
    self.run_frames(10, available=False)
    self.assertEqual(self.run_frames(PRESS_FRAMES * 3, available=False, fault=True), [])

  def test_short_drop_not_reported(self):
    self.run_frames(CONFIRM_FRAMES - 1, available=False)
    self.assertEqual(self.run_frames(PRESS_FRAMES), [])

  def test_park_not_reported(self):
    self.run_frames(10, gear=GearShifter.park)
    self.assertEqual(self.run_frames(PRESS_FRAMES * 3, available=False, gear=GearShifter.park), [])

  def test_hard_brake_marked(self):
    self.run_frames(20, a_ego=-6.)
    drops = self.run_frames(PRESS_FRAMES, available=False)
    self.assertEqual([d["hardBrake"] for d in drops], [True])

  def test_unavailable_from_start_not_reported(self):
    self.watch.reset()
    self.assertEqual(self.run_frames(PRESS_FRAMES * 3, available=False), [])

  def test_alert(self):
    events = EventsIC()
    events.add(EventNameIC.carMainCruiseOff)
    alerts = events.create_alerts([ET.PERMANENT])
    self.assertEqual([a.alert_type for a in alerts], ["carMainCruiseOff/permanent"])
    self.assertFalse(events.contains(ET.IMMEDIATE_DISABLE) or events.contains(ET.NO_ENTRY) or events.contains(ET.SOFT_DISABLE))


if __name__ == "__main__":
  unittest.main()
