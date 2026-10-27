import itertools
import numpy as np

from openpilot.common.test import OpenpilotTestCase
from openpilot.common.parameterized import parameterized_class
from openpilot.cereal import log
from openpilot.selfdrive.car.cruise import (
  IMPERIAL_INCREMENT, PREDICTIVE_TYPE_CURVE, PREDICTIVE_TYPE_SPEED_LIMIT, VCruiseHelper,
  V_CRUISE_INITIAL, V_CRUISE_MAX, V_CRUISE_MIN,
)
from openpilot.cereal import custom
from openpilot.selfdrive.car.distance_display import DISTANCE_DISPLAY_FRAMES
from opendbc.car.structs import car, CarStateIC
from openpilot.common.constants import CV
from openpilot.selfdrive.test.longitudinal_maneuvers.maneuver import Maneuver

ButtonEvent = car.CarState.ButtonEvent
ButtonType = car.CarState.ButtonEvent.Type


def run_cruise_simulation(cruise, personality, t_end=20.):
  man = Maneuver(
    '',
    duration=t_end,
    initial_speed=max(cruise - 1., 0.0),
    lead_relevancy=True,
    initial_distance_lead=100,
    cruise_values=[cruise],
    prob_lead_values=[0.0],
    breakpoints=[0.],
    personality=personality,
  )
  valid, output = man.evaluate()
  assert valid
  return output[-1, 3]


@parameterized_class(("personality", "speed"), itertools.product(
                      log.LongitudinalPersonality.schema.enumerants, # personality
                      [5,35])) # speed
class TestCruiseSpeed(OpenpilotTestCase):
  personality: str
  speed: int

  def test_cruise_speed(self):
    print(f'Testing {self.speed} m/s')
    cruise_speed = float(self.speed)

    simulation_steady_state = run_cruise_simulation(cruise_speed, self.personality)
    self.assertAlmostEqual(simulation_steady_state, cruise_speed, delta=.01, msg=f'Did not reach {self.speed} m/s')


# TODO: test pcmCruise and pcmCruiseSpeed
@parameterized_class(('pcm_cruise', 'pcm_cruise_speed'), [(False, True)])
class TestVCruiseHelper(OpenpilotTestCase):
  pcm_cruise: bool
  pcm_cruise_speed: bool

  def setup_method(self):
    self.CP = car.CarParams(pcmCruise=self.pcm_cruise)
    self.CP_SP = custom.CarParamsSP(pcmCruiseSpeed=self.pcm_cruise_speed)
    self.CS_IC = CarStateIC()
    self.v_cruise_helper = VCruiseHelper(self.CP, self.CP_SP)
    self.reset_cruise_speed_state()

  def reset_cruise_speed_state(self):
    # Two resets previous cruise speed
    for _ in range(2):
      self.v_cruise_helper.update_v_cruise(car.CarState(cruiseState={"available": False}), self.CS_IC, enabled=False, is_metric=False)

  def enable(self, v_ego):
    # Simulates user pressing set with a current speed
    self.v_cruise_helper.initialize_v_cruise(car.CarState(vEgo=v_ego), V_CRUISE_INITIAL)

  def test_adjust_speed(self):
    """
    Asserts speed changes on falling edges of buttons.
    """

    self.enable(V_CRUISE_INITIAL * CV.KPH_TO_MS)

    for btn in (ButtonType.accelCruise, ButtonType.decelCruise):
      for pressed in (True, False):
        CS = car.CarState(cruiseState={"available": True})
        CS.buttonEvents = [ButtonEvent(type=btn, pressed=pressed)]

        self.v_cruise_helper.update_v_cruise(CS, self.CS_IC, enabled=True, is_metric=False)
        assert pressed == (self.v_cruise_helper.v_cruise_kph == self.v_cruise_helper.v_cruise_kph_last)

  def test_rising_edge_enable(self):
    """
    Some car interfaces may enable on rising edge of a button,
    ensure we don't adjust speed if enabled changes mid-press.
    """

    # NOTE: enabled is always one frame behind the result from button press in controlsd
    for enabled, pressed in ((False, False),
                             (False, True),
                             (True, False)):
      CS = car.CarState(cruiseState={"available": True})
      CS.buttonEvents = [ButtonEvent(type=ButtonType.decelCruise, pressed=pressed)]
      self.v_cruise_helper.update_v_cruise(CS, self.CS_IC, enabled=enabled, is_metric=False)
      if pressed:
        self.enable(V_CRUISE_INITIAL * CV.KPH_TO_MS)

      # Expected diff on enabling. Speed should not change on falling edge of pressed
      assert (not pressed) == (self.v_cruise_helper.v_cruise_kph == self.v_cruise_helper.v_cruise_kph_last)

  def test_resume_in_standstill(self):
    """
    Asserts we don't increment set speed if user presses resume/accel to exit cruise standstill.
    """

    self.enable(0)

    for standstill in (True, False):
      for pressed in (True, False):
        CS = car.CarState(cruiseState={"available": True, "standstill": standstill})
        CS.buttonEvents = [ButtonEvent(type=ButtonType.accelCruise, pressed=pressed)]
        self.v_cruise_helper.update_v_cruise(CS, self.CS_IC, enabled=True, is_metric=False)

        # speed should only update if not at standstill and button falling edge
        should_equal = standstill or pressed
        assert should_equal == (self.v_cruise_helper.v_cruise_kph == self.v_cruise_helper.v_cruise_kph_last)

  def test_set_gas_pressed(self):
    """
    Asserts pressing - while enabled with gas pressed only steps the set speed down,
    it does not jump to the current speed.
    """

    for v_ego in np.linspace(0, 100, 101):
      self.reset_cruise_speed_state()
      self.enable(V_CRUISE_INITIAL * CV.KPH_TO_MS)

      # first decrement speed, then perform gas pressed logic
      expected_v_cruise_kph = self.v_cruise_helper.v_cruise_kph - IMPERIAL_INCREMENT
      expected_v_cruise_kph = float(np.clip(round(expected_v_cruise_kph, 1), V_CRUISE_MIN, V_CRUISE_MAX))

      CS = car.CarState(vEgo=float(v_ego), gasPressed=True, cruiseState={"available": True})
      CS.buttonEvents = [ButtonEvent(type=ButtonType.decelCruise, pressed=False)]
      self.v_cruise_helper.update_v_cruise(CS, self.CS_IC, enabled=True, is_metric=False)

      # TODO: fix skipping first run due to enabled on rising edge exception
      if v_ego == 0.0:
        continue
      assert expected_v_cruise_kph == self.v_cruise_helper.v_cruise_kph

  def press(self, btn, enabled, **cs):
    for pressed in (True, False):
      CS = car.CarState(cruiseState={"available": True}, **cs)
      CS.buttonEvents = [ButtonEvent(type=btn, pressed=pressed)]
      self.v_cruise_helper.update_v_cruise(CS, self.CS_IC, enabled=enabled, is_metric=True)

  def test_set_resume_step_while_engaged(self):
    """
    Asserts RES and SET step the set speed up and down by one while engaged, like stock VW.
    """

    self.enable(80 * CV.KPH_TO_MS)
    self.press(ButtonType.resumeCruise, enabled=True, vEgo=80 * CV.KPH_TO_MS)
    assert self.v_cruise_helper.v_cruise_kph == 81

    # SET at or above the set speed steps down
    self.press(ButtonType.setCruise, enabled=True, vEgo=90 * CV.KPH_TO_MS)
    self.press(ButtonType.setCruise, enabled=True, vEgo=80 * CV.KPH_TO_MS)
    assert self.v_cruise_helper.v_cruise_kph == 79

    # SET while overriding faster than the set speed takes the current speed
    self.press(ButtonType.setCruise, enabled=True, vEgo=100 * CV.KPH_TO_MS, gasPressed=True)
    assert self.v_cruise_helper.v_cruise_kph == 100

    # SET on the gas at the set speed still steps down
    self.press(ButtonType.setCruise, enabled=True, vEgo=100 * CV.KPH_TO_MS, gasPressed=True)
    assert self.v_cruise_helper.v_cruise_kph == 99
    self.v_cruise_helper.v_cruise_kph = 80

    # SET below the set speed takes the current speed
    self.press(ButtonType.setCruise, enabled=True, vEgo=62.4 * CV.KPH_TO_MS)
    assert self.v_cruise_helper.v_cruise_kph == 62

    # RES at a stop only pulls away
    self.press(ButtonType.resumeCruise, enabled=True, standstill=True)
    assert self.v_cruise_helper.v_cruise_kph == 62

  def test_set_resume_ignore_custom_increments(self):
    """
    Asserts RES and SET step by one even when +/- use custom increments.
    """

    self.v_cruise_helper.custom_acc_enabled = True
    self.v_cruise_helper.short_increment = 10
    self.v_cruise_helper.long_increment = 10
    self.enable(80 * CV.KPH_TO_MS)

    self.press(ButtonType.accelCruise, enabled=True, vEgo=80 * CV.KPH_TO_MS)
    assert self.v_cruise_helper.v_cruise_kph == 90
    self.press(ButtonType.resumeCruise, enabled=True, vEgo=80 * CV.KPH_TO_MS)
    assert self.v_cruise_helper.v_cruise_kph == 91
    self.press(ButtonType.setCruise, enabled=True, vEgo=95 * CV.KPH_TO_MS)
    assert self.v_cruise_helper.v_cruise_kph == 90
    self.press(ButtonType.decelCruise, enabled=True, vEgo=95 * CV.KPH_TO_MS)
    assert self.v_cruise_helper.v_cruise_kph == 80

  def test_preset_while_disengaged(self):
    """
    Asserts +/- preset the set speed while disengaged, but only from a press that was seen.
    """

    self.enable(80 * CV.KPH_TO_MS)
    self.press(ButtonType.accelCruise, enabled=False)
    assert self.v_cruise_helper.v_cruise_kph == 81

    CS = car.CarState(cruiseState={"available": True})
    CS.buttonEvents = [ButtonEvent(type=ButtonType.accelCruise, pressed=False)]
    self.v_cruise_helper.update_v_cruise(CS, self.CS_IC, enabled=False, is_metric=True)
    assert self.v_cruise_helper.v_cruise_kph == 81

  def test_set_resume_do_not_preset(self):
    """
    Asserts SET and RES leave the set speed alone while disengaged, they are the engage buttons.
    """

    self.enable(80 * CV.KPH_TO_MS)
    for btn in (ButtonType.setCruise, ButtonType.resumeCruise):
      self.press(btn, enabled=False)
      assert self.v_cruise_helper.v_cruise_kph == 80

  def test_plus_minus_adjust_distance_while_shown(self):
    """
    Asserts +/- change the following distance instead of the set speed while the distance is shown.
    """

    self.CP = car.CarParams(pcmCruise=self.pcm_cruise, openpilotLongitudinalControl=True)
    self.v_cruise_helper = VCruiseHelper(self.CP, self.CP_SP)
    self.reset_cruise_speed_state()
    self.enable(80 * CV.KPH_TO_MS)

    self.press(ButtonType.gapAdjustCruise, enabled=True)
    self.press(ButtonType.accelCruise, enabled=True)
    self.press(ButtonType.decelCruise, enabled=True)
    assert self.v_cruise_helper.v_cruise_kph == 80

    # the display closes 2 s after the last press
    for _ in range(DISTANCE_DISPLAY_FRAMES):
      self.v_cruise_helper.update_v_cruise(car.CarState(cruiseState={"available": True}), self.CS_IC, enabled=True, is_metric=True)
    self.press(ButtonType.accelCruise, enabled=True)
    assert self.v_cruise_helper.v_cruise_kph == 81

  def test_resume_restores_speed_when_enable_lags(self):
    """
    Asserts RES restores the previous set speed even if card sees the engagement a few frames after the release.
    """

    self.enable(80 * CV.KPH_TO_MS)
    for btn, expected in ((ButtonType.resumeCruise, 80), (ButtonType.setCruise, 60)):
      self.press(btn, enabled=False, vEgo=60 * CV.KPH_TO_MS)
      for _ in range(3):
        self.v_cruise_helper.update_v_cruise(car.CarState(vEgo=60 * CV.KPH_TO_MS, cruiseState={"available": True}), self.CS_IC,
                                             enabled=False, is_metric=True)
      self.v_cruise_helper.initialize_v_cruise(car.CarState(vEgo=60 * CV.KPH_TO_MS), V_CRUISE_INITIAL)
      assert self.v_cruise_helper.v_cruise_kph == expected
      self.v_cruise_helper.v_cruise_kph = 80

    # a stale RES long before does not count
    self.press(ButtonType.resumeCruise, enabled=False, vEgo=60 * CV.KPH_TO_MS)
    for _ in range(100):
      self.v_cruise_helper.update_v_cruise(car.CarState(vEgo=60 * CV.KPH_TO_MS, cruiseState={"available": True}), self.CS_IC,
                                           enabled=False, is_metric=True)
    self.v_cruise_helper.initialize_v_cruise(car.CarState(vEgo=60 * CV.KPH_TO_MS), V_CRUISE_INITIAL)
    assert self.v_cruise_helper.v_cruise_kph == 60

  def test_engage_while_held(self):
    """
    VW engages on the press, like the radar's own ACC, while SET/RES is still held: RES restores the set speed, and neither the
    release nor holding the key long enough for a long press steps the set speed.
    """

    def update(btn=None, pressed=False, enabled=False):
      CS = car.CarState(vEgo=60 * CV.KPH_TO_MS, cruiseState={"available": True})
      if btn is not None:
        CS.buttonEvents = [ButtonEvent(type=btn, pressed=pressed)]
      self.v_cruise_helper.update_v_cruise(CS, self.CS_IC, enabled=enabled, is_metric=True)

    self.enable(80 * CV.KPH_TO_MS)
    for btn, expected in ((ButtonType.resumeCruise, 80), (ButtonType.setCruise, 60)):
      for hold_frames in (10, 160):
        self.v_cruise_helper.v_cruise_kph = 80
        update(btn, pressed=True)
        for _ in range(3):
          update()
        self.v_cruise_helper.initialize_v_cruise(car.CarState(vEgo=60 * CV.KPH_TO_MS), V_CRUISE_INITIAL)
        assert self.v_cruise_helper.v_cruise_kph == expected
        for _ in range(hold_frames):
          update(enabled=True)
        update(btn, pressed=False, enabled=True)
        assert self.v_cruise_helper.v_cruise_kph == expected, (btn, hold_frames)

    # once engaged, the same keys step and long press as before
    self.press(ButtonType.resumeCruise, enabled=True)
    assert self.v_cruise_helper.v_cruise_kph == 61

  def test_initialize_v_cruise(self):
    """
    Asserts allowed cruise speeds on enabling with SET.
    """

    for v_ego in np.linspace(0, 100, 101):
      self.reset_cruise_speed_state()
      assert not self.v_cruise_helper.v_cruise_initialized

      self.enable(float(v_ego))
      assert V_CRUISE_INITIAL <= self.v_cruise_helper.v_cruise_kph <= V_CRUISE_MAX
      assert self.v_cruise_helper.v_cruise_initialized

  def test_curve_prediction_is_a_cap_not_a_setpoint(self):
    self.v_cruise_helper.v_cruise_kph = 70
    self.CS_IC.cruiseSpeedLimit = 130 * CV.KPH_TO_MS
    self.CS_IC.cruiseSpeedLimitPredicative = 80 * CV.KPH_TO_MS
    self.CS_IC.cruiseSpeedLimitPredicativeType = PREDICTIVE_TYPE_CURVE

    self.v_cruise_helper._update_v_speed_limit(None, self.CS_IC, True, True, True)
    assert self.v_cruise_helper.v_cruise_kph == 70

    # An interface mismatch with a missing type must fail safe as a cap.
    self.v_cruise_helper._clear_curve_speed_cap()
    self.CS_IC.cruiseSpeedLimitPredicativeType = 0
    self.v_cruise_helper._update_v_speed_limit(None, self.CS_IC, True, True, True)
    assert self.v_cruise_helper.v_cruise_kph == 70

  def test_curve_cap_opens_only_to_pre_curve_setpoint(self):
    self.v_cruise_helper.v_cruise_kph = 100
    self.CS_IC.cruiseSpeedLimit = 130 * CV.KPH_TO_MS
    self.CS_IC.cruiseSpeedLimitPredicativeType = PREDICTIVE_TYPE_CURVE

    self.CS_IC.cruiseSpeedLimitPredicative = 80 * CV.KPH_TO_MS
    self.v_cruise_helper._update_v_speed_limit(None, self.CS_IC, True, True, True)
    assert self.v_cruise_helper.v_cruise_kph == 80

    self.CS_IC.cruiseSpeedLimitPredicative = 90 * CV.KPH_TO_MS
    self.v_cruise_helper._update_v_speed_limit(None, self.CS_IC, True, True, True)
    assert self.v_cruise_helper.v_cruise_kph == 90

    self.CS_IC.cruiseSpeedLimitPredicative = 0
    self.CS_IC.cruiseSpeedLimitPredicativeType = 0
    self.v_cruise_helper._update_v_speed_limit(None, self.CS_IC, True, True, True)
    assert self.v_cruise_helper.v_cruise_kph == 100

  def test_predicative_speed_limit_keeps_setpoint_semantics(self):
    self.v_cruise_helper.v_cruise_kph = 70
    self.CS_IC.cruiseSpeedLimit = 130 * CV.KPH_TO_MS
    self.CS_IC.cruiseSpeedLimitPredicative = 80 * CV.KPH_TO_MS
    self.CS_IC.cruiseSpeedLimitPredicativeType = PREDICTIVE_TYPE_SPEED_LIMIT

    self.v_cruise_helper._update_v_speed_limit(None, self.CS_IC, True, True, True)
    assert self.v_cruise_helper.v_cruise_kph == 80

  def test_equal_value_speed_limit_replaces_curve_cap_semantics(self):
    self.v_cruise_helper.v_cruise_kph = 70
    self.CS_IC.cruiseSpeedLimit = 130 * CV.KPH_TO_MS
    self.CS_IC.cruiseSpeedLimitPredicative = 80 * CV.KPH_TO_MS
    self.CS_IC.cruiseSpeedLimitPredicativeType = PREDICTIVE_TYPE_CURVE
    self.v_cruise_helper._update_v_speed_limit(None, self.CS_IC, True, True, True)
    assert self.v_cruise_helper.v_cruise_kph == 70

    # The numeric target is unchanged, but the source is now a speed limit and
    # must recover normal setpoint semantics.
    self.CS_IC.cruiseSpeedLimitPredicativeType = PREDICTIVE_TYPE_SPEED_LIMIT
    self.v_cruise_helper._update_v_speed_limit(None, self.CS_IC, True, True, True)
    assert self.v_cruise_helper.v_cruise_kph == 80
