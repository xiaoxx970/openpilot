import unittest
from types import SimpleNamespace

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost

Personality = log.LongitudinalPersonality


def boosted_accel(personality, a_e2e, plan_speed=20., v_ego=10.):
  # settled output with a clear road: the plan runs well ahead of the current speed
  sm = {'selfdriveState': SimpleNamespace(personality=personality),
        'modelV2': SimpleNamespace(position=SimpleNamespace(x=[0., plan_speed * 10.], t=[0., 10.])),
        'carState': SimpleNamespace(vEgo=v_ego)}
  boost = AccelBoost()
  for _ in range(int(10. / DT_MDL)):
    out = boost.update(sm, a_e2e, 0.)
  return out


class TestAccelBoost(unittest.TestCase):
  def test_relaxed_and_standard_leave_the_model_alone(self):
    for personality in (Personality.relaxed, Personality.standard):
      for a_e2e in (-1., 0., 0.5, 1.4):
        with self.subTest(personality=personality, a_e2e=a_e2e):
          self.assertAlmostEqual(boosted_accel(personality, a_e2e), a_e2e)

  def test_aggressive_keeps_its_boost(self):
    self.assertAlmostEqual(boosted_accel(Personality.aggressive, 1.), 1. + 0.3 + 0.2, places=2)
