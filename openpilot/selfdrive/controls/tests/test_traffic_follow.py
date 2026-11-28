import unittest
from types import SimpleNamespace

import numpy as np

from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import get_T_FOLLOW, get_rain_T_FOLLOW, get_follow_T, \
                                                                       get_safe_obstacle_distance, get_stopped_equivalence_factor, \
                                                                       TRAFFIC_T_FOLLOW, TRAFFIC_RAIN_T_FOLLOW, HEAVY_RAIN_T_FOLLOW_ADD, \
                                                                       RAIN_STOP_DISTANCE_ADD
from openpilot.selfdrive.controls.lib.longitudinal_planner import get_follow_distance, get_traffic_follow_weight, LeadClosingLimit, \
                                                                  PullAwayAssist, LEAD_CLOSE_MAX_SPEED, TRAFFIC_LEAD_CLOSE_MAX_SPEED, \
                                                                  PULL_AWAY_MAX_ACCEL
from openpilot.selfdrive.controls.tests.test_following_distance import run_following_distance_simulation, desired_follow_distance

Personality = log.LongitudinalPersonality
DT = 0.05
KPH = CV.KPH_TO_MS


def ss_ic(rain_level=0):
  return SimpleNamespace(rainMode=rain_level > 0, rainLevel=rain_level)


def radar_lead(d_rel, v_lead, a_lead, radar=True):
  return SimpleNamespace(present=True, radar=radar, dRel=d_rel, vLead=v_lead, aLeadK=a_lead)


def t_follow(personality, v, rain_level=0, enabled=True):
  return get_follow_distance(ss_ic(rain_level), personality, v, get_traffic_follow_weight(enabled, personality, v))[0]


class TestTrafficFollowGap(unittest.TestCase):
  def test_aggressive_by_speed(self):
    for kph, expected in ((0, TRAFFIC_T_FOLLOW), (20, TRAFFIC_T_FOLLOW), (30, TRAFFIC_T_FOLLOW), (45, 1.125), (60, 1.25), (100, 1.25)):
      with self.subTest(kph=kph):
        self.assertAlmostEqual(t_follow(Personality.aggressive, kph * KPH), expected, places=3)

  def test_other_personalities_and_toggle_off_unchanged(self):
    for v in np.arange(0., 35., 2.5):
      for personality in (Personality.relaxed, Personality.standard):
        self.assertEqual(t_follow(personality, v), get_T_FOLLOW(personality))
      self.assertEqual(t_follow(Personality.aggressive, v, enabled=False), get_T_FOLLOW(Personality.aggressive))

  def test_rain(self):
    # aggressive stored under rain mode: rain's gap, shortened in slow traffic, still farther than the dry one
    for heavy in (False, True):
      level = 2 if heavy else 1
      add = HEAVY_RAIN_T_FOLLOW_ADD if heavy else 0.
      self.assertAlmostEqual(t_follow(Personality.aggressive, 20 * KPH, level), TRAFFIC_RAIN_T_FOLLOW + add)
      for kph in (60, 80, 120):
        self.assertAlmostEqual(t_follow(Personality.aggressive, kph * KPH, level), get_rain_T_FOLLOW(kph * KPH, heavy))
      for kph in range(0, 130, 5):
        self.assertGreater(t_follow(Personality.aggressive, kph * KPH, level), t_follow(Personality.aggressive, kph * KPH))
    self.assertEqual(get_follow_distance(ss_ic(1), Personality.aggressive, 5., 1.)[1], RAIN_STOP_DISTANCE_ADD)
    self.assertEqual(t_follow(Personality.standard, 20 * KPH, 1), get_rain_T_FOLLOW(20 * KPH))

  def test_never_farther(self):
    for personality in (Personality.relaxed, Personality.standard, Personality.aggressive):
      for rain in (False, True):
        for v in np.arange(0., 40., 1.):
          base = get_follow_T(personality, v, rain)
          self.assertLessEqual(get_follow_T(personality, v, rain, traffic_weight=1.), base)

  def test_continuous_in_speed(self):
    ts = [t_follow(Personality.aggressive, v) for v in np.arange(0., 30., 0.05)]
    self.assertLess(max(abs(np.diff(ts))), 0.005)


class TestTrafficFollowClosing(unittest.TestCase):
  def test_lead_close_faster_in_traffic(self):
    # a lead at 20 km/h far ahead: cruise may run 10 km/h above it instead of 5
    v = 20 * KPH
    targets = {}
    for weight in (0., 1.):
      limit = LeadClosingLimit(DT)
      for _ in range(400):
        targets[weight] = limit.update(50 * KPH, v, radar_lead(80., v, 0.), Personality.aggressive, t_follow(Personality.aggressive, v),
                                       weight)[0]
    np.testing.assert_allclose(targets[0.], v + LEAD_CLOSE_MAX_SPEED, atol=1e-3)
    np.testing.assert_allclose(targets[1.], v + TRAFFIC_LEAD_CLOSE_MAX_SPEED, atol=1e-3)

  def test_pull_away_from_a_stop_in_traffic(self):
    # launching behind a lead driving off: only the traffic weight lifts the model's slow launch, up to aggressive's cap
    v = 2.5
    gap = get_safe_obstacle_distance(v, 1.0) - get_stopped_equivalence_factor(v + 1.) + 3.
    out = {}
    for weight in (0., 1.):
      assist = PullAwayAssist(DT)
      for _ in range(int(4 / DT)):
        out[weight] = assist.update(0.3, 1.5, radar_lead(gap, v + 1., 0.8), v, Personality.aggressive, 1.0, weight)
    self.assertAlmostEqual(out[0.], 0.3)
    self.assertAlmostEqual(out[1.], PULL_AWAY_MAX_ACCEL[2], places=3)


class TestTrafficFollowingDistance(unittest.TestCase):
  def test_steady_state(self):
    for kph in (10, 25):
      v = kph * KPH
      with self.subTest(kph=kph):
        sim = run_following_distance_simulation(v, personality=Personality.aggressive, traffic_follow=True)
        correct = desired_follow_distance(v, v, TRAFFIC_T_FOLLOW)
        self.assertAlmostEqual(sim, correct, delta=0.2 * correct + 0.5)
        self.assertLess(sim, run_following_distance_simulation(v, personality=Personality.aggressive) - 0.5 * (1.25 - 1.0) * v)

  def test_standard_unchanged(self):
    v = 25 * KPH
    on = run_following_distance_simulation(v, personality=Personality.standard, traffic_follow=True)
    off = run_following_distance_simulation(v, personality=Personality.standard)
    self.assertAlmostEqual(on, off, delta=0.1)


if __name__ == "__main__":
  unittest.main()
