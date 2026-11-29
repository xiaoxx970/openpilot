#!/usr/bin/env python3
import numpy as np

import openpilot.cereal.messaging as messaging
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc, LongitudinalPlanSource
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import T_IDXS as T_IDXS_MPC
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import get_T_FOLLOW, get_safe_obstacle_distance, get_stopped_equivalence_factor, \
                                                                       get_follow_T, get_traffic_weight, RAIN_STOP_DISTANCE_ADD, STOP_DISTANCE
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan, get_speed_from_plan, should_stop
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.cereal import log
from openpilot.common.swaglog import cloudlog

from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlannerSP

J_CRUISE_VALS = [1.6, 1.2, 0.8, 0.6]
# Set-speed decel follows this table at the current speed, scaled by longitudinal personality. Accel is
# left to ACCEL_MAX: the e2e candidate is always in the min() and shapes speeding up.
A_CRUISE_DECEL_VALS = [1.6, 1.2, 0.8, 0.6]
J_CRUISE_BP = [0., 10.0, 25., 40.]
A_FORCE_DECEL_MIN = -1.2  # unresponsive driver, soft disable
# Per longitudinal personality as (relaxed, standard, aggressive), looked up with personality_value()
A_CRUISE_MIN_SCALE = (0.75, 1.0, 1.25)
# Coming up to the set speed, speeding up eases off at this jerk (m/s^3): accel is capped at sqrt(2 * J * speed error),
# so it ramps down steadily instead of holding until ~3 km/h below the set speed and dropping within a second
J_CRUISE_APPROACH = (0.1, 0.15, 0.2)
# The car keeps speeding up for about this long after the command eases (actuator delay plus response lag), so the speed
# it gains meanwhile counts as gained when capping. Without it, on 2026-10-28 (aggressive, 0.35 then) the car still pulled
# 0.9 m/s^2 two km/h below the set speed and dropped it within a second
CRUISE_APPROACH_LOOKAHEAD = 0.5
# With a lead ahead, cruise may close the extra gap at most this much faster than the lead,
# and only as fast as would close that gap over LEAD_CLOSE_TIME
LEAD_CLOSE_MAX_SPEED = 5. * CV.KPH_TO_MS
LEAD_CLOSE_TIME = 20.
# When that cap is what limits cruise, only ease off toward it; real braking for the lead stays with the MPC
LEAD_CLOSE_MIN_ACCEL = -0.3
# Closing speed never drops below this, so in steady following cruise sits just above the MPC instead of fighting it
LEAD_CLOSE_MIN_SPEED = 0.3
# Toward a stopped lead the gap / LEAD_CLOSE_TIME law crawls the last metres in at walking pace. There cruise may instead
# close at the speed from which this decel stops at the MPC's stopping point, fully for a lead at or below the first speed
# (m/s), fading out by the second. It sits below LEAD_CLOSE_MIN_ACCEL so easing off at that limit can keep up with it
LEAD_CLOSE_STOP_DECEL = 0.2
LEAD_CLOSE_STOPPED_BP = [1., 3.]
# Low-pass on the capped target against radar noise, and how long a lead dropout keeps the filter state
LEAD_CLOSE_FILTER_TAU = 2.
# While the lead speeds up at more than this (m/s^2), the cap rises through the shorter time constant instead: through the
# 2 s one it trailed a lead driving off from a stop by ~5 km/h and held the launch to 0.7-0.9 m/s^2 while the MPC and model
# asked 1.0-1.5 (2026-10-28 route 228). Below that acceleration radar noise would ride the faster rise up
LEAD_CLOSE_RISE_MIN_ACCEL = 0.5
LEAD_CLOSE_RISE_TAU = 0.5
LEAD_CLOSE_LOST_TIME = 1.
# Above the capped target, ease toward it with a 4 s time constant instead of cruise's 1 s, so lead noise barely reaches
# the command. Below it cruise speeds up toward it at the 1 s gain without the set-speed taper: a lead pulling away keeps
# raising the cap, and the 4 s gain held the car 7-10 km/h behind it with the gap opening
LEAD_CLOSE_ACCEL_TIME = 4.
# While a radar lead speeds up away from us and the gap is beyond the desired distance, the command may follow the lead's
# own acceleration plus a share of the speed difference even when the model asks for less, never above the MPC's lead
# plan. On 2026-10-24 the model asked a median 0.13 m/s^2 while leads pulled away at 0.27.
PULL_AWAY_MIN_LEAD_ACCEL = 0.25        # m/s^2 of low-passed radar lead acceleration that counts as pulling away
PULL_AWAY_LEAD_ACCEL_TAU = 0.5         # s low-pass on the lead's acceleration
PULL_AWAY_MIN_REL_SPEED = -0.3         # m/s; a lead slower than us by more than this is not pulling away
PULL_AWAY_REL_SPEED_GAIN = 0.5         # 1/s on how much faster than us the lead is
PULL_AWAY_MAX_ACCEL = (0.8, 1.0, 1.2)  # m/s^2, relaxed/standard/aggressive
PULL_AWAY_JERK = 1.                    # m/s^3 the allowance rises at
PULL_AWAY_RELEASE_JERK = 1.5           # m/s^3 it falls at once the lead stops pulling away
PULL_AWAY_MODEL_VETO = -0.2            # m/s^2; as the model asks to slow from 0 down to this, the allowance is taken away at once
PULL_AWAY_SPEED_BP = [3., 6.]          # m/s it fades in over; launches from a stop stay with the model
# Aggressive in slow traffic (AggressiveTrafficFollow, by get_traffic_weight: full below 15 km/h, none from 40) also closes
# an opened gap sooner. In 4.9 h of op long below 60 km/h (2026-10-01 to 11-08), 11 of 18 cut-ins came with the gap 1.3x
# or more beyond the desired distance, a lead pulling away or being caught up with, and the two aggressive launches from a
# stop trailed the desired distance by 8 and 17 m after 10 s (analysis-output/jam-cutin-20261128). So there cruise may run
# up to TRAFFIC_LEAD_CLOSE_MAX_SPEED faster than the lead, closing the extra gap over TRAFFIC_LEAD_CLOSE_TIME, and the pull-
# away allowance fades in from TRAFFIC_PULL_AWAY_SPEED_BP, a launch from a stop included
TRAFFIC_LEAD_CLOSE_MAX_SPEED = 10. * CV.KPH_TO_MS
TRAFFIC_LEAD_CLOSE_TIME = 10.
TRAFFIC_PULL_AWAY_SPEED_BP = [0.5, 2.]
TRAFFIC_FOLLOW_PARAM = "AggressiveTrafficFollow"
TRAFFIC_FOLLOW_READ_PERIOD = 1.  # s between reads of the toggle
# ...and below TRAFFIC_STOP_CUT_BP[0] follows TRAFFIC_STOP_DISTANCE_CUT closer than the MPC's STOP_DISTANCE, at a stop too,
# fading out by TRAFFIC_STOP_CUT_BP[1]: the gap is the time gap times speed plus one constant, so it shrinks evenly as traffic
# slows, nothing opens up while stopping and a lead driving off is followed at once. op then stops ~2 m behind (radar
# distance; it stopped ~4 m behind, the owner 1.8 m in the 11-28 jams, 2.9 m in Oct-Nov)
TRAFFIC_STOP_DISTANCE_CUT = 2.
TRAFFIC_STOP_CUT_BP = [15. * CV.KPH_TO_MS, 30. * CV.KPH_TO_MS]
# While a radar lead is followed, the e2e candidate only counts where it asks to slow by more than a personality margin below
# the lead-aware plan (the lower of the MPC and cruise). The model has no personality input and, since upstream dropped the
# chill mode, is always in the min(): on 2026-10-25 (aggressive, 80 km/h) the car slowed for a lead 80 m ahead with a desired
# distance of 30-45 m, and in steady following the command switched between the model and the MPC 40 times a minute (16 on
# the ACC-mode planner of 10-24). The margin fades in and out instead of switching on and off.
E2E_DEADBAND_MARGIN = (0., 0.25, 0.5)      # m/s^2, relaxed/standard/aggressive
E2E_DEADBAND_RISE_TAU = 1.                 # s the margin fades in over while following
E2E_DEADBAND_FALL_TAU = 0.3                # s it fades out over once not
E2E_DEADBAND_MAX_LAT_ACCEL = 1.            # m/s^2 predicted within E2E_DEADBAND_LAT_TIME: a curve ahead, the model keeps its say
E2E_DEADBAND_LAT_TIME = 6.                 # s
E2E_DEADBAND_LAT_IDX = int(np.searchsorted(ModelConstants.T_IDXS, E2E_DEADBAND_LAT_TIME, side='right'))
E2E_DEADBAND_CUT_IN_PROB = 0.5             # a model lead this likely, closer than the radar lead by the larger of
E2E_DEADBAND_CUT_IN_DISTANCE = 10.         # this (m)
E2E_DEADBAND_CUT_IN_SHARE = 0.3            # and this share of its distance, is a cut-in: the model keeps its say
E2E_DEADBAND_FAR_BP = [1.2, 1.6]           # lead distance over desired distance: the margin always applies past the upper point,
E2E_DEADBAND_LEAD_BRAKE_BP = [-0.8, -0.3]  # m/s^2 and closer in only while the radar lead brakes less than this
# The car reports whether the engine delivers torque and whether ACC is braking; between the two it coasts.
# A cruise command that flips across that band every second or two (holding a speed downhill) is felt as a
# throttle/drag lurch each time; one that moves within the throttle side (holding a set speed on the flat) is not.
COAST_BAND_PRIOR_WIDTH = 0.3    # m/s^2 from throttle-off down to brake-on until the car has shown both edges
COAST_BAND_LEARN_RATE = 0.2     # blend of each observed flag edge into the band position
COAST_BAND_MAX_OFFSET = 0.3     # m/s^2 an observed edge may sit from the pitch-based coast estimate to count
COAST_BAND_HOLD_TIME = 5.       # s after a crossing before the opposite side may be entered again
COAST_BAND_OVERRIDE = 0.3       # m/s^2 past the edge a blocked request is still let through: a real demand
COAST_BAND_REST = 0.02          # m/s^2 back from the edge a blocked change rests at
COAST_BAND_JERK = 0.5           # m/s^3 slewing onto an edge and back off it
COAST_BAND_OVERRIDE_JERK = 2.   # m/s^3 when leaving a hold for a demand beyond COAST_BAND_OVERRIDE
COAST_BAND_MIN_SPEED = 5.       # m/s; slower than that stopping and creeping shape the command
COAST_BAND_FLAG_DEBOUNCE = 0.5  # s a car flag must have held its previous value for its edge to count
# The learnt band is the car's (drag, rolling, gearbox) plus this drive's load; carry half of it into the next drive
COAST_BAND_PARAM = "CoastBandCalibration"
COAST_BAND_KEEP = 0.5
COAST_BAND_SAVE_INTERVAL = 120.  # s between saves, and only after new edges; the write is non-blocking
# While the rain following distance is selected (selfdriveStateIC.rainMode), positive accel is capped: in rain, and in heavy
# rain (rainLevel 2). In 33 min of op long in rain (2026-08 to 10-24) the command never asked more than 1.5 m/s^2 and the
# wheels never slipped; the three slips in rain were the driver's own launches above 1 m/s^2 at 11-16 km/h
RAIN_ACCEL_CAP = (1.2, 1.0)  # m/s^2: rain, heavy rain
RAIN_ACCEL_CAP_RATE = 0.5    # m/s^3 the cap moves at as rain mode starts, changes or ends, so the command never steps
# Behind a stopped lead the MPC plans to stop STOP_DISTANCE (6 m) short of it, yet the car ends ~4 m behind, so over the last
# 10 m it brakes 0.1-0.3 m/s^2 more than needed and lets go at the end. The model asks for about what a driver does there
# (-0.9..-1.0 against the MPC's -1.2..-1.3, the owner's own stops -0.86; 2026-11-05). While the model's softer request still
# stops the car at least this far short of a stopped lead (m, radar distance), it shapes the stop instead of the MPC
MODEL_STOP_MARGIN = 3.5
MODEL_STOP_LEAD_SPEED = 1.  # m/s; leads slower than this count as stopped
# Handing the stop to the model and back stepped the command by 0.3-0.6 m/s^2 (10 of 11 stops, 2026-11-10), a release followed
# by a re-brake. Both ways are now a ramp, with hysteresis so the rule cannot flip while it sits on its limits.
MODEL_STOP_BLEND_TIME = 1.  # s, a full hand-over
MODEL_STOP_ENTER_MARGIN_ADD = 0.3  # m, extra margin needed to start
MODEL_STOP_ENTER_LEAD_SPEED = 0.8  # m/s, leads must be this slow to start
MODEL_STOP_MIN_GAP = 2.5  # m, the blended request never brakes too little to stop this far short of the lead
MODEL_STOP_URGENT_DELTA = 0.8  # m/s^2, an MPC this much harder than the model takes over at once
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]

def get_max_decel(v_ego):
  return np.interp(v_ego, J_CRUISE_BP, A_CRUISE_DECEL_VALS)


def personality_value(personality, values):
  # compared, never used as a dict key: the enum read from selfdriveState does not hash like the int constants
  if personality == log.LongitudinalPersonality.relaxed:
    return values[0]
  elif personality == log.LongitudinalPersonality.aggressive:
    return values[2]
  return values[1]


class LeadClosingLimit:
  """Caps the cruise target while a lead is present.

  Cruise may run at most LEAD_CLOSE_MAX_SPEED faster than the lead, scaled down as the gap beyond the
  MPC's desired distance shrinks, but never below LEAD_CLOSE_MIN_SPEED. That floor keeps cruise just above
  the MPC in steady following, so the MPC alone shapes the follow there. A stopped lead may instead be closed
  on at the speed that easing off stops from at the desired distance; stopping there is still the MPC's job.
  The target is low-passed so radar noise on vLead does not reach the accel command, except that it rises faster while
  the lead itself speeds up.
  """
  def __init__(self, dt):
    self.dt = dt
    self.active = False
    self.lead_lost_time = 0.
    self.v_target = FirstOrderFilter(0., LEAD_CLOSE_FILTER_TAU, dt)

  def update(self, v_cruise, v_ego, lead, personality, t_follow=None, traffic_weight=0.):
    # Returns the cruise target and whether the lead cap is what set it
    if not lead.present:
      self.lead_lost_time += self.dt
      if self.lead_lost_time > LEAD_CLOSE_LOST_TIME:
        self.active = False
      return v_cruise, False
    self.lead_lost_time = 0.

    if t_follow is None:
      t_follow = get_T_FOLLOW(personality)
    desired_distance = get_safe_obstacle_distance(v_ego, t_follow) - get_stopped_equivalence_factor(lead.vLead)
    gap = lead.dRel - desired_distance
    close_time = LEAD_CLOSE_TIME + traffic_weight * (TRAFFIC_LEAD_CLOSE_TIME - LEAD_CLOSE_TIME)
    max_speed = LEAD_CLOSE_MAX_SPEED + traffic_weight * (TRAFFIC_LEAD_CLOSE_MAX_SPEED - LEAD_CLOSE_MAX_SPEED)
    close_speed = float(np.clip(gap / close_time, LEAD_CLOSE_MIN_SPEED, max_speed))
    # 2026-10-26 19:54: after a lane change, a car stopped 36 m ahead was crept up on at 1-2 km/h for 8 s
    stopped = float(np.interp(lead.vLead, LEAD_CLOSE_STOPPED_BP, [1., 0.]))
    stop_gap = lead.dRel - STOP_DISTANCE
    if stopped > 0. and stop_gap > 0.:
      close_speed = max(close_speed, stopped * float(np.sqrt(2. * LEAD_CLOSE_STOP_DECEL * stop_gap)))
    if not self.active:
      self.active = True
      self.v_target.x = lead.vLead + close_speed
    target = lead.vLead + close_speed
    rising = target > self.v_target.x and lead.aLeadK > LEAD_CLOSE_RISE_MIN_ACCEL
    self.v_target.update_alpha(LEAD_CLOSE_RISE_TAU if rising else LEAD_CLOSE_FILTER_TAU)
    v_lead_cap = self.v_target.update(target)
    return (v_lead_cap, True) if v_lead_cap < v_cruise else (v_cruise, False)


class PullAwayAssist:
  """Lets the command follow a radar lead that speeds up away from us when the model asks for less.

  The always-present e2e candidate often asks for about 0.1 m/s^2 while the lead pulls away at 0.3 or more, so the car
  falls behind and the gap opens. While the radar lead speeds up, is not slower than us, and is beyond the desired
  distance, the e2e candidate is raised to an allowance of the lead's acceleration plus PULL_AWAY_REL_SPEED_GAIN times
  the speed difference, never above the MPC's lead plan. The model keeps a veto: as it asks to slow, the allowance
  is taken away at once.
  """
  def __init__(self, dt):
    self.dt = dt
    self.a_lead = FirstOrderFilter(0., PULL_AWAY_LEAD_ACCEL_TAU, dt)
    self.allowance = 0.

  def reset(self):
    self.a_lead.x = 0.
    self.allowance = 0.

  def update(self, a_e2e, a_mpc, lead, v_ego, personality, t_follow=None, traffic_weight=0.):
    target = 0.
    if lead.present and lead.radar:
      a_lead = self.a_lead.update(lead.aLeadK)
      v_rel = lead.vLead - v_ego
      if t_follow is None:
        t_follow = get_T_FOLLOW(personality)
      desired_distance = get_safe_obstacle_distance(v_ego, t_follow) - get_stopped_equivalence_factor(lead.vLead)
      if a_lead > PULL_AWAY_MIN_LEAD_ACCEL and v_rel > PULL_AWAY_MIN_REL_SPEED and lead.dRel > desired_distance:
        target = min(a_lead + PULL_AWAY_REL_SPEED_GAIN * max(v_rel, 0.), personality_value(personality, PULL_AWAY_MAX_ACCEL))
        target *= max(float(np.interp(v_ego, PULL_AWAY_SPEED_BP, [0., 1.])),
                      traffic_weight * float(np.interp(v_ego, TRAFFIC_PULL_AWAY_SPEED_BP, [0., 1.])))
    else:
      self.a_lead.x = 0.
    jerk = PULL_AWAY_JERK if target > self.allowance else PULL_AWAY_RELEASE_JERK
    self.allowance = float(np.clip(target, self.allowance - jerk * self.dt, self.allowance + jerk * self.dt))
    lifted = max(a_e2e, min(a_mpc, self.allowance))
    return a_e2e + float(np.interp(a_e2e, [PULL_AWAY_MODEL_VETO, 0.], [0., 1.])) * (lifted - a_e2e)


def get_lat_accel_ahead(model):
  # the largest lateral acceleration the model predicts within E2E_DEADBAND_LAT_TIME
  yaw_rate, speed = model.orientationRate.z, model.velocity.x
  n = min(len(yaw_rate), len(speed), E2E_DEADBAND_LAT_IDX)
  return max((abs(yaw_rate[i] * speed[i]) for i in range(n)), default=0.)


def model_cut_in(model, lead):
  # the model sees a car well closer than the radar lead
  if not len(model.leadsV3) or not len(model.leadsV3[0].x):
    return False
  model_lead = model.leadsV3[0]
  return bool(model_lead.prob > E2E_DEADBAND_CUT_IN_PROB and
              model_lead.x[0] < lead.dRel - max(E2E_DEADBAND_CUT_IN_DISTANCE, E2E_DEADBAND_CUT_IN_SHARE * lead.dRel))


class E2EDeadband:
  """Keeps the model from slowing for a radar lead the MPC already follows, by personality.

  While a radar lead is followed, only the part of the e2e request more than E2E_DEADBAND_MARGIN below the lead-aware
  plan passes. The margin's weight rises over E2E_DEADBAND_RISE_TAU and falls over E2E_DEADBAND_FALL_TAU, so the gate never
  switches the command in one step. It drops at once when the model asks to stop or predicts hard braking, and fades out
  with a curve ahead or a model lead well closer than the radar lead (a cut-in). Near the following distance the margin
  only applies while the radar lead is not braking, so a lead braking close ahead still gets the model's early reaction.
  """
  def __init__(self, dt):
    self.dt = dt
    self.weight = 0.
    self.margin = 0.

  def reset(self):
    self.weight = 0.
    self.margin = 0.

  def update(self, a_e2e, a_ref, lead, model, v_ego, personality, t_follow):
    if model.action.shouldStop or model.meta.hardBrakePredicted:
      self.weight = self.margin = 0.
      return a_e2e
    following = bool(lead.present and lead.radar) and get_lat_accel_ahead(model) < E2E_DEADBAND_MAX_LAT_ACCEL and \
                not model_cut_in(model, lead)
    tau = E2E_DEADBAND_RISE_TAU if following else E2E_DEADBAND_FALL_TAU
    self.weight += (float(following) - self.weight) * self.dt / (tau + self.dt)

    desired_distance = get_safe_obstacle_distance(v_ego, t_follow) - get_stopped_equivalence_factor(lead.vLead)
    far = float(np.interp(lead.dRel / max(desired_distance, 1.), E2E_DEADBAND_FAR_BP, [0., 1.]))
    calm = float(np.interp(lead.aLeadK, E2E_DEADBAND_LEAD_BRAKE_BP, [0., 1.]))
    self.margin = personality_value(personality, E2E_DEADBAND_MARGIN) * self.weight * max(far, calm)
    deficit = a_ref - a_e2e
    if deficit <= 0.:
      return a_e2e
    return a_ref - max(0., deficit - self.margin)


class CoastBandHold:
  """Lets the set-speed command change throttle/coast/brake state at most once per COAST_BAND_HOLD_TIME.

  The car coasts between its throttle-off and brake-on points. Each move between throttle, coasting and
  braking is a felt lurch; a command that stays on one side (holding a set speed on the flat lives on
  the throttle side) is passed through untouched. A blocked change rests the output just short of the
  edge it tried to cross, so the car stays in the state it is in; asked to go from throttle straight to
  braking it takes the step into coasting and holds the second. A request COAST_BAND_OVERRIDE past the
  edge is a real demand and always passes. The band sits at the pitch-based coast estimate and is
  corrected from the car's own flag edges, so load, grade and drag move it.
  """
  def __init__(self, dt, saved=None):
    self.dt = dt
    self.coast_offset = 0.                   # throttle-off edge relative to the coast estimate
    self.band_width = COAST_BAND_PRIOR_WIDTH  # throttle-off edge minus brake-on edge
    self.learn_count = 0
    self.last_edges = (-COAST_BAND_PRIOR_WIDTH, 0.)
    self.load(saved)
    self.reset()

  def load(self, saved):
    # start from part of the last drive's band; anything malformed or out of range is ignored
    try:
      offset, width = float(saved["offset"]), float(saved["width"])
    except (TypeError, KeyError, ValueError):
      return
    if abs(offset) <= COAST_BAND_MAX_OFFSET and 0.05 <= width <= 2. * COAST_BAND_PRIOR_WIDTH:
      self.coast_offset = COAST_BAND_KEEP * offset
      self.band_width = COAST_BAND_PRIOR_WIDTH + COAST_BAND_KEEP * (width - COAST_BAND_PRIOR_WIDTH)

  def calibration(self):
    return {"offset": round(self.coast_offset, 4), "width": round(self.band_width, 4), "edges": self.learn_count}

  def reset(self):
    self.state = None                        # 1 throttle, 0 coasting, -1 braking
    self.since_change = COAST_BAND_HOLD_TIME
    self.output = None
    self.holding = False
    self.flag_prev = {'idle': None, 'brake': None}
    self.flag_age = {'idle': 0., 'brake': 0.}

  def edges(self, accel_coast):
    hi = accel_coast + self.coast_offset
    return hi - self.band_width, hi

  def _learn(self, engine_idle, brake_requested, accel_coast):
    # the command we had sent when a flag rose is where that edge sits
    sent = self.output
    for name, flag in (('idle', engine_idle), ('brake', brake_requested)):
      prev = self.flag_prev[name]
      if prev is not None and flag != prev:
        if flag and sent is not None and self.flag_age[name] >= COAST_BAND_FLAG_DEBOUNCE:
          if name == 'idle':
            offset = sent - accel_coast
            if abs(offset) <= COAST_BAND_MAX_OFFSET:
              self.coast_offset += COAST_BAND_LEARN_RATE * (offset - self.coast_offset)
              self.learn_count += 1
          else:
            width = accel_coast + self.coast_offset - sent
            if 0.05 <= width <= 2. * COAST_BAND_PRIOR_WIDTH:
              self.band_width += COAST_BAND_LEARN_RATE * (width - self.band_width)
              self.learn_count += 1
        self.flag_age[name] = 0.
      else:
        self.flag_age[name] += self.dt
      self.flag_prev[name] = flag

  def update(self, accel, accel_coast, active, engine_idle, brake_requested):
    self._learn(engine_idle, brake_requested, accel_coast)
    self.since_change += self.dt
    lo, hi = self.last_edges = self.edges(accel_coast)
    state = 1 if accel > hi else (-1 if accel < lo else 0)
    target = accel
    if active and self.state is not None and state != self.state:
      down = state < self.state
      edge = (lo if state == -1 else hi) if down else (hi if state == 1 else lo)  # the edge crossed last
      if self.since_change >= COAST_BAND_HOLD_TIME or abs(accel - edge) >= COAST_BAND_OVERRIDE:
        self.since_change = 0.
      else:
        target = edge + (COAST_BAND_REST if down else -COAST_BAND_REST)  # rest just short of that edge
        if self.state != 0 and state != 0:
          state = 0  # throttle straight to brake or back: the step into coasting is taken, the second is held
          self.since_change = 0.
        else:
          state = self.state
    self.state = state

    holding = target != accel
    if self.output is None or not (active and (holding or self.holding)):
      self.output = accel
    else:
      jerk = COAST_BAND_OVERRIDE_JERK if abs(target - self.output) > COAST_BAND_OVERRIDE else COAST_BAND_JERK
      self.output = float(np.clip(target, self.output - jerk * self.dt, self.output + jerk * self.dt))
    self.holding = holding or abs(self.output - accel) > 1e-3
    return self.output


class RainAccelCap:
  """Caps positive accel while the rain following distance is selected.

  The cap ramps between ACCEL_MAX and the rain value at RAIN_ACCEL_CAP_RATE, so rain mode starting, turning heavy or ending
  never steps the command; while openpilot is not in control, and on the first update, there is no command to protect and
  it follows at once.
  """
  def __init__(self, dt):
    self.dt = dt
    self.cap = ACCEL_MAX
    self.started = False

  def update(self, ss_ic, snap=False):
    target = ACCEL_MAX
    if ss_ic.rainMode:
      target = RAIN_ACCEL_CAP[1] if ss_ic.rainLevel >= 2 else RAIN_ACCEL_CAP[0]
    if snap or not self.started:
      self.cap = float(target)
    else:
      step = RAIN_ACCEL_CAP_RATE * self.dt
      self.cap = float(np.clip(target, self.cap - step, self.cap + step))
    self.started = True
    return self.cap


def model_stops_short(a_model, a_mpc, lead, v_ego, margin=MODEL_STOP_MARGIN, lead_speed=MODEL_STOP_LEAD_SPEED):
  # True when the model's request is softer than the MPC's and braking at it stops margin short of a stopped lead
  if not lead.present or lead.vLead >= lead_speed or a_model >= 0. or a_model <= a_mpc:
    return False
  return v_ego ** 2 / (2. * -a_model) <= lead.dRel - margin


class ModelStopBlend:
  # Ramps the MPC candidate to the model's softer stop and back, see model_stops_short
  def __init__(self, dt):
    self.dt = dt
    self.reset()

  def reset(self):
    self.weight = 0.
    self.active = False

  def update(self, a_model, a_mpc, lead, v_ego):
    margin = MODEL_STOP_MARGIN if self.active else MODEL_STOP_MARGIN + MODEL_STOP_ENTER_MARGIN_ADD
    lead_speed = MODEL_STOP_LEAD_SPEED if self.active else MODEL_STOP_ENTER_LEAD_SPEED
    self.active = model_stops_short(a_model, a_mpc, lead, v_ego, margin, lead_speed)
    step = self.dt / MODEL_STOP_BLEND_TIME
    self.weight = float(np.clip(1. if self.active else 0., self.weight - step, self.weight + step))
    if not self.active and a_mpc < a_model - MODEL_STOP_URGENT_DELTA:
      self.weight = 0.
    if self.weight <= 0.:
      return a_mpc
    blended = a_mpc + self.weight * (min(a_model, 0.) - a_mpc)
    if lead.present:  # however far along the ramp is, keep enough braking to stop short of the lead
      blended = min(blended, -v_ego ** 2 / (2. * max(lead.dRel - MODEL_STOP_MIN_GAP, 0.5)))
    return max(blended, a_mpc)


def get_coast_accel(pitch):
  # where the coast band starts before the car has shown its own edges; kept from the chill planner upstream removed
  return np.sin(pitch) * -5.65 - 0.3  # fitted from data using xx/projects/allow_throttle/compute_coast_accel.py


def get_lead_distance(radarState):
  if radarState.leadOne.present and (not radarState.leadTwo.present or radarState.leadOne.dRel < radarState.leadTwo.dRel):
    return radarState.leadOne.dRel
  if radarState.leadTwo.present:
    return radarState.leadTwo.dRel
  return 0


def get_follow_distance(ss_ic, personality, v_ego, traffic_weight=0.):
  # Returns the time gap and the stop distance added to the MPC's
  t_follow = get_follow_T(personality, v_ego, ss_ic.rainMode, ss_ic.rainLevel >= 2, traffic_weight)
  stop_cut = 0.
  if traffic_weight > 0.:
    stop_cut = TRAFFIC_STOP_DISTANCE_CUT * float(np.interp(v_ego, TRAFFIC_STOP_CUT_BP, [1., 0.]))
  return t_follow, (RAIN_STOP_DISTANCE_ADD if ss_ic.rainMode else 0.) - stop_cut


def get_traffic_follow_weight(enabled, personality, v_ego):
  # How far aggressive's slow-traffic following is in (AggressiveTrafficFollow): only for the stored aggressive, rain too
  return get_traffic_weight(v_ego) if enabled and personality == log.LongitudinalPersonality.aggressive else 0.


def get_cruise_accel(v_cruise, v_ego, a_cruise_prev, a_target_prev, dt, personality=log.LongitudinalPersonality.standard,
                     lead_capped=False, a_min=None):
  min_accel = -get_max_decel(v_ego) * personality_value(personality, A_CRUISE_MIN_SCALE)
  if a_min is not None:  # unresponsive driver: brake at least this hard
    min_accel = min(min_accel, a_min)
  if lead_capped and v_cruise < v_ego:
    target_accel = np.clip((v_cruise - v_ego) / LEAD_CLOSE_ACCEL_TIME, max(min_accel, LEAD_CLOSE_MIN_ACCEL), ACCEL_MAX)
  elif lead_capped:
    # below the lead cap the MPC and the model shape the follow; the taper is for arriving at the driver's set speed
    target_accel = np.clip(v_cruise - v_ego, min_accel, ACCEL_MAX)
  else:
    v_error = v_cruise - v_ego
    max_accel = ACCEL_MAX
    if v_error > 0.:
      v_error_ahead = max(v_error - max(a_cruise_prev, 0.) * CRUISE_APPROACH_LOOKAHEAD, 0.)
      max_accel = min(max_accel, float(np.sqrt(2. * personality_value(personality, J_CRUISE_APPROACH) * v_error_ahead)))
    target_accel = np.clip(v_error, min_accel, max_accel)
  j_cruise = np.interp(v_ego, J_CRUISE_BP, J_CRUISE_VALS)
  target_accel = float(np.clip(target_accel, min(a_cruise_prev, a_target_prev) - j_cruise * dt, a_cruise_prev + j_cruise * dt))

  return target_accel


class LongitudinalPlanner(LongitudinalPlannerSP):
  def __init__(self, CP, CP_SP, init_v=0.0, init_a=0.0, dt=DT_MDL):
    self.CP = CP
    self.mpc = LongitudinalMpc(dt=dt)
    LongitudinalPlannerSP.__init__(self, self.CP, CP_SP, self.mpc)
    self.fcw = False
    self.dt = dt
    self.accel_boost = AccelBoost()
    self.curve_speed = CurveSpeed(dt)

    self.v_desired_filter = FirstOrderFilter(init_v, 2.0, self.dt)
    self.a_cruise = init_a
    self.lead_closing_limit = LeadClosingLimit(self.dt)
    self.pull_away = PullAwayAssist(self.dt)
    self.e2e_deadband = E2EDeadband(self.dt)
    self.model_stop_blend = ModelStopBlend(self.dt)
    self.rain_accel_cap = RainAccelCap(self.dt)
    self.params = Params()
    self.traffic_follow_enabled = self.params.get_bool(TRAFFIC_FOLLOW_PARAM)
    self.traffic_follow_read_timer = 0.
    self.t_follow = 0.
    self.traffic_weight = 0.
    try:
      saved = self.params.get(COAST_BAND_PARAM)
    except Exception:
      saved = None
    self.coast_band_hold = CoastBandHold(self.dt, saved)
    self.coast_band_saved_count = self.coast_band_hold.learn_count
    self.coast_band_save_timer = 0.
    self.output_a_target = init_a
    self.output_should_stop = False
    self.output_v_target = 0.0

    self.v_desired_trajectory = np.zeros(CONTROL_N)
    self.a_desired_trajectory = np.zeros(CONTROL_N)
    self.j_desired_trajectory = np.zeros(CONTROL_N)

  def update(self, sm):
    LongitudinalPlannerSP.update(self, sm)

    v_ego = sm['carState'].vEgo
    personality = sm['selfdriveState'].personality
    v_cruise_kph = min(sm['carState'].vCruise, V_CRUISE_MAX)
    v_cruise = v_cruise_kph * CV.KPH_TO_MS
    a_cruise_min = None
    if sm['controlsState'].forceDecel:
      v_cruise = 0.0
      a_cruise_min = A_FORCE_DECEL_MIN

    long_control_off = sm['controlsState'].longControlState == LongCtrlState.off

    # Reset current state when not engaged, or user is controlling the speed
    reset_state = long_control_off if self.CP.openpilotLongitudinalControl else not sm['selfdriveState'].enabled
    # PCM cruise speed may be updated a few cycles later, check if initialized
    v_cruise_initialized = sm['carState'].vCruise != V_CRUISE_UNSET
    reset_state = reset_state or not v_cruise_initialized

    if reset_state:
      self.v_desired_filter.x = v_ego
      self.output_a_target = np.clip(sm['carState'].aEgo, ACCEL_MIN, ACCEL_MAX)
      self.a_cruise = self.output_a_target
      self.accel_boost.reset()
      self.curve_speed.reset()
      self.pull_away.reset()
      self.e2e_deadband.reset()
      self.model_stop_blend.reset()

    # Prevent divergence, smooth in current v_ego
    self.v_desired_filter.x = max(0.0, self.v_desired_filter.update(v_ego))

    # No change cost when user is controlling the speed, or when standstill
    prev_accel_constraint = not (reset_state or sm['carState'].standstill)

    # Get new v_cruise and a_target from Smart Cruise Control and Speed Limit Assist
    prev_output_a_target = self.output_a_target  # the cruise law's lower bound, before update_targets reseeds it
    v_cruise, self.output_a_target = LongitudinalPlannerSP.update_targets(self, sm, self.v_desired_filter.x, self.output_a_target, v_cruise)

    self.mpc.set_weights(prev_accel_constraint, personality=personality)
    self.traffic_follow_read_timer += self.dt
    if self.traffic_follow_read_timer >= TRAFFIC_FOLLOW_READ_PERIOD:
      self.traffic_follow_read_timer = 0.
      self.traffic_follow_enabled = self.params.get_bool(TRAFFIC_FOLLOW_PARAM)
    traffic_weight = get_traffic_follow_weight(self.traffic_follow_enabled, personality, v_ego)
    t_follow, stop_distance_add = get_follow_distance(sm['selfdriveStateIC'], personality, v_ego, traffic_weight)
    self.t_follow, self.traffic_weight = t_follow, traffic_weight
    if self.CP.openpilotLongitudinalControl:
      self.mpc.set_cur_state(self.v_desired_filter.x, self.output_a_target)
      self.mpc.update(sm['modelV2'], sm['radarState'], personality=personality, t_follow=t_follow, stop_distance_add=stop_distance_add)
    else:
      self.mpc.set_cur_state(v_ego, sm['carState'].aEgo)
      self.mpc.update(None, sm['radarState'], personality=personality, t_follow=t_follow, stop_distance_add=stop_distance_add)

    self.v_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.v_solution)
    self.a_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.a_solution)
    self.j_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC[:-1], self.mpc.j_solution)

    # TODO counter is only needed because radar is glitchy, remove once radar is gone
    self.fcw = self.mpc.crash_cnt > 2 and not sm['carState'].standstill
    if self.fcw:
      cloudlog.info("FCW triggered")

    # Save starting point for next iteration
    a_prev = self.output_a_target

    action_t = self.CP.longitudinalActuatorDelay + DT_MDL
    output_a_target_mpc = get_accel_from_plan(self.v_desired_trajectory, self.a_desired_trajectory, CONTROL_N_T_IDX,
                                              action_t=action_t)
    output_should_stop_mpc = should_stop(v_ego, output_a_target_mpc)
    curve_offset = self.curve_speed.update(sm['modelV2'], sm['vehicleParameters'].roll)
    output_a_target_e2e = sm['modelV2'].action.desiredAcceleration + curve_offset
    output_should_stop_e2e = sm['modelV2'].action.shouldStop
    output_a_target_mpc = self.model_stop_blend.update(output_a_target_e2e, output_a_target_mpc, sm['radarState'].leadOne, v_ego)

    v_cruise, lead_capped = self.lead_closing_limit.update(v_cruise, v_ego, sm['radarState'].leadOne, sm['selfdriveState'].personality, t_follow,
                                                           traffic_weight)
    self.a_cruise = get_cruise_accel(v_cruise, v_ego, self.a_cruise, prev_output_a_target, self.dt, sm['selfdriveState'].personality,
                                     lead_capped, a_cruise_min)
    cruise_should_stop = should_stop(v_ego, self.a_cruise)

    output_a_target_e2e = self.accel_boost.update(sm, output_a_target_e2e, curve_offset)
    output_a_target_e2e = self.e2e_deadband.update(output_a_target_e2e, min(output_a_target_mpc, self.a_cruise), sm['radarState'].leadOne,
                                                   sm['modelV2'], v_ego, sm['selfdriveState'].personality, t_follow)
    output_a_target_e2e = self.pull_away.update(output_a_target_e2e, output_a_target_mpc, sm['radarState'].leadOne, v_ego,
                                                sm['selfdriveState'].personality, t_follow, traffic_weight)

    candidates = [(output_a_target_mpc, self.mpc.source, output_should_stop_mpc),
                  (self.a_cruise, LongitudinalPlanSource.cruise, cruise_should_stop),
                  (output_a_target_e2e, LongitudinalPlanSource.e2e, output_should_stop_e2e)]
    # Curve speed from the driver profile plans its own braking ahead of a curve, so it bypasses the cruise decel floor
    curve = self.scc.vision
    if curve.profile_active:
      candidates.append((curve.profile_a_cmd, LongitudinalPlanSource.cruise, False))

    i_min = min(range(len(candidates)), key=lambda i: candidates[i][0])
    output_a_target, self.mpc.source, _ = candidates[i_min]
    curve_wins = i_min == 3
    self.output_should_stop = any(should_stop for _, _, should_stop in candidates)
    a_max = self.rain_accel_cap.update(sm['selfdriveStateIC'], snap=reset_state)
    self.output_a_target = np.clip(output_a_target, ACCEL_MIN, a_max)

    # only the set-speed loop flip-flops between throttle and coasting; lead and e2e requests pass untouched
    if len(sm['carControl'].orientationNED) == 3:
      accel_coast = get_coast_accel(sm['carControl'].orientationNED[1])
    else:
      accel_coast = ACCEL_MAX
    if reset_state:
      self.coast_band_hold.reset()
    cs_ic = sm['carStateIC']
    coast_gate = (self.mpc.source == LongitudinalPlanSource.cruise and not curve_wins and v_ego > COAST_BAND_MIN_SPEED and
                  accel_coast < ACCEL_MAX and not self.fcw and not self.output_should_stop)
    self.output_a_target = self.coast_band_hold.update(float(self.output_a_target), accel_coast, coast_gate,
                                                       cs_ic.engineIdle, cs_ic.brakeRequested)
    self.coast_band_save_timer += self.dt
    if self.coast_band_save_timer >= COAST_BAND_SAVE_INTERVAL and self.coast_band_hold.learn_count != self.coast_band_saved_count:
      self.coast_band_save_timer = 0.
      self.coast_band_saved_count = self.coast_band_hold.learn_count
      self.params.put(COAST_BAND_PARAM, self.coast_band_hold.calibration())  # non-blocking

    self.v_desired_filter.x = self.v_desired_filter.x + self.dt * (self.output_a_target + a_prev) / 2.0
    self.output_v_target = get_speed_from_plan(self.v_desired_trajectory, CONTROL_N_T_IDX, action_t=action_t)

  def publish(self, sm, pm):
    plan_send = messaging.new_message('longitudinalPlan')

    plan_send.valid = sm.all_checks()

    longitudinalPlan = plan_send.longitudinalPlan
    longitudinalPlan.modelMonoTime = sm.logMonoTime['modelV2']
    longitudinalPlan.processingDelay = (plan_send.logMonoTime - sm.logMonoTime['modelV2']) / 1e9
    longitudinalPlan.solverExecutionTime = self.mpc.solve_time

    longitudinalPlan.speeds = self.v_desired_trajectory.tolist()
    longitudinalPlan.accels = self.a_desired_trajectory.tolist()
    longitudinalPlan.jerks = self.j_desired_trajectory.tolist()

    longitudinalPlan.hasLead = sm['radarState'].leadOne.present or sm['radarState'].leadTwo.present
    longitudinalPlan.longitudinalPlanSource = self.mpc.source
    longitudinalPlan.fcw = self.fcw

    longitudinalPlan.aTarget = float(self.output_a_target)
    longitudinalPlan.shouldStop = bool(self.output_should_stop)
    longitudinalPlan.allowBrake = True

    pm.send('longitudinalPlan', plan_send)

    # infiniteCable longitudinal plan extension
    plan_ic_send = messaging.new_message('longitudinalPlanIC')
    plan_ic_send.valid = sm.all_checks()
    plan_ic_send.longitudinalPlanIC.leadDistance = get_lead_distance(sm['radarState'])
    plan_ic_send.longitudinalPlanIC.vTarget = float(self.output_v_target)
    plan_ic_send.longitudinalPlanIC.tFollow = float(self.t_follow)
    plan_ic_send.longitudinalPlanIC.trafficFollowWeight = float(self.traffic_weight)
    hold = self.coast_band_hold
    plan_ic_send.longitudinalPlanIC.coastBandLow, plan_ic_send.longitudinalPlanIC.coastBandHigh = (float(e) for e in hold.last_edges)
    plan_ic_send.longitudinalPlanIC.coastBandOffset = float(hold.coast_offset)
    plan_ic_send.longitudinalPlanIC.coastBandWidth = float(hold.band_width)
    plan_ic_send.longitudinalPlanIC.coastBandLearnCount = hold.learn_count
    plan_ic_send.longitudinalPlanIC.coastBandHolding = bool(hold.holding)
    plan_ic_send.longitudinalPlanIC.pullAwayAllowance = float(self.pull_away.allowance)
    plan_ic_send.longitudinalPlanIC.e2eDeadbandMargin = float(self.e2e_deadband.margin)
    plan_ic_send.longitudinalPlanIC.rainAccelCap = float(self.rain_accel_cap.cap)
    plan_ic_send.longitudinalPlanIC.rainCurveLatScale = float(self.scc.vision.profile_planner.comfort_scale)
    pm.send('longitudinalPlanIC', plan_ic_send)

    self.publish_longitudinal_plan_sp(sm, pm)
