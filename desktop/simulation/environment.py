"""Gymnasium walking task with observations available on the physical robot."""

from collections import deque

import gymnasium as gym
import numpy as np

from .actuator import NO_LOAD_SPEED
from .engine import Simulation
from .model import LEGS, SERVOS
from .policy import (
    COMMAND_SCALE,
    LEGACY_COMMAND_SCALE,
    OBSERVATION_SIZE,
    PERIOD,
    POLICY_SPEED,
    DirectionCommand,
    ObservationHistory,
    action_targets,
    advance_gait_phase,
    gait_frequency,
    gait_prior,
    observation,
)
from .training import (
    DEFAULT_TRAINING_SPEEDS,
    MOTION_GROUPS,
    SPEED_LEVELS,
    CommandSampler,
)

MOVEMENT_EPS = 1e-3

# Instantaneous velocity can look perfect while the robot oscillates in place.
# Reward the net distance actually covered in the commanded direction too.
TERMINAL_PROGRESS_WEIGHT = 2.
SEGMENT_PROGRESS_WEIGHT = 1.5
COMMAND_SEGMENT_SECONDS = 2.
# Mild asymmetry: an in-place forward/back oscillation nets negative, but a
# clumsy exploratory step backward is not so costly that standing still wins.
NEGATIVE_PROGRESS_WEIGHT = 1.5
# Delivered progress is the dominant moving-command term, as in simple
# forward-displacement locomotion rewards. Overspeed earns a little extra.
PROGRESS_WEIGHT = 3.
PROGRESS_CEILING = 1.5
TRACKING_WEIGHT = 1.
ALIVE_REWARD = .3
STABILITY_WEIGHT = 1.
STABILITY_CAP = 1.5
# Smoothness applies to every command; a still stand gets it three times over.
ACTION_RATE_WEIGHT = .1
ACTION_JERK_WEIGHT = .04
JOINT_SPEED_WEIGHT = .02  # per (rad/s)^2, mean over joints
BODY_RATE_WEIGHT = .1  # per (rad/s)^2 of roll + pitch rate
STANDSTILL_SMOOTHNESS_FACTOR = 3.
# Standstill rewards holding the nominal pose with motionless joints, so a
# zero command is scored as "be still", not merely "do not translate".
STILL_POSE_WEIGHT = 1.
STILL_POSE_SCALE = .005  # rad^2: ~0.07 rad RMS pose error scores 1/e
STILLNESS_WEIGHT = 1.
STILLNESS_SCALE = .05  # (rad/s)^2: ~0.22 rad/s RMS joint speed scores 1/e
# The narrow term is ~0 for any policy that is already shaking (a trained
# policy vibrated at 1.4 rad/s RMS while scoring nothing either way), so a
# broad term rewards every reduction in joint speed from there down.
STILLNESS_BROAD_WEIGHT = .5
STILLNESS_BROAD_SCALE = 1.  # (rad/s)^2: ~1 rad/s RMS scores 1/e
# The stand curriculum stage counts an episode as standing when the body ends
# within this horizontal distance of where the standstill began. Path length
# (the old 2 cm test) also counted in-place jiggle: a calm randomized stand
# summed ~29 mm of it while its net drift was 7 mm median, 16 mm worst.
STAND_DRIFT_LIMIT = .04
WINDOW_SECONDS = 1.
NEAR_FALL_WEIGHT = 2.
HEIGHT_WEIGHT = .5
VERTICAL_RATE_WEIGHT = .05
ANGULAR_ACCEL_WEIGHT = .02
GAIT_WEIGHT = .8
FOOT_SLIP_WEIGHT = .2
DUTY_TARGET = .5
# Sim-to-real imperfections are bounded so the task stays learnable.
POSITION_NOISE = .004
VELOCITY_NOISE = .04
STALE_FEEDBACK_PROBABILITY = .05
INITIAL_POSE_NOISE = .015

# Keep the top/base level and stop it from tipping over. A positive roll/pitch
# rate is a strong hint that the body is about to flip, so damp it continuously.
UPRIGHT_WEIGHT = .6
TILT_PENALTY_WEIGHT = .5
ROLL_PITCH_RATE_WEIGHT = .05
# The floor sits below the worst reversal step (PROGRESS_WEIGHT*NEGATIVE_PROGRESS_WEIGHT),
# so clipping cannot erase the backward half of an in-place oscillation.
REWARD_FLOOR = -6.
REWARD_CEILING = 9.
# Every upright step is then shifted up by the floor, so a surviving step is
# never negative. The shift is the same for every surviving behaviour, so it
# leaves all their relative preferences intact; it only guarantees that ending
# the episode early (forfeiting those steps) and paying the fall penalty is
# always worse than staying up, however badly the command is being tracked.
SURVIVAL_OFFSET = -REWARD_FLOOR
FALL_PENALTY = 10.
# What counts as a fall. Tilt is the angle between body-up and world-up, so it
# covers roll, pitch and a full flip alike. Height is the drop of the base
# origin below the settled stand measured at reset (~0.148 m at the stand.json
# nominal). Near-fall shaping ramps in over the band just before each limit.
STAND_HEIGHT = .148
FALL_TILT = .6  # rad, ~34 deg
NEAR_FALL_TILT = .25  # rad, ~14 deg
FALL_HEIGHT_DROP = .055  # m below the stand (~0.093 m absolute)
NEAR_FALL_HEIGHT_DROP = .03  # m below the stand (~0.118 m absolute)
STAND_POSE_WEIGHT = 1.
# Base stability. The quadratic height term and the tilt inside the 0.2-scaled
# posture term were too small to matter (20 mm of sag cost 0.08 per step, 20 deg
# of tilt 0.035), so walking policies settled into a crouch with the shins on
# the floor. These costs apply to every command and are linear so the first
# millimetres and degrees already count.
SAG_WEIGHT = 1.
SAG_SCALE = .04  # m below the stand for the full sag cost (capped there)
BASE_TILT_WEIGHT = .6  # per rad of body tilt
KNEE_CONTACT_WEIGHT = .25  # per lower leg resting its knee end on the floor
# Heading hold for commands without yaw (straight lines and standstill). The
# stand settles twisted (one diagonal carried 59% of the weight), so the
# open-loop trot turned up to 178 deg in 10 s; progress along the start heading
# and the yaw-rate tracking term barely noticed (10 deg of heading error costs
# 1.5% of progress). The cost grows linearly with the angle to the heading held
# since the command began, and sideways velocity is costed as a fraction of
# the commanded speed so the heading cannot be held by crabbing.
HEADING_WEIGHT = 1.
HEADING_SCALE = .5  # rad (~29 deg) for the full heading cost (capped there)
LATERAL_WEIGHT = .5
# Each lower leg is one convex collision hull running from the knee joint
# (link origin) to the toe at about y = -0.112 m in the link frame. Contacts
# near the toe are feet; the rest are the knee end resting on the floor.
FOOT_TIP_Y = -.08
# Diagonal-pair switches are counted over this window for cadence and trot scoring.
ALTERNATION_WINDOW = 2.


def ramp(value, low, high):
    """Return a clipped 0..1 ramp between two thresholds."""
    return float(np.clip((value-low)/(high-low), 0., 1.))


def posture_terms(rotation, tilt, angular_rate, upright_gate=1.):
    """Reward a level base and penalize tilt or roll/pitch spin."""
    return (UPRIGHT_WEIGHT*float(rotation[2, 2])*upright_gate
            - TILT_PENALTY_WEIGHT*float(tilt)
            - ROLL_PITCH_RATE_WEIGHT*float(angular_rate))


def has_fallen(height, tilt, nominal_height=STAND_HEIGHT):
    """Return whether the body has dropped or tipped past recovery.

    Height is judged as the drop below the settled stand, not an absolute value,
    so the threshold tracks the actual stance of the model being trained.
    """
    return (nominal_height - height > FALL_HEIGHT_DROP) or tilt > FALL_TILT


def stability_terms(height, nominal_height, tilt, vertical_rate, angular_acceleration):
    """Return (penalty, near-fall amount) before the hard fall threshold."""
    near_fall = (ramp(tilt, NEAR_FALL_TILT, FALL_TILT)
                 + ramp(nominal_height-height, NEAR_FALL_HEIGHT_DROP, FALL_HEIGHT_DROP))
    height_error = ((height-nominal_height)/.05)**2
    penalty = (NEAR_FALL_WEIGHT*near_fall + HEIGHT_WEIGHT*height_error
               + VERTICAL_RATE_WEIGHT*abs(vertical_rate)
               + ANGULAR_ACCEL_WEIGHT*float(np.linalg.norm(angular_acceleration)))
    return penalty, near_fall


def heading_hold_terms(command, body_command, velocity, heading_drift):
    """Return (cost, heading error rad, sideways speed m/s) for a no-yaw command.

    `body_command` is the command re-aimed at the held heading in the current
    body frame and `velocity` the body-frame velocity; `heading_drift` is the
    current yaw minus the held heading. Yaw commands curve on purpose and cost 0.
    """
    command = np.asarray(command, dtype=float)
    if abs(command[2]) > MOVEMENT_EPS:
        return 0., 0., 0.
    error = float((heading_drift + np.pi) % (2*np.pi) - np.pi)
    cost = HEADING_WEIGHT*min(1., abs(error)/HEADING_SCALE)
    lateral = 0.
    target_speed = float(np.linalg.norm(command[:2]))
    if target_speed > MOVEMENT_EPS:
        direction = np.asarray(body_command[:2], dtype=float)/target_speed
        lateral = float(direction[0]*velocity[1] - direction[1]*velocity[0])
        cost += LATERAL_WEIGHT*min(1., abs(lateral)/max(target_speed, .05))
    return cost, error, lateral


def base_stability_cost(height, nominal_height, tilt, knee_count):
    """Return (cost, sag): linear costs for sinking, tilting and resting on knees."""
    sag = max(0., float(nominal_height - height))
    cost = (SAG_WEIGHT*min(1., sag/SAG_SCALE) + BASE_TILT_WEIGHT*float(tilt)
            + KNEE_CONTACT_WEIGHT*int(knee_count))
    return cost, sag


def foot_geometries(sim):
    """Map each leg to the collision geom ids used for contact scoring."""
    geometries = {}
    for leg in LEGS:
        prefix = f"{leg}_leg_link_collision_"
        geometries[leg] = np.array(
            [index for index in range(sim.model.ngeom)
             if sim.model.geom(index).name.startswith(prefix)], dtype=int)
    return geometries


def standstill_pose_penalty(command, positions, nominal):
    """Keep the nominal stand when no motion is requested."""
    if np.any(np.abs(np.asarray(command, dtype=float)) > MOVEMENT_EPS):
        return 0.
    error = np.mean(np.square(np.asarray(positions, dtype=float)
                              - np.asarray(nominal, dtype=float)))
    return STAND_POSE_WEIGHT*float(error)


def movement_deficit(command, velocity, yaw_speed):
    """Return the unmet fraction (0..2) of a requested translation and yaw.

    Zero for standstill commands or perfect tracking; 1 when a requested motion
    axis is ignored; 2 when both translation and yaw are ignored.
    """
    command = np.asarray(command, dtype=float)
    velocity = np.asarray(velocity, dtype=float)
    speed = float(np.linalg.norm(command[:2]))
    deficit = 0.
    if speed > MOVEMENT_EPS:
        progress = float(np.dot(velocity[:2], command[:2]) / speed)
        deficit += min(1., max(0., speed - progress) / speed)
    yaw = float(command[2])
    if abs(yaw) > MOVEMENT_EPS:
        yaw_progress = float(yaw_speed) if yaw > 0 else -float(yaw_speed)
        deficit += min(1., max(0., abs(yaw) - yaw_progress) / abs(yaw))
    return deficit


def command_success_gate(progress_ratio, moving=True):
    """Return delivered command progress (0..1), or 0 for standstill."""
    return float(np.clip(progress_ratio, 0., 1.)) if moving else 0.


def speed_error_ratio(command, velocity):
    """Return absolute horizontal speed error divided by the requested speed."""
    speed = float(np.linalg.norm(np.asarray(command, dtype=float)[:2]))
    if speed <= MOVEMENT_EPS:
        return 0.
    measured = float(np.linalg.norm(np.asarray(velocity, dtype=float)[:2]))
    return abs(measured-speed)/max(speed, .02)


def weighted_progress(progress_ratio):
    """Reward forward progress normally and penalize backward progress more."""
    ratio = float(progress_ratio)
    return ratio if ratio >= 0 else NEGATIVE_PROGRESS_WEIGHT*ratio


def world_command(command, rotation=None):
    """Map a body-frame horizontal command into world coordinates at a pose."""
    command = np.asarray(command, dtype=float)
    if rotation is None:
        return command[:2].copy()
    rotation = np.asarray(rotation, dtype=float).reshape(3, 3)
    yaw = np.arctan2(rotation[1, 0], rotation[0, 0])
    c, s = np.cos(yaw), np.sin(yaw)
    return np.array([c*command[0]-s*command[1], s*command[0]+c*command[1]])


def directional_progress(command, displacement, dt=PERIOD):
    """Return signed metres along a command and the expected metres for `dt`.

    `command` and `displacement` must use the same frame. A command of 0.1 m/s
    for 0.05 s expects 0.005 m; moving backward returns negative progress.
    Zero commands have no expected progress and cannot score direction.
    """
    command = np.asarray(command, dtype=float)
    displacement = np.asarray(displacement, dtype=float)
    speed = float(np.linalg.norm(command[:2]))
    if speed <= MOVEMENT_EPS:
        return 0., 0.
    progress = float(np.dot(displacement[:2], command[:2]) / speed)
    return progress, speed*float(dt)


def progress_from_step(command, rotation, displacement, command_world=None, dt=PERIOD):
    """Measure progress in the frame implied by the command.

    Pure translation is judged in the world against the direction requested at
    reset. Translation combined with yaw is judged in the body frame, because
    the intended world path curves as the robot turns.
    """
    command = np.asarray(command, dtype=float)
    rotation = np.asarray(rotation, dtype=float).reshape(3, 3)
    displacement = np.asarray(displacement, dtype=float)
    if abs(command[2]) > MOVEMENT_EPS:
        return directional_progress(command[:2], rotation.T @ displacement, dt)
    heading = command_world if command_world is not None else command
    return directional_progress(heading, displacement, dt)


def standstill_drift(command, displacement):
    """Return horizontal drift for a zero command, and zero for moving commands."""
    command = np.asarray(command, dtype=float)
    displacement = np.asarray(displacement, dtype=float)
    if np.any(np.abs(command) > MOVEMENT_EPS):
        return 0.
    return float(np.linalg.norm(displacement[:2]))


DIAGONAL_PAIRS = (("front_right", "back_left"), ("back_right", "front_left"))


def foot_positions(sim, geometries):
    """Return the mean collision position of each leg's foot geometry."""
    return {leg: (sim.data.geom_xpos[ids].mean(axis=0) if len(ids)
                  else np.zeros(3)) for leg, ids in geometries.items()}


def _is_toe(sim, geom, contact):
    """Whether a floor contact on a lower-leg hull lies at the toe end."""
    model = getattr(sim, "model", None)
    if model is None or not hasattr(model, "geom_bodyid"):
        return True
    body = int(model.geom_bodyid[geom])
    local = (sim.data.xmat[body].reshape(3, 3).T
             @ (np.asarray(contact.pos, dtype=float) - sim.data.xpos[body]))
    return float(local[1]) < FOOT_TIP_Y


def floor_contacts(sim, geometries):
    """Yield (leg, geom, contact, at_toe) for every leg/floor contact."""
    by_geom = {int(geom): leg for leg, ids in geometries.items() for geom in ids}
    contacts = getattr(sim.data, "contact", [])
    for contact in contacts[:getattr(sim.data, "ncon", 0)]:
        if int(contact.geom1) == sim.floor_id:
            geom = int(contact.geom2)
        elif int(contact.geom2) == sim.floor_id:
            geom = int(contact.geom1)
        else:
            continue
        if geom in by_geom:
            yield by_geom[geom], geom, contact, _is_toe(sim, geom, contact)


def contact_states(sim, geometries):
    """Return legs touching the floor anywhere; self collisions are not support.

    A leg resting its knee end is grounded, not swinging, so it can never pass
    for the lifted half of a trot; knee_contacts() reports and costs it apart.
    """
    touching = {leg: False for leg in geometries}
    for leg, _geom, _contact, _at_toe in floor_contacts(sim, geometries):
        touching[leg] = True
    return touching


def knee_contacts(sim, geometries):
    """Return lower legs resting their knee end, not the toe, on the floor."""
    resting = {leg: False for leg in geometries}
    for leg, _geom, _contact, at_toe in floor_contacts(sim, geometries):
        resting[leg] = resting[leg] or not at_toe
    return resting


class DiagonalAlternations:
    """Count switches between clean diagonal supports over a sliding window.

    A trot passes through samples with three or four feet down between the
    two diagonal stances, so the last clean pair is remembered across them
    and forgotten only once it is older than the window.
    """

    def __init__(self, window=ALTERNATION_WINDOW):
        self.window = window
        self.times = deque()
        self.last_pair = None
        self.last_time = None

    def clear(self):
        self.times.clear()
        self.last_pair = self.last_time = None

    def update(self, contacts, now):
        legs = tuple(contacts)
        pair = next((index for index, diagonal in enumerate(DIAGONAL_PAIRS)
                     if all(contacts.get(leg, False) for leg in diagonal)
                     and all(not contacts[leg] for leg in legs if leg not in diagonal)), None)
        if pair is not None:
            if self.last_pair is not None and self.last_pair != pair:
                self.times.append(now)
            self.last_pair, self.last_time = pair, now
        while self.times and self.times[0] <= now-self.window:
            self.times.popleft()
        if self.last_time is not None and self.last_time <= now-self.window:
            self.last_pair = self.last_time = None
        return len(self.times)


def foot_contact_speeds(sim, geometries):
    """Horizontal speed of the foot material at actual ground contact points.

    A planted toe can rotate its lower-leg geometry without slipping. Geometry
    centroid displacement would incorrectly penalize that normal stance motion.
    """
    speeds = {leg: [] for leg in geometries}
    for leg, geom, contact, _at_toe in floor_contacts(sim, geometries):
        velocity = np.zeros(6)
        sim.mj.mj_objectVelocity(sim.model, sim.data, sim.mj.mjtObj.mjOBJ_GEOM,
                                 geom, velocity, 0)
        point_velocity = velocity[3:] + np.cross(
            velocity[:3], contact.pos-sim.data.geom_xpos[geom])
        speeds[leg].append(float(np.linalg.norm(point_velocity[:2])))
    return {leg: float(np.mean(values)) for leg, values in speeds.items() if values}


def gait_pattern_terms(contacts, positions, previous_positions, steps, target_speed,
                       dt=PERIOD, *, contact_counts=None, phase=0., alternations=0,
                       contact_speeds=None, ground_height=0.):
    """Score real footfall patterns: diagonal support, swing, duty and slip."""
    legs = tuple(contacts)
    if not legs:
        return 0., 0., {"diagonal_coherence": 0., "support_contacts": 0,
                        "swing_clearance": 0., "duty_error": 0., "foot_slip": 0.}
    touching = {leg: bool(contacts.get(leg, False)) for leg in legs}
    support = sum(touching.values())
    left = int(touching.get("front_left", False)) + int(touching.get("back_left", False))
    right = int(touching.get("front_right", False)) + int(touching.get("back_right", False))
    if target_speed <= MOVEMENT_EPS:
        score = .7*(support/max(1, len(legs))) + .3*(1. - abs(left-right)/max(1, len(legs)))
        return (float(np.clip(score, -1., 1.)), 0.,
                {"diagonal_coherence": 0., "support_contacts": support,
                 "swing_clearance": 0., "duty_error": 0., "foot_slip": 0.})

    diagonal_a = int(touching.get("front_right", False)) + int(touching.get("back_left", False))
    diagonal_b = int(touching.get("back_right", False)) + int(touching.get("front_left", False))
    pair_balance = 1. - (abs(int(touching.get("front_right", False))
                             - int(touching.get("back_left", False)))
                         + abs(int(touching.get("back_right", False))
                               - int(touching.get("front_left", False))))/2.
    pair_coherence = 0. if not support else float(np.clip(
        .5*(abs(diagonal_a-diagonal_b)/2.) + .5*pair_balance, 0., 1.))
    support_score = 1. - min(1., abs(support-2)/2.)
    desired_a = np.sin(phase) >= 0.
    expected = {leg: (desired_a if leg in DIAGONAL_PAIRS[0] else not desired_a)
                for leg in legs}
    # Score only the phase-selected swing pair, measured above the actual
    # ground plane. Comparing feet with the lowest foot lets a bobbing body
    # manufacture apparent clearance without a consistent lift trajectory.
    swing = [float(np.asarray(positions[leg])[2]) - ground_height for leg in legs
             if not touching[leg] and not expected[leg] and leg in positions]
    clearance = (float(np.mean([ramp(height, .01, .06) for height in swing]))
                 if swing else 0.)
    # Counts and steps refer to the same rolling window, including this sample.
    counts = contact_counts if contact_counts is not None else touching
    duty_error = float(np.mean([abs(counts[leg]/max(1, steps) - DUTY_TARGET)
                                for leg in legs]))
    duty_score = 1. - min(1., duty_error/(1.-DUTY_TARGET))
    phase_match = float(np.mean([touching[leg] == expected[leg] for leg in legs]))
    # Static diagonal support cannot pass as a trot. Two switches establish
    # that both diagonal pairs have actually taken a stance.
    coherence = pair_coherence * min(1., alternations/2.) * phase_match
    score = (.1*support_score + .2*phase_match + .4*coherence
             + .15*clearance + .15*duty_score)
    slip = (float(np.mean([np.linalg.norm((np.asarray(positions[leg])
                                           - np.asarray(previous_positions[leg]))[:2])/dt
                           for leg in legs if touching[leg] and leg in positions
                           and leg in previous_positions])) if support else 0.)
    if contact_speeds is not None:
        slip = float(np.mean(list(contact_speeds.values()))) if contact_speeds else 0.
    penalty = FOOT_SLIP_WEIGHT*min(slip/max(target_speed, .05), 1.)
    metrics = {"diagonal_coherence": coherence, "support_contacts": support,
               "swing_clearance": clearance, "duty_error": duty_error,
               "foot_slip": slip}
    return float(np.clip(score, -1., 1.)), penalty, metrics


class WalkingEnv(gym.Env):
    metadata = {"render_modes": []}

    def __init__(self, *, profile=None, randomize=True, episode_seconds=10,
                 motions=MOTION_GROUPS, speed_levels=SPEED_LEVELS,
                 forward_speed=DEFAULT_TRAINING_SPEEDS[0],
                 side_speed=DEFAULT_TRAINING_SPEEDS[1],
                 turn_speed=DEFAULT_TRAINING_SPEEDS[2], curriculum=False, policy_version=3,
                 gait_prior=True, command_scale=None):
        self.sim = Simulation(profile=profile)
        # Legacy (pre-balance) policies always saw raw commands.
        self.command_scale = tuple(
            command_scale if command_scale is not None and policy_version >= 3
            else COMMAND_SCALE if policy_version >= 3 else LEGACY_COMMAND_SCALE)
        # Only phased policies have the clock that drives the trot prior.
        self.gait_prior = bool(gait_prior) and policy_version >= 2
        self.sim.reset_grounded()
        self.randomize = randomize
        self.max_steps = round(episode_seconds/PERIOD)
        self.substeps = round(PERIOD/self.sim.model.opt.timestep)
        self.command_sampler = CommandSampler(motions, speed_levels,
                                          forward_speed=forward_speed,
                                          side_speed=side_speed, turn_speed=turn_speed,
                                          curriculum=curriculum)
        self.commands = self.command_sampler.evaluation_commands()
        self.action_space = gym.spaces.Box(-1., 1., shape=(12,), dtype=np.float32)
        self.policy_version = policy_version
        observation_size = {1: 39, 2: 41, 3: OBSERVATION_SIZE}[policy_version]
        self.observation_space = gym.spaces.Box(-np.inf, np.inf, shape=(observation_size,),
                                              dtype=np.float32)
        self.base_friction = self.sim.model.geom_friction.copy()
        self.foot_geoms = foot_geometries(self.sim)
        self.window_length = max(1, round(WINDOW_SECONDS/PERIOD))
        self.command_segment_steps = max(1, round(COMMAND_SEGMENT_SECONDS/PERIOD))

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        self.sim.model.geom_friction[:] = self.base_friction
        self.sim.reset_grounded()
        if self.randomize:
            self.sim.apply_pose_offset(self.np_random.normal(0., INITIAL_POSE_NOISE, 12))
            self.sim.randomize_dynamics(self.np_random)
            self.sim.model.geom_friction[:] = self.base_friction
            self.sim.model.geom_friction[:, 0] *= self.np_random.uniform(.7, 1.3)
            self.position_noise = self.np_random.uniform(0., POSITION_NOISE)
            self.velocity_noise = self.np_random.uniform(0., VELOCITY_NOISE)
            self.stale_probability = self.np_random.uniform(0., STALE_FEEDBACK_PROBABILITY)
        else:
            self.sim.strength = 1.
            self.position_noise = self.velocity_noise = self.stale_probability = 0.
        self.nominal_height = float(self.sim.data.body("base").xpos[2])
        self.command = np.asarray((options or {})["command"] if "command" in (options or {})
                                  else self.command_sampler.sample(self.np_random), dtype=float)
        self.fixed_command = "command" in (options or {})
        rotation = self.sim.data.body("base").xmat.reshape(3, 3)
        self.command_world = world_command(self.command, rotation)
        self.direction_command = DirectionCommand()
        self.direction_command.resolve(self.command, np.arctan2(rotation[1, 0], rotation[0, 0]))
        self.progress_sum = self.expected_sum = 0.
        self.drift_sum = 0.
        self.standstill_origin = self.sim.data.body("base").xpos[:2].copy()
        self.command_delivery = []
        self.episode_gait = []
        self.segment_progress = self.segment_expected = 0.
        self.progress_window = deque(maxlen=self.window_length)
        self.gait_phase = 0.
        self.previous_angular_rate = self.sim.data.qvel[3:5].copy()
        self.contact_counts = {leg: 0 for leg in LEGS}
        self.contact_window = deque(maxlen=max(1, round(2./PERIOD)))
        self.alternations = 0
        self.diagonal_switches = DiagonalAlternations()
        self.previous_foot_positions = self._foot_positions()
        self.previous_q = self.sim.positions.copy()
        self.observed_positions = self.previous_q + self.np_random.normal(
            0., self.position_noise, 12)
        self.previous_observed_positions = self.observed_positions.copy()
        self.last_observation = None
        self.previous_action = np.zeros(12)
        self.previous_previous_action = np.zeros(12)
        self.previous_target = self.sim.positions.copy()
        self.steps = 0
        self.history = ObservationHistory()
        obs = self._observation(self.observed_positions, self.previous_observed_positions,
                                self.previous_action)
        self.last_observation = obs
        return obs, {}

    def _foot_positions(self):
        return foot_positions(self.sim, self.foot_geoms)

    def _contacts(self):
        return contact_states(self.sim, self.foot_geoms)

    def _gait_terms(self, target_speed):
        """Return (score, slip penalty, metrics) from simulated foot contacts."""
        positions = self._foot_positions()
        contacts = self._contacts()
        self.contact_window.append(contacts)
        self.contact_counts = {leg: sum(sample[leg] for sample in self.contact_window)
                               for leg in LEGS}
        self.alternations = self.diagonal_switches.update(contacts, (self.steps+1)*PERIOD)
        score, penalty, details = gait_pattern_terms(
            contacts, positions, self.previous_foot_positions, len(self.contact_window), target_speed,
            contact_counts=self.contact_counts, phase=self.gait_phase,
            alternations=self.alternations,
            contact_speeds=foot_contact_speeds(self.sim, self.foot_geoms),
            ground_height=float(self.sim.data.geom_xpos[self.sim.floor_id, 2]))
        details["measured_cadence_hz"] = self.alternations/(2*len(self.contact_window)*PERIOD)
        self.previous_foot_positions = positions
        return score, penalty, details

    def _observation(self, q, previous_q, action):
        kwargs = {"phase": self.gait_phase} if self.policy_version >= 2 else {}
        if self.policy_version >= 3:
            rotation = self.sim.data.body("base").xmat.reshape(3, 3)
            gravity = -rotation[2, :].copy()
            angular_velocity = self.sim.data.qvel[3:6].copy()
            if self.randomize:
                gravity += self.np_random.normal(0., .005, 3)
                gravity /= np.linalg.norm(gravity)
                angular_velocity += self.np_random.normal(0., .02, 3)
            kwargs.update(gravity=gravity, angular_velocity=angular_velocity)
        rotation = self.sim.data.body("base").xmat.reshape(3, 3)
        command = self.direction_command.resolve(
            self.command, np.arctan2(rotation[1, 0], rotation[0, 0]))
        frame = observation(q, previous_q, action, command,
                            command_scale=self.command_scale, **kwargs)
        return self.history.append(frame) if self.policy_version >= 3 else frame

    def _observe(self, action):
        """Build the next policy observation, including bounded sensor imperfection."""
        true_positions = self.sim.positions.copy()
        if self.randomize:
            noisy_positions = true_positions + self.np_random.normal(
                0., self.position_noise, 12)
            stale = self.np_random.random() < self.stale_probability
        else:
            noisy_positions, stale = true_positions, False
        if stale:
            noisy_positions = self.observed_positions.copy()
        # Keep the action, command and clock current even with stale joint data.
        obs = self._observation(noisy_positions, self.observed_positions, action)
        if self.randomize and self.velocity_noise:
            start = len(obs)-47+12 if self.policy_version >= 3 else 12
            obs[start:start+12] = np.clip(
                obs[start:start+12] + self.np_random.normal(
                    0., self.velocity_noise/NO_LOAD_SPEED, 12), -1., 1.)
            if self.policy_version >= 3:
                self.history.frames[-1][12:24] = obs[start:start+12]
        self.observed_positions = noisy_positions
        self.last_observation = obs
        return obs

    def step(self, action):
        prior = gait_prior(self.gait_phase, self.command) if self.gait_prior else None
        targets = action_targets(action, self.previous_target, self.sim.bounds, self.sim.initial,
                                 prior=prior)
        self.sim.command(SERVOS, targets, POLICY_SPEED, 1023)
        before = self.sim.data.body("base").xpos.copy()
        self.sim.step(self.substeps)
        body = self.sim.data.body("base")
        rotation = body.xmat.reshape(3, 3)
        body_command = self.direction_command.resolve(
            self.command, np.arctan2(rotation[1, 0], rotation[0, 0]))
        velocity = rotation.T @ ((body.xpos-before)/PERIOD)
        yaw_speed = self.sim.data.qvel[5]
        heading_cost, heading_error, lateral_speed = heading_hold_terms(
            self.command, body_command, velocity,
            np.arctan2(rotation[1, 0], rotation[0, 0]) - self.direction_command.heading)
        tracking = np.exp(-np.sum((velocity[:2]-body_command[:2])**2)
                          / max(.025, .5*np.linalg.norm(self.command[:2]))**2
                          -(yaw_speed-self.command[2])**2/.2**2)
        deficit = movement_deficit(body_command, velocity, yaw_speed)
        target_speed = float(np.linalg.norm(self.command[:2]))
        translating = target_speed > MOVEMENT_EPS
        moving = translating or abs(self.command[2]) > MOVEMENT_EPS
        world_displacement = body.xpos - before
        progress, expected = progress_from_step(
            self.command, rotation, world_displacement, self.command_world)
        self.progress_sum += progress
        self.expected_sum += expected
        self.segment_progress += progress
        self.segment_expected += expected
        raw_progress_ratio = progress/expected if expected > 0 else 0.
        progress_ratio = float(np.clip(raw_progress_ratio, -1., 1.))
        delivered = [raw_progress_ratio] if translating else []
        if abs(self.command[2]) > MOVEMENT_EPS:
            delivered.append(float(yaw_speed/self.command[2]))
        raw_delivery = min(delivered) if delivered else 0.
        delivered_ratio = float(np.clip(raw_delivery, -1., 1.))
        if moving:
            self.progress_window.append(raw_delivery)
        # Pad startup with zero credit: a single favorable sample is not sustained travel.
        window_ratio = float(np.clip(sum(self.progress_window)/self.window_length, -1., 1.))
        success = command_success_gate(window_ratio, moving)
        speed_error = speed_error_ratio(self.command, velocity)
        truncated = self.steps + 1 >= self.max_steps
        metrics = self.sim.metrics()
        fallen = has_fallen(metrics["height"], metrics["tilt"], self.nominal_height)
        angular_acceleration = ((self.sim.data.qvel[3:5]-self.previous_angular_rate)/PERIOD)
        stability_penalty, near_fall = stability_terms(
            metrics["height"], self.nominal_height, metrics["tilt"],
            self.sim.data.qvel[2], angular_acceleration)
        upright_gate = .5 + .5*success if moving else 1.
        posture = posture_terms(rotation, metrics["tilt"],
                                np.linalg.norm(self.sim.data.qvel[3:5]), upright_gate)
        gait_score, slip_penalty, gait_details = self._gait_terms(
            max(target_speed, .1*abs(self.command[2])))
        if moving:
            self.command_delivery.append(delivered_ratio)
            self.episode_gait.append(gait_details["diagonal_coherence"])
        cadence = gait_frequency(self.command, legacy=self.policy_version == 2)
        body_oscillation = float(np.clip(
            abs(self.sim.data.qvel[2])/.2 + np.linalg.norm(angular_acceleration)/8., 0., 1.))
        stand_penalty = standstill_pose_penalty(
            self.command, self.sim.positions, self.sim.initial)
        action_change = np.asarray(action)-self.previous_action
        action_jerk = action_change-(self.previous_action-self.previous_previous_action)
        # Moving commands: delivered progress dominates and is paid from the
        # first step, so a stationary policy earns only the small alive bonus
        # while any progress earns clearly more. Tracking and gait shaping are
        # never gated on success, which would hide them until walking emerged.
        progress_term = weighted_progress(float(np.clip(raw_delivery, -1., PROGRESS_CEILING)))
        joint_speed = float(np.mean(np.square(self.sim.velocities)))
        body_rate = float(np.sum(np.square(self.sim.data.qvel[3:5])))
        if moving:
            task = (PROGRESS_WEIGHT*progress_term + TRACKING_WEIGHT*tracking
                    + GAIT_WEIGHT*gait_score)
        else:
            pose_error = float(np.mean(np.square(self.sim.positions - self.sim.initial)))
            task = (tracking + .5*gait_score
                    + STILL_POSE_WEIGHT*float(np.exp(-pose_error/STILL_POSE_SCALE))
                    + STILLNESS_WEIGHT*float(np.exp(-joint_speed/STILLNESS_SCALE))
                    + STILLNESS_BROAD_WEIGHT*float(np.exp(-joint_speed/STILLNESS_BROAD_SCALE)))
        smoothness = (ACTION_RATE_WEIGHT*min(4., float(np.mean(np.square(action_change))))
                      + ACTION_JERK_WEIGHT*min(16., float(np.mean(np.square(action_jerk))))
                      + JOINT_SPEED_WEIGHT*min(10., joint_speed)
                      + BODY_RATE_WEIGHT*min(4., body_rate))
        if not moving:
            smoothness *= STANDSTILL_SMOOTHNESS_FACTOR
        knees = knee_contacts(self.sim, self.foot_geoms)
        base_cost, sag = base_stability_cost(
            metrics["height"], self.nominal_height, metrics["tilt"], sum(knees.values()))
        costs = (.02*float(np.mean(np.square(np.clip(action, -1, 1)))) + smoothness
                 + min(.2, slip_penalty) + min(.2, stand_penalty)
                 + min(STABILITY_CAP, STABILITY_WEIGHT*stability_penalty)
                 + base_cost + heading_cost)
        reward = float(np.clip(ALIVE_REWARD + task + .2*posture - costs,
                               REWARD_FLOOR, REWARD_CEILING))
        if fallen:
            reward = -FALL_PENALTY
        # A completed command segment must make net progress before the command
        # changes. This catches policies that rotate between favorable velocity
        # samples but do not actually travel along the requested direction.
        segment_boundary = (self.steps + 1) % self.command_segment_steps == 0
        segment_bonus = 0.
        if (segment_boundary or truncated) and self.segment_expected > 0:
            segment_ratio = float(np.clip(
                self.segment_progress/self.segment_expected, -1., 1.))
            segment_bonus = SEGMENT_PROGRESS_WEIGHT*weighted_progress(segment_ratio)
        if not fallen:
            reward = float(np.clip(reward + segment_bonus, REWARD_FLOOR, REWARD_CEILING))
        if segment_boundary or truncated:
            self.segment_progress = self.segment_expected = 0.
        # A completed fixed-command episode must finish where it was going, not
        # merely show good instantaneous velocity on the final step.
        if truncated and not fallen and self.fixed_command and self.expected_sum > 0:
            net_ratio = float(np.clip(self.progress_sum/self.expected_sum, -1., 1.))
            reward = float(np.clip(
                reward + TERMINAL_PROGRESS_WEIGHT*weighted_progress(net_ratio),
                REWARD_FLOOR, REWARD_CEILING))
        if not fallen:
            reward += SURVIVAL_OFFSET
        drift = standstill_drift(self.command, world_displacement)
        self.drift_sum += drift
        # Match progress: fixed world heading for pure translation, body frame
        # for a command whose intended path curves while turning.
        cross_track = 0.
        if translating:
            heading = self.command[:2] if abs(self.command[2]) > MOVEMENT_EPS else self.command_world
            travel = velocity[:2] if abs(self.command[2]) > MOVEMENT_EPS else world_displacement[:2]/PERIOD
            heading_norm = float(np.linalg.norm(heading))
            if heading_norm > 0.:
                cross_track = float((heading[0]*travel[1]-heading[1]*travel[0])/heading_norm)
        metrics.update({
            "progress": progress, "expected_progress": expected,
            "yaw_progress": float(np.sign(self.command[2])*yaw_speed*PERIOD),
            "progress_ratio": progress_ratio, "net_progress": self.progress_sum,
            "movement_deficit": deficit, "speed_error_ratio": speed_error,
            "joint_speed_rms": float(np.sqrt(joint_speed)), "smoothness_cost": smoothness,
            "expected_total": self.expected_sum, "target_speed": target_speed,
            "body_speed": float(np.linalg.norm(velocity[:2])),
            "translation_velocity_error": float(np.linalg.norm(velocity[:2]-body_command[:2])),
            "cross_track_velocity": cross_track,
            "yaw_velocity_error": float(abs(yaw_speed-self.command[2])),
            "standstill_drift": drift,
            "near_fall": near_fall, "gait_score": gait_score,
            "base_sag": sag, "knee_contacts": int(sum(knees.values())),
            "base_stability_cost": base_cost,
            "heading_error": heading_error, "lateral_speed": lateral_speed,
            "heading_cost": heading_cost,
            "gait_percent": round(100*gait_details["diagonal_coherence"]),
            "cadence_hz": gait_details["measured_cadence_hz"],
            "target_cadence_hz": cadence, "gait_phase": self.gait_phase,
            "body_oscillation": body_oscillation,
            "segment_progress_bonus": segment_bonus,
            **gait_details,
        })
        # The elapsed interval was executed with the current command.
        self.gait_phase = advance_gait_phase(self.gait_phase, self.command,
                                             legacy=self.policy_version == 2)
        # Teach transitions and neutral commands within an episode as well.
        if not self.fixed_command and segment_boundary:
            self.set_command(self.command_sampler.sample(self.np_random), refresh_observation=False)
        obs = self._observe(action)
        metrics["gait_phase"] = self.gait_phase
        self.previous_q = self.sim.positions.copy()
        self.previous_angular_rate = self.sim.data.qvel[3:5].copy()
        self.previous_previous_action = self.previous_action.copy()
        self.previous_action = np.clip(action, -1, 1)
        self.previous_target = targets
        self.steps += 1
        if (fallen or truncated) and not self.fixed_command:
            standstill_drift_net = float(np.linalg.norm(
                self.sim.data.body("base").xpos[:2] - self.standstill_origin))
            self.command_sampler.record_outcome(
                not fallen, (float(np.mean(self.command_delivery)) if self.command_delivery
                             else float(standstill_drift_net <= STAND_DRIFT_LIMIT)),
                float(np.mean(self.episode_gait)) if self.episode_gait else 0.)
        metrics["curriculum_stage"] = self.command_sampler.stage
        return obs, reward, bool(fallen), truncated, metrics

    def set_command(self, command, *, refresh_observation=True):
        """Change intent without resetting physics, policy history, or gait phase."""
        command = np.asarray(command, dtype=float)
        if command.shape != (3,) or not np.isfinite(command).all():
            raise ValueError("Expected a finite three-axis command")
        if np.array_equal(command, self.command):
            return self.last_observation
        self.command = command.copy()
        # A new standstill stretch measures its drift from here.
        self.standstill_origin = self.sim.data.body("base").xpos[:2].copy()
        rotation = self.sim.data.body("base").xmat.reshape(3, 3)
        self.command_world = world_command(command, rotation)
        self.direction_command.resolve(command, np.arctan2(rotation[1, 0], rotation[0, 0]))
        self.progress_window.clear()
        self.segment_progress = self.segment_expected = 0.
        self.contact_window.clear()
        self.diagonal_switches.clear()
        # Update the current frame, preserving the preceding history samples.
        if refresh_observation:
            if self.policy_version >= 3:
                self.history.frames[-1][36:39] = command*np.asarray(self.command_scale)
                self.last_observation = np.concatenate(self.history.frames)
            else:
                self.last_observation[36:39] = command*np.asarray(self.command_scale)
        return self.last_observation

    def get_curriculum_state(self):
        return self.command_sampler.state()

    def restore_curriculum_state(self, state):
        self.command_sampler.restore(state)
