"""Gymnasium walking task with observations available on the physical robot."""

from collections import deque

import gymnasium as gym
import numpy as np

from .actuator import NO_LOAD_SPEED
from .engine import Simulation
from .model import LEGS, SERVOS
from .policy import (PERIOD, POLICY_SPEED, action_targets, advance_gait_phase,
                     gait_frequency, observation)
from .training import (
    DEFAULT_TRAINING_SPEEDS,
    MOTION_GROUPS,
    SPEED_LEVELS,
    CommandSampler,
)

# Standing still is only correct for a zero velocity command. A requested but
# undelivered motion must not be paid for by uprightness and a lax tracking exp.
MOVEMENT_DEFICIT_WEIGHT = 2.
MOVEMENT_EPS = 1e-3

# Instantaneous velocity can look perfect while the robot oscillates in place.
# Reward the net distance actually covered in the commanded direction too.
DIRECTIONAL_PROGRESS_WEIGHT = 1.
TERMINAL_PROGRESS_WEIGHT = 2.
SEGMENT_PROGRESS_WEIGHT = 1.5
COMMAND_SEGMENT_SECONDS = 2.
NEGATIVE_PROGRESS_WEIGHT = 2.
COMMAND_SUCCESS_WEIGHT = 2.
COMMAND_FAILURE_WEIGHT = 3.
WINDOW_SECONDS = 1.
WINDOW_PROGRESS_WEIGHT = .5
SPEED_ERROR_WEIGHT = 1.
NEAR_FALL_WEIGHT = 2.
HEIGHT_WEIGHT = .5
VERTICAL_RATE_WEIGHT = .05
ANGULAR_ACCEL_WEIGHT = .02
GAIT_WEIGHT = .4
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
FALL_PENALTY = 5.
STAND_POSE_WEIGHT = 1.


def ramp(value, low, high):
    """Return a clipped 0..1 ramp between two thresholds."""
    return float(np.clip((value-low)/(high-low), 0., 1.))


def posture_terms(rotation, tilt, angular_rate, upright_gate=1.):
    """Reward a level base and penalize tilt or roll/pitch spin."""
    return (UPRIGHT_WEIGHT*float(rotation[2, 2])*upright_gate
            - TILT_PENALTY_WEIGHT*float(tilt)
            - ROLL_PITCH_RATE_WEIGHT*float(angular_rate))


def stability_terms(height, nominal_height, tilt, vertical_rate, angular_acceleration):
    """Return (penalty, near-fall amount) before the hard fall threshold."""
    near_fall = ramp(tilt, .35, .9) + ramp(.11-height, 0., .045)
    height_error = ((height-nominal_height)/.05)**2
    penalty = (NEAR_FALL_WEIGHT*near_fall + HEIGHT_WEIGHT*height_error
               + VERTICAL_RATE_WEIGHT*abs(vertical_rate)
               + ANGULAR_ACCEL_WEIGHT*float(np.linalg.norm(angular_acceleration)))
    return penalty, near_fall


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
    return rotation[:2, :2] @ command[:2]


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


def contact_states(sim, geometries):
    """Return which feet currently touch any collision geometry."""
    contact_geoms = set()
    contacts = getattr(sim.data, "contact", [])
    for contact in contacts[:getattr(sim.data, "ncon", 0)]:
        contact_geoms.add(int(contact.geom1))
        contact_geoms.add(int(contact.geom2))
    return {leg: bool(contact_geoms.intersection(ids.tolist()))
            for leg, ids in geometries.items()}


def gait_pattern_terms(contacts, positions, previous_positions, steps, target_speed,
                       dt=PERIOD):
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
    coherence = 0. if not support else float(np.clip(
        .5*(abs(diagonal_a-diagonal_b)/2.) + .5*pair_balance, 0., 1.))
    support_score = 1. - min(1., abs(support-2)/2.)
    lowest = min(float(np.asarray(positions.get(leg, np.zeros(3)))[2]) for leg in legs)
    swing = [float(np.asarray(positions[leg])[2]) for leg in legs
             if not touching[leg] and leg in positions]
    clearance = (float(np.mean([ramp(height-lowest, .01, .06) for height in swing]))
                 if swing else 0.)
    duty_error = float(np.mean([abs(touching[leg]/(max(1, steps)+1) - DUTY_TARGET)
                                for leg in legs]))
    duty_score = 1. - min(1., duty_error/(1.-DUTY_TARGET))
    score = (.35*support_score + .35*coherence + .15*clearance + .15*duty_score)
    slip = (float(np.mean([np.linalg.norm((np.asarray(positions[leg])
                                           - np.asarray(previous_positions[leg]))[:2])/dt
                           for leg in legs if touching[leg] and leg in positions
                           and leg in previous_positions])) if support else 0.)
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
                 turn_speed=DEFAULT_TRAINING_SPEEDS[2], curriculum=False):
        self.sim = Simulation(profile=profile)
        self.randomize = randomize
        self.max_steps = round(episode_seconds/PERIOD)
        self.substeps = round(PERIOD/self.sim.model.opt.timestep)
        self.command_sampler = CommandSampler(motions, speed_levels,
                                          forward_speed=forward_speed,
                                          side_speed=side_speed, turn_speed=turn_speed,
                                          curriculum=curriculum)
        self.commands = self.command_sampler.evaluation_commands()
        self.action_space = gym.spaces.Box(-1., 1., shape=(12,), dtype=np.float32)
        self.observation_space = gym.spaces.Box(-np.inf, np.inf, shape=(41,), dtype=np.float32)
        self.base_friction = self.sim.model.geom_friction.copy()
        self.foot_geoms = foot_geometries(self.sim)
        self.window_length = max(1, round(WINDOW_SECONDS/PERIOD))
        self.command_segment_steps = max(1, round(COMMAND_SEGMENT_SECONDS/PERIOD))

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        self.sim.reset()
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
        self.command = np.asarray((options or {}).get(
            "command", self.command_sampler.sample(self.np_random)), dtype=float)
        self.fixed_command = "command" in (options or {})
        rotation = self.sim.data.body("base").xmat.reshape(3, 3)
        self.command_world = world_command(self.command, rotation)
        self.progress_sum = self.expected_sum = 0.
        self.segment_progress = self.segment_expected = 0.
        self.progress_window = deque(maxlen=self.window_length)
        self.gait_phase = 0.
        self.previous_angular_rate = self.sim.data.qvel[3:5].copy()
        self.contact_counts = {leg: 0 for leg in LEGS}
        self.previous_foot_positions = self._foot_positions()
        self.previous_q = self.sim.positions.copy()
        self.observed_positions = self.previous_q + self.np_random.normal(
            0., self.position_noise, 12)
        self.previous_observed_positions = self.observed_positions.copy()
        self.last_observation = None
        self.previous_action = np.zeros(12)
        self.previous_previous_action = np.zeros(12)
        self.previous_target = self.sim.initial.copy()
        self.steps = 0
        obs = observation(self.observed_positions, self.previous_observed_positions,
                          self.previous_action, self.command, phase=self.gait_phase)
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
        for leg, touching in contacts.items():
            self.contact_counts[leg] += bool(touching)
        score, penalty, details = gait_pattern_terms(
            contacts, positions, self.previous_foot_positions, self.steps, target_speed)
        self.previous_foot_positions = positions
        return score, penalty, details

    def _observe(self, action):
        """Build the next policy observation, including bounded sensor imperfection."""
        true_positions = self.sim.positions.copy()
        if self.randomize:
            noisy_positions = true_positions + self.np_random.normal(
                0., self.position_noise, 12)
            stale = self.np_random.random() < self.stale_probability
        else:
            noisy_positions, stale = true_positions, False
        if stale and self.last_observation is not None:
            return self.last_observation
        obs = observation(noisy_positions, self.observed_positions, action, self.command,
                          phase=self.gait_phase)
        if self.randomize and self.velocity_noise:
            obs[12:24] = np.clip(
                obs[12:24] + self.np_random.normal(
                    0., self.velocity_noise/NO_LOAD_SPEED, 12), -1., 1.)
        self.observed_positions = noisy_positions
        self.last_observation = obs
        return obs

    def step(self, action):
        targets = action_targets(action, self.previous_target, self.sim.bounds, self.sim.initial)
        self.sim.command(SERVOS, targets, POLICY_SPEED, 1023)
        before = self.sim.data.body("base").xpos.copy()
        self.sim.step(self.substeps)
        body = self.sim.data.body("base")
        rotation = body.xmat.reshape(3, 3)
        velocity = rotation.T @ ((body.xpos-before)/PERIOD)
        yaw_speed = self.sim.data.qvel[5]
        tracking = np.exp(-np.sum((velocity[:2]-self.command[:2])**2)/.04
                          -(yaw_speed-self.command[2])**2/.25)
        deficit = movement_deficit(self.command, velocity, yaw_speed)
        target_speed = float(np.linalg.norm(self.command[:2]))
        moving = target_speed > MOVEMENT_EPS
        world_displacement = body.xpos - before
        progress, expected = progress_from_step(
            self.command, rotation, world_displacement, self.command_world)
        self.progress_sum += progress
        self.expected_sum += expected
        self.segment_progress += progress
        self.segment_expected += expected
        progress_ratio = float(np.clip(progress/expected, -1., 1.)) if expected > 0 else 0.
        if moving:
            self.progress_window.append(progress_ratio)
        window_ratio = float(np.mean(self.progress_window)) if self.progress_window else 0.
        success = command_success_gate(progress_ratio, moving)
        failure = float(np.clip(1. - progress_ratio, 0., 2.)) if moving else 0.
        speed_error = speed_error_ratio(self.command, velocity)
        truncated = self.steps + 1 >= self.max_steps
        metrics = self.sim.metrics()
        fallen = metrics["height"] < .065 or metrics["tilt"] > .9
        angular_acceleration = ((self.sim.data.qvel[3:5]-self.previous_angular_rate)/PERIOD)
        stability_penalty, near_fall = stability_terms(
            metrics["height"], self.nominal_height, metrics["tilt"],
            self.sim.data.qvel[2], angular_acceleration)
        upright_gate = .5 + .5*success if moving else 1.
        posture = posture_terms(rotation, metrics["tilt"],
                                np.linalg.norm(self.sim.data.qvel[3:5]), upright_gate)
        gait_score, slip_penalty, gait_details = self._gait_terms(target_speed)
        cadence = gait_frequency(self.command)
        body_oscillation = float(np.clip(
            abs(self.sim.data.qvel[2])/.2 + np.linalg.norm(angular_acceleration)/8., 0., 1.))
        stand_penalty = standstill_pose_penalty(
            self.command, self.sim.positions, self.sim.initial)
        action_change = np.asarray(action)-self.previous_action
        action_jerk = action_change-(self.previous_action-self.previous_previous_action)
        shoulder_velocity = self.sim.velocities[[1, 4, 7, 10]]
        diagonal_a = float(np.mean(shoulder_velocity[[0, 3]]))
        diagonal_b = float(np.mean(shoulder_velocity[[1, 2]]))
        diagonal_phase = abs(diagonal_a-diagonal_b)/(1+abs(diagonal_a)+abs(diagonal_b))
        diagonal_cohesion = (np.mean((shoulder_velocity[[0, 3]]-diagonal_a)**2)
                             + np.mean((shoulder_velocity[[1, 2]]-diagonal_b)**2))
        progress_term = weighted_progress(progress_ratio)
        window_term = weighted_progress(window_ratio)
        tracking_bonus = tracking*(.25 + .75*success) if moving else tracking
        movement_bonus = (COMMAND_SUCCESS_WEIGHT*success
                          - COMMAND_FAILURE_WEIGHT*failure
                          + WINDOW_PROGRESS_WEIGHT*window_term) if moving else 0.
        oscillation_penalty = .1*body_oscillation if moving else 0.
        reward = (tracking_bonus + DIRECTIONAL_PROGRESS_WEIGHT*progress_term
                  + movement_bonus + posture + GAIT_WEIGHT*gait_score
                  - stability_penalty - slip_penalty - SPEED_ERROR_WEIGHT*speed_error
                  - oscillation_penalty
                  - .05*np.mean(np.square(action))
                  - .18*np.mean(np.square(action_change))
                  - .12*np.mean(np.square(action_jerk))
                  + .10*diagonal_phase
                  - .08*diagonal_cohesion
                  - .001*np.sum(np.abs(self.sim.data.ctrl*self.sim.data.qvel[self.sim.vadr]))
                  - stand_penalty
                  - MOVEMENT_DEFICIT_WEIGHT*deficit
                  - FALL_PENALTY*fallen)
        # A completed command segment must make net progress before the command
        # changes. This catches policies that rotate between favorable velocity
        # samples but do not actually travel along the requested direction.
        segment_boundary = (self.steps + 1) % self.command_segment_steps == 0
        segment_bonus = 0.
        if (segment_boundary or truncated) and self.segment_expected > 0:
            segment_ratio = float(np.clip(
                self.segment_progress/self.segment_expected, -1., 1.))
            segment_bonus = SEGMENT_PROGRESS_WEIGHT*weighted_progress(segment_ratio)
        reward += segment_bonus
        if segment_boundary or truncated:
            self.segment_progress = self.segment_expected = 0.
        # A completed fixed-command episode must finish where it was going, not
        # merely show good instantaneous velocity on the final step.
        if truncated and not fallen and self.fixed_command and self.expected_sum > 0:
            net_ratio = float(np.clip(self.progress_sum/self.expected_sum, -1., 1.))
            reward += TERMINAL_PROGRESS_WEIGHT*weighted_progress(net_ratio)
        metrics.update({
            "progress": progress, "expected_progress": expected,
            "progress_ratio": progress_ratio, "net_progress": self.progress_sum,
            "expected_total": self.expected_sum, "target_speed": target_speed,
            "body_speed": float(np.linalg.norm(velocity[:2])),
            "standstill_drift": standstill_drift(self.command, world_displacement),
            "near_fall": near_fall, "gait_score": gait_score,
            "gait_percent": round(100*gait_details["diagonal_coherence"]),
            "cadence_hz": cadence, "gait_phase": self.gait_phase,
            "body_oscillation": body_oscillation,
            "segment_progress_bonus": segment_bonus,
            **gait_details,
        })
        # Teach transitions and neutral commands within an episode as well.
        if not self.fixed_command and segment_boundary:
            self.command = np.asarray(self.command_sampler.sample(self.np_random))
            self.command_world = world_command(self.command, rotation)
            self.progress_window.clear()
        obs = self._observe(action)
        self.gait_phase = advance_gait_phase(self.gait_phase, self.command)
        self.previous_q = self.sim.positions.copy()
        self.previous_angular_rate = self.sim.data.qvel[3:5].copy()
        self.previous_previous_action = self.previous_action.copy()
        self.previous_action = np.clip(action, -1, 1)
        self.previous_target = targets
        self.steps += 1
        return obs, reward, bool(fallen), truncated, metrics
