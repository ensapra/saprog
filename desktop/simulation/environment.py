"""Gymnasium walking task with observations available on the physical robot."""

import gymnasium as gym
import numpy as np

from .engine import Simulation
from .model import SERVOS
from .policy import PERIOD, POLICY_SPEED, action_targets, observation
from .training import (
    DEFAULT_TRAINING_SPEEDS,
    MOTION_GROUPS,
    SPEED_LEVELS,
    CommandSampler,
)


class WalkingEnv(gym.Env):
    metadata = {"render_modes": []}

    def __init__(self, *, profile=None, randomize=True, episode_seconds=10,
                 motions=MOTION_GROUPS, speed_levels=SPEED_LEVELS,
                 forward_speed=DEFAULT_TRAINING_SPEEDS[0],
                 side_speed=DEFAULT_TRAINING_SPEEDS[1],
                 turn_speed=DEFAULT_TRAINING_SPEEDS[2]):
        self.sim = Simulation(profile=profile)
        self.randomize = randomize
        self.max_steps = round(episode_seconds/PERIOD)
        self.substeps = round(PERIOD/self.sim.model.opt.timestep)
        self.command_sampler = CommandSampler(motions, speed_levels,
                                          forward_speed=forward_speed,
                                          side_speed=side_speed, turn_speed=turn_speed)
        self.commands = self.command_sampler.evaluation_commands()
        self.action_space = gym.spaces.Box(-1., 1., shape=(12,), dtype=np.float32)
        self.observation_space = gym.spaces.Box(-np.inf, np.inf, shape=(39,), dtype=np.float32)
        self.base_friction = self.sim.model.geom_friction.copy()

    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed)
        self.sim.reset()
        self.sim.strength = self.np_random.uniform(.8, 1.2) if self.randomize else 1.
        self.sim.model.geom_friction[:] = self.base_friction
        if self.randomize:
            self.sim.model.geom_friction[:, 0] *= self.np_random.uniform(.7, 1.3)
        self.command = np.asarray((options or {}).get(
            "command", self.command_sampler.sample(self.np_random)), dtype=float)
        self.fixed_command = "command" in (options or {})
        self.previous_q = self.sim.positions.copy()
        self.previous_action = np.zeros(12)
        self.previous_previous_action = np.zeros(12)
        self.previous_target = self.sim.initial.copy()
        self.steps = 0
        return observation(self.previous_q, self.previous_q, self.previous_action, self.command), {}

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
        metrics = self.sim.metrics()
        fallen = metrics["height"] < .065 or metrics["tilt"] > .9
        action_change = np.asarray(action)-self.previous_action
        action_jerk = action_change-(self.previous_action-self.previous_previous_action)
        shoulder_velocity = self.sim.velocities[[1, 4, 7, 10]]
        diagonal_a = float(np.mean(shoulder_velocity[[0, 3]]))
        diagonal_b = float(np.mean(shoulder_velocity[[1, 2]]))
        diagonal_phase = abs(diagonal_a-diagonal_b)/(1+abs(diagonal_a)+abs(diagonal_b))
        diagonal_cohesion = (np.mean((shoulder_velocity[[0, 3]]-diagonal_a)**2)
                             + np.mean((shoulder_velocity[[1, 2]]-diagonal_b)**2))
        reward = (float(tracking) + .2*rotation[2, 2] - .05*np.mean(np.square(action))
                  - .18*np.mean(np.square(action_change))
                  - .12*np.mean(np.square(action_jerk))
                  + .10*diagonal_phase
                  - .08*diagonal_cohesion
                  - .001*np.sum(np.abs(self.sim.data.ctrl*self.sim.data.qvel[self.sim.vadr]))
                  - 2*fallen)
        # Teach transitions and neutral commands within an episode as well.
        if not self.fixed_command and (self.steps + 1) % round(2 / PERIOD) == 0:
            self.command = np.asarray(self.command_sampler.sample(self.np_random))
        obs = observation(self.sim.positions, self.previous_q, action, self.command)
        self.previous_q = self.sim.positions.copy()
        self.previous_previous_action = self.previous_action.copy()
        self.previous_action = np.clip(action, -1, 1)
        self.previous_target = targets
        self.steps += 1
        return obs, reward, bool(fallen), self.steps >= self.max_steps, metrics
