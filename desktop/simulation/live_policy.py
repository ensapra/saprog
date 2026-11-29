"""Incremental, read-only evaluation of exported policies for the simulator preview."""

import math

import numpy as np

from .environment import MOVEMENT_EPS, progress_from_step, standstill_drift, world_command
from .policy import PERIOD

# Mirror the velocity-tracking reward terms for read-only visual scoring.
TRACKING_YAW_SCALE = .2**2


def command_tracking(data, command, before, dt=PERIOD, command_world=None):
    """Return tracking, speed, progress and drift from one completed physics step.

    `data` is a MuJoCo `MjData` (or an equivalent exposing `body()` and `qvel`).
    Tracking mirrors WalkingEnv's body-velocity/yaw term. Progress is the signed
    displacement along the commanded world direction divided by expected
    displacement; it exposes oscillation that instantaneous velocity hides.
    `command_world` is the command mapped through the pose at episode reset.
    """
    body = data.body("base")
    rotation = body.xmat.reshape(3, 3)
    displacement = body.xpos - before
    velocity = rotation.T @ (displacement / dt)
    yaw_speed = data.qvel[5]
    command = np.asarray(command, dtype=float)
    body_command = command.copy()
    if command_world is not None and abs(command[2]) <= MOVEMENT_EPS:
        yaw = np.arctan2(rotation[1, 0], rotation[0, 0])
        c, s = np.cos(yaw), np.sin(yaw)
        x, y = command_world
        body_command[:2] = (c*x+s*y, -s*x+c*y)
    tracking = math.exp(
        -float(np.sum((velocity[:2] - body_command[:2])**2))
        / max(.025, .5*np.linalg.norm(command[:2]))**2
        - float((yaw_speed - command[2])**2) / TRACKING_YAW_SCALE)
    progress, expected = progress_from_step(command, rotation, displacement,
                                            command_world, dt)
    drift = standstill_drift(command, displacement)
    return (tracking, float(np.linalg.norm(velocity[:2])),
            float(np.linalg.norm(command[:2])), progress, expected, drift)


def summarize_command(command, stats):
    """Turn accumulated per-command counters into a display-ready row."""
    steps = stats["steps"]
    returns = stats["returns"]
    episodes = stats["episodes"]
    ratio = (round(100 * stats["moving_speed_sum"] / stats["moving_target_sum"])
             if stats["moving_target_sum"] > 0 else None)
    progress = (round(100 * stats["progress_sum"] / stats["expected_sum"])
                if stats["expected_sum"] > 0 else None)
    gait_steps = stats.get("gait_steps", 0)
    gait = stats.get("gait_sum", 0.)/gait_steps if gait_steps else None
    return {
        "command": list(command),
        "tracking_percent": round(100 * stats["tracking_sum"] / steps) if steps else 0,
        "mean_speed": stats["speed_sum"] / steps if steps else 0.,
        "target_speed": stats["target_sum"] / steps if steps else 0.,
        "speed_ratio_percent": ratio,
        "progress_percent": progress,
        "yaw_progress_percent": (round(100*stats.get("yaw_sum", 0.)/stats["yaw_expected"])
                                 if stats.get("yaw_expected", 0.) > 0 else None),
        "net_progress": stats["progress_sum"],
        "expected_progress": stats["expected_sum"],
        "standstill_drift": stats["drift_sum"],
        "gait_percent": round(100 * gait) if gait is not None else None,
        "foot_slip": stats.get("slip_sum", 0.)/gait_steps if gait_steps else None,
        "cadence_hz": stats.get("cadence_sum", 0.)/gait_steps if gait_steps else None,
        "body_oscillation": (stats.get("oscillation_sum", 0.)/gait_steps
                             if gait_steps else None),
        "duty_error": stats.get("duty_sum", 0.)/gait_steps if gait_steps else None,
        "fall_free_percent": round(100 * (episodes - stats["falls"]) / episodes)
                             if episodes else 0,
        "mean_return": sum(returns) / len(returns) if returns else 0.,
        "episodes": episodes,
    }


class LivePolicyEvaluation:
    def __init__(self, policy, env, commands, *, seed=10000, episodes=2):
        if not commands or episodes < 1:
            raise ValueError("Live evaluation requires commands and at least one episode")
        self.policy, self.env = policy, env
        self.commands = tuple(tuple(float(value) for value in command) for command in commands)
        if any(len(command) != 3 or not np.isfinite(command).all()
               for command in self.commands):
            raise ValueError("Policy contains invalid evaluation commands")
        self.seed, self.episodes = seed, episodes
        self.episode_returns = []
        self.fall_free = 0
        self.completed_episodes = 0
        self.command_index = 0
        self.episode_index = 0
        self.tracking_sum = self.speed_sum = self.target_speed_sum = 0.
        self.moving_speed_sum = self.moving_target_sum = 0.
        self.progress_sum = self.expected_sum = self.drift_sum = 0.
        self.gait_sum = self.slip_sum = self.cadence_sum = 0.
        self.oscillation_sum = self.duty_sum = 0.
        self.gait_steps = 0
        self.step_count = 0
        self.command_stats = {command: self._new_stats() for command in self.commands}
        self._reset_episode()

    @staticmethod
    def _new_stats():
        return {"returns": [], "falls": 0, "episodes": 0, "steps": 0,
                "tracking_sum": 0., "speed_sum": 0., "target_sum": 0.,
                "moving_speed_sum": 0., "moving_target_sum": 0.,
                "progress_sum": 0., "expected_sum": 0., "drift_sum": 0.,
                "yaw_sum": 0., "yaw_expected": 0.,
                "gait_steps": 0, "gait_sum": 0., "slip_sum": 0., "cadence_sum": 0.,
                "oscillation_sum": 0., "duty_sum": 0.}

    @classmethod
    def from_policy(cls, path, profile):
        from .environment import WalkingEnv
        from .policy import Policy

        policy = Policy(path)
        commands = policy.document.get("training_commands")
        if not isinstance(commands, list):
            raise ValueError("Policy has no saved evaluation commands")
        env = WalkingEnv(profile=profile, randomize=True,
                         policy_version=policy.document["schema_version"],
                         gait_prior=policy.gait_prior,
                         command_scale=getattr(policy, "command_scale", None))
        return cls(policy, env, commands)

    @property
    def total_episodes(self):
        return len(self.commands) * self.episodes

    @property
    def partial_return(self):
        if not self.episode_returns:
            return 0.
        return sum(self.episode_returns) / len(self.episode_returns)

    @property
    def partial_tracking(self):
        return 100 * self.tracking_sum / self.step_count if self.step_count else 0.

    @property
    def partial_speed(self):
        return self.speed_sum / self.step_count if self.step_count else 0.

    @property
    def partial_progress(self):
        return (round(100 * self.progress_sum / self.expected_sum)
                if self.expected_sum > 0 else None)

    def per_command_rows(self):
        """Current tracking, speed and net-progress scores for every direction."""
        return [summarize_command(command, self.command_stats[command])
                for command in self.commands]

    def _reset_episode(self):
        self.observation, _ = self.env.reset(
            seed=self.seed + self.episode_index,
            options={"command": self.commands[self.command_index]})
        rotation = self.env.sim.data.body("base").xmat.reshape(3, 3)
        self.command_world = world_command(self.commands[self.command_index], rotation)
        self.current_return = 0.
        self.episode_steps = 0

    def advance(self):
        action = self.policy.predict(self.observation)
        before = self.env.sim.data.body("base").xpos.copy()
        (self.observation, reward, terminated, truncated, info) = self.env.step(action)
        (tracking, speed, target_speed, progress, expected,
         drift) = command_tracking(self.env.sim.data, self.env.command, before,
                                   command_world=self.command_world)
        self.current_return += float(reward)
        self.episode_steps += 1
        self.tracking_sum += tracking
        self.speed_sum += speed
        self.target_speed_sum += target_speed
        self.progress_sum += progress
        self.expected_sum += expected
        self.drift_sum += drift
        self.step_count += 1
        stats = self.command_stats[self.commands[self.command_index]]
        stats["tracking_sum"] += tracking
        stats["speed_sum"] += speed
        stats["target_sum"] += target_speed
        stats["progress_sum"] += progress
        stats["expected_sum"] += expected
        stats["drift_sum"] += drift
        stats["steps"] += 1
        stats["yaw_sum"] += float(np.sign(self.env.command[2])*self.env.sim.data.qvel[5]*PERIOD)
        stats["yaw_expected"] += abs(self.env.command[2])*PERIOD
        if target_speed > MOVEMENT_EPS or abs(self.env.command[2]) > MOVEMENT_EPS:
            self.moving_speed_sum += speed
            self.moving_target_sum += target_speed
            stats["moving_speed_sum"] += speed
            stats["moving_target_sum"] += target_speed
            gait_values = (float(info.get("diagonal_coherence", 0.)),
                           float(info.get("foot_slip", 0.)),
                           float(info.get("cadence_hz", 0.)),
                           float(info.get("body_oscillation", 0.)),
                           float(info.get("duty_error", 0.)))
            self.gait_sum += gait_values[0]
            self.slip_sum += gait_values[1]
            self.cadence_sum += gait_values[2]
            self.oscillation_sum += gait_values[3]
            self.duty_sum += gait_values[4]
            self.gait_steps += 1
            stats["gait_sum"] += gait_values[0]
            stats["slip_sum"] += gait_values[1]
            stats["cadence_sum"] += gait_values[2]
            stats["oscillation_sum"] += gait_values[3]
            stats["duty_sum"] += gait_values[4]
            stats["gait_steps"] += 1
        if not math.isfinite(self.current_return):
            raise ValueError("Live evaluation returned a non-finite reward")
        if not (terminated or truncated):
            return None

        # Match offline evaluation: a fall still owes the rest of the command.
        remaining = max(0, self.env.max_steps-self.episode_steps)
        missed = remaining*PERIOD*float(np.linalg.norm(self.env.command[:2]))
        self.expected_sum += missed
        stats["expected_sum"] += missed
        stats["yaw_expected"] += remaining*PERIOD*abs(self.env.command[2])

        self.episode_returns.append(self.current_return)
        self.fall_free += not terminated
        self.completed_episodes += 1
        stats["returns"].append(self.current_return)
        stats["falls"] += bool(terminated)
        stats["episodes"] += 1
        if self.completed_episodes == self.total_episodes:
            result = {
                "mean_return": sum(self.episode_returns) / self.total_episodes,
                "fall_free_percent": round(100 * self.fall_free / self.total_episodes),
                "tracking_percent": round(100 * self.tracking_sum / self.step_count),
                "mean_speed": self.speed_sum / self.step_count,
                "target_speed": self.target_speed_sum / self.step_count,
                "speed_ratio_percent": (round(100 * self.moving_speed_sum / self.moving_target_sum)
                                        if self.moving_target_sum > 0 else None),
                "progress_percent": (round(100 * self.progress_sum / self.expected_sum)
                                     if self.expected_sum > 0 else None),
                "net_progress": self.progress_sum,
                "expected_progress": self.expected_sum,
                "standstill_drift": self.drift_sum,
                "gait_percent": (round(100 * self.gait_sum / self.gait_steps)
                                 if self.gait_steps else None),
                "foot_slip": self.slip_sum / self.gait_steps if self.gait_steps else None,
                "cadence_hz": self.cadence_sum / self.gait_steps if self.gait_steps else None,
                "body_oscillation": (self.oscillation_sum / self.gait_steps
                                     if self.gait_steps else None),
                "duty_error": self.duty_sum / self.gait_steps if self.gait_steps else None,
                "per_command": self.per_command_rows(),
                "episodes": self.total_episodes,
            }
            self.command_index = self.episode_index = 0
            self.episode_returns.clear()
            self.fall_free = self.completed_episodes = 0
            self.tracking_sum = self.speed_sum = self.target_speed_sum = 0.
            self.moving_speed_sum = self.moving_target_sum = 0.
            self.progress_sum = self.expected_sum = self.drift_sum = 0.
            self.gait_sum = self.slip_sum = self.cadence_sum = 0.
            self.oscillation_sum = self.duty_sum = self.gait_steps = 0
            self.step_count = 0
            self.command_stats = {command: self._new_stats() for command in self.commands}
            self._reset_episode()
            return result

        if self.episode_index + 1 < self.episodes:
            self.episode_index += 1
        else:
            self.command_index += 1
            self.episode_index = 0
        self._reset_episode()
        return None

    def close(self):
        self.env.close()
