"""Portable, non-executable policy artifacts and shared observation/action rules."""

import json
from pathlib import Path

import numpy as np

from .engine import NO_LOAD_SPEED, NOMINAL, SPEED_UNIT
from .model import SERVOS, configuration_signature
from .training import MAX_TRAINING_SPEEDS

PERIOD = .05  # Match the physical bus's configured 20 Hz full-servo feedback.
ACTION_SCALE = .35
POLICY_SPEED = 150
# A phase clock gives the memoryless policy a gait rhythm. Cadence rises gently
# with the requested translation/turn so slow steps do not become shuffles.
GAIT_BASE_HZ = 1.5
GAIT_SPEED_GAIN = 6.
GAIT_YAW_GAIN = 1.5
GAIT_MIN_HZ = 1.2
GAIT_MAX_HZ = 3.5
POLICY_COMMANDS = {
    "policy_forward": (.1, 0., 0.), "policy_backward": (-.1, 0., 0.),
    "policy_left": (0., .05, 0.), "policy_right": (0., -.05, 0.),
    "policy_turn_left": (0., 0., .4), "policy_turn_right": (0., 0., -.4),
}


def gait_frequency(command):
    """Return the commanded gait cadence in cycles per second."""
    command = np.asarray(command, dtype=float)
    if command.shape != (3,) or not np.isfinite(command).all():
        raise ValueError("Gait cadence requires a finite velocity command")
    speed = float(np.linalg.norm(command[:2]))
    cadence = GAIT_BASE_HZ + GAIT_SPEED_GAIN*speed + GAIT_YAW_GAIN*abs(command[2])
    return float(np.clip(cadence, GAIT_MIN_HZ, GAIT_MAX_HZ))


def advance_gait_phase(phase, command, dt=PERIOD):
    """Advance the shared trot clock by one control step."""
    if not np.isfinite(phase) or not np.isfinite(dt) or dt <= 0:
        raise ValueError("Gait phase and interval must be finite and positive")
    return float((phase + 2*np.pi*gait_frequency(command)*dt) % (2*np.pi))


def observation(positions, previous_positions, previous_action, command, dt=PERIOD,
                phase=None):
    q = np.asarray(positions, dtype=float)
    if not np.isfinite(dt) or dt <= 0:
        raise ValueError("Observation interval must be positive")
    velocity = np.clip((q-previous_positions)/dt/NO_LOAD_SPEED, -1, 1)
    result = np.concatenate((q/np.pi, velocity, previous_action, command)).astype(np.float32)
    if result.shape != (39,) or not np.isfinite(result).all():
        raise ValueError("Policy requires twelve fresh joint positions and a finite velocity command")
    if phase is None:
        return result
    if not np.isfinite(phase):
        raise ValueError("Gait phase must be finite")
    clock = np.array([np.sin(phase), np.cos(phase)], dtype=np.float32)
    return np.concatenate((result, clock))


def action_targets(action, previous_target, bounds, nominal=NOMINAL, speed=POLICY_SPEED):
    action = np.asarray(action, dtype=float)
    if action.shape != (12,) or not np.isfinite(action).all():
        raise ValueError("Policy action must contain twelve finite values")
    target = np.asarray(nominal) + ACTION_SCALE*np.clip(action, -1, 1)
    increment = speed*SPEED_UNIT*PERIOD
    target = previous_target + np.clip(target-previous_target, -increment, increment)
    return np.clip(target, bounds[:, 0], bounds[:, 1])


class Policy:
    def __init__(self, path):
        path = Path(path)
        if path.stat().st_size > 2_000_000:
            raise ValueError("Policy file exceeds 2 MB")
        self.document = doc = json.loads(path.read_text(encoding="utf-8"))
        version = doc.get("schema_version")
        if (version not in (1, 2) or doc.get("servos") != list(SERVOS)
                or doc.get("signature") != configuration_signature()
                or doc.get("period") != PERIOD or doc.get("action_scale") != ACTION_SCALE
                or doc.get("speed") != POLICY_SPEED):
            raise ValueError("Policy does not match this robot's geometry, calibration or control contract")
        # Schema 1 is the legacy 39-input policy; schema 2 adds sin/cos gait phase.
        self.observation_size = 39 if version == 1 else 41
        self.nominal = np.asarray(doc["nominal"], dtype=float)
        self.bounds = np.asarray(doc["bounds"], dtype=float)
        if (self.nominal.shape != (12,) or self.bounds.shape != (12, 2)
                or not np.isfinite(self.nominal).all() or not np.isfinite(self.bounds).all()
                or np.any(self.bounds[:, 0] >= self.bounds[:, 1])
                or np.any(self.nominal < self.bounds[:, 0]) or np.any(self.nominal > self.bounds[:, 1])):
            raise ValueError("Invalid policy nominal pose or bounds")
        self.layers = []
        self.command_limits()
        sizes = (self.observation_size, 64, 64, 12)
        if len(doc["layers"]) != 3:
            raise ValueError(f"Expected a {self.observation_size}/64/64/12 policy network")
        for i, layer in enumerate(doc["layers"]):
            weight, bias = np.asarray(layer["weight"]), np.asarray(layer["bias"])
            if (weight.shape != (sizes[i+1], sizes[i]) or bias.shape != (sizes[i+1],)
                    or not np.isfinite(weight).all() or not np.isfinite(bias).all()):
                raise ValueError("Invalid policy network parameters")
            self.layers.append((weight, bias))

    def command_for_action(self, action):
        if action not in POLICY_COMMANDS:
            raise ValueError(f"Unknown policy action: {action}")
        default = np.asarray(POLICY_COMMANDS[action], dtype=float)
        if "command_space" in self.document:
            axis = int(np.flatnonzero(default)[0])
            limit = self.command_limits()[axis]
            if not limit:
                raise ValueError(f"Policy was not trained for {action}")
            result = np.zeros(3)
            result[axis] = np.sign(default[axis]) * limit
            return result
        if "training_commands" not in self.document:
            return default

        commands = np.asarray(self.document["training_commands"], dtype=float)
        if commands.ndim != 2 or commands.shape[1:] != (3,) or not np.isfinite(commands).all():
            raise ValueError("Invalid policy training command metadata")
        axis = int(np.flatnonzero(default)[0])
        matching = commands[
            commands[:, axis] * default[axis] > 0,
            axis,
        ]
        if not matching.size:
            raise ValueError(f"Policy was not trained for {action}")
        result = np.zeros(3)
        result[axis] = np.sign(default[axis]) * np.max(np.abs(matching))
        return result

    def command_limits(self):
        space = self.document.get("command_space")
        if space is not None:
            if (not isinstance(space, dict) or space.get("version") != 1
                    or space.get("sampling") != "continuous_ellipse"):
                raise ValueError("Invalid policy command-space metadata")
            limits = np.asarray(space.get("limits"), dtype=float)
        elif "training_commands" in self.document:
            commands = np.asarray(self.document["training_commands"], dtype=float)
            if (commands.ndim != 2 or commands.shape[1:] != (3,) or not len(commands)
                    or not np.isfinite(commands).all()):
                raise ValueError("Invalid policy training command metadata")
            limits = np.max(np.abs(commands), axis=0)
        else:
            limits = np.array([.1, .05, .4])
        if (limits.shape != (3,) or not np.isfinite(limits).all()
                or np.any(limits < 0) or np.any(limits > MAX_TRAINING_SPEEDS)):
            raise ValueError("Invalid policy command limits")
        return limits

    def bounded_command(self, command):
        command = np.asarray(command, dtype=float)
        if command.shape != (3,) or not np.isfinite(command).all():
            raise ValueError("Invalid policy velocity command")
        limits = self.command_limits()
        result = np.where(limits > 0, command, 0.)
        result[2] = np.clip(result[2], -limits[2], limits[2])
        normalized = np.divide(result[:2], limits[:2], out=np.zeros(2), where=limits[:2] > 0)
        result[:2] /= max(1., np.linalg.norm(normalized))
        return result

    def predict(self, obs):
        value = np.asarray(obs)
        if value.shape != (self.observation_size,) or not np.isfinite(value).all():
            raise ValueError("Invalid policy observation")
        for index, (weight, bias) in enumerate(self.layers):
            value = weight @ value + bias
            if index != len(self.layers)-1:
                value = np.tanh(value)
        return np.clip(value, -1, 1)


def export_policy(agent, env, path):
    import torch

    layers = [module for module in agent.policy.mlp_extractor.policy_net
              if isinstance(module, torch.nn.Linear)] + [agent.policy.action_net]
    document = {
        "schema_version": 2, "servos": list(SERVOS), "signature": configuration_signature(),
        "period": PERIOD, "action_scale": ACTION_SCALE, "speed": POLICY_SPEED,
        "nominal": env.sim.initial.tolist(), "bounds": env.sim.bounds.tolist(),
        "training_steps": int(agent.num_timesteps),
        "training_commands": [list(command) for command in env.commands],
        "command_space": env.command_sampler.metadata(),
        "layers": [{"weight": layer.weight.detach().cpu().numpy().tolist(),
                    "bias": layer.bias.detach().cpu().numpy().tolist()} for layer in layers],
    }
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(".tmp")
    temporary.write_text(json.dumps(document), encoding="utf-8")
    temporary.replace(path)
