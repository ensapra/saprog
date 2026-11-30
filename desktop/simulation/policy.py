"""Portable, non-executable policy artifacts and shared observation/action rules."""

import json
from collections import deque
from pathlib import Path

import numpy as np

from .engine import NO_LOAD_SPEED, NOMINAL, SPEED_UNIT
from .model import SERVOS, configuration_signature
from .training import MAX_TRAINING_SPEEDS

PERIOD = .05  # Match the physical bus's configured 20 Hz full-servo feedback.
ACTION_SCALE = .35
# Moving Speed register for every policy command (~2.9 rad/s, 28% of the
# AX-18A no-load speed); it is also the per-step target slew limit. At the
# stand.json nominal a straight 25 mm lift needs more x2 travel than 150
# allowed; at 250 the trot prior uses ~71% of the slew, leaving the rest for
# the policy. Torque is already commanded at the full 1023 register.
POLICY_SPEED = 250
# A phase clock gives the memoryless policy a gait rhythm. Cadence rises gently
# with the requested translation/turn so slow steps do not become shuffles.
GAIT_BASE_HZ = .8
GAIT_SPEED_GAIN = 2.
GAIT_YAW_GAIN = .3
GAIT_MIN_HZ = .8
GAIT_MAX_HZ = 1.4
# Open-loop trot prior: the policy learns residuals around a stepping-in-place
# trot instead of discovering foot lift from scratch. Both vectors come from
# the toe's Jacobian in the base frame at the NOMINAL stand (toe = the lower-leg
# point that touches the floor, link frame (-0.028, -0.111, 0)), mimic linkage
# included, identical for all four legs.
# Per-leg (x1, x2, x3) offsets at full lift: 25 mm straight up (checked at
# full size: 29 mm up, 3 mm fore/aft).
GAIT_PRIOR_LIFT = (0., .288, .187)
# Per-leg (x1, x2, x3) offsets per metre of fore/aft toe travel with no lift.
# Positive moves the foot toward the robot's front (+x, where the front legs are).
GAIT_PRIOR_STRIDE = (0., -2.09, 2.34)
# Per-leg (x1, x2, x3) offsets per metre of sideways toe travel toward the
# robot's left (+y), for the right legs then the left legs (the hips mirror).
# Same Jacobian; checked at +/-15 mm: 15 mm sideways, <1 mm along x or z.
GAIT_PRIOR_LATERAL = ((-5.71, 2.71, 1.76), (5.71, -2.51, -1.63))
# Largest toe travel either side of the hip for any leg. Turning in place
# strides near this limit every step: at 20-25 mm the taller stand tipped over
# while turning (up to 4/6 falls), at 15 mm it never fell in any direction.
# When a command asks for more, every leg's stride shrinks by the same factor,
# so walking while turning keeps its curve instead of saturating into a
# straight line. The policy adds stride on top for faster walking.
GAIT_PRIOR_MAX_STRIDE = .015
# Body-frame (x, y) of each foot relative to the centre of the four toes at the
# NOMINAL stand (toes at x +36.5 / -146.5 mm, y +-98 mm), in SERVOS leg order.
# A body twist (vx, vy, wz) moves each foot at (vx - wz*y, vy + wz*x).
GAIT_PRIOR_FOOT_OFFSETS = ((.0915, -.098), (-.0915, -.098), (.0915, .098), (-.0915, .098))
# Constant stance correction applied to every leg while moving (never at
# standstill, whose reward scores the pose against the initial stand).
# The x3 servos run at reduced torque and lag their targets under load, so
# each swing folds the knees faster than they re-extend and the body sinks;
# the front legs, carrying more weight, sink most.
# Tuned in zero-action rollouts at knee_solref 0.0065 (8 randomized seeds per
# command; forward, backward, both sideways, turning, forward+turn). The softer
# knee lets the stance legs fold more, and the version 6 values (front 1.0 /
# back 0.5, no offset) then walked backward when commanded forward (-19 mm).
# - Fore/aft toe offset (m, +x toward the front). +5 mm restored forward drive;
#   +10 mm lost it again. (At knee_solref 0.005, forward offsets of 10-20 mm let
#   the body sag 15-30 mm.)
# - Leg-extension push as a multiple of -GAIT_PRIOR_LIFT (25 mm of toe travel
#   down), per leg in SERVOS order. Front 1.5 / back 1.25 moved the body the
#   commanded way in every direction (+59 mm forward, +89 mm backward in 6 s)
#   with no falls, no knee contacts and <=12 deg tilt; front 1.0 or 1.25 with
#   back 1.25 fell sideways, a lighter back push stalled forward. Kept
#   constant: a push that fades during swing multiplies the per-step joint
#   change past the slew limit.
GAIT_PRIOR_STANCE_OFFSET = .005
GAIT_PRIOR_STANCE_PUSH = (1.5, 1.25, 1.5, 1.25)
GAIT_PRIOR_VERSION = 7
# Leg order follows SERVOS: front_right, back_right, front_left, back_left.
# The front_right/back_left pair stands while sin(phase) >= 0.
_GAIT_PRIOR_PAIR = np.array([1., -1., -1., 1.])
_GAIT_PRIOR_LEFT = np.array([False, False, True, True])
# Commands enter the network normalized to about ±1 at the default training
# limits. Raw m/s (±0.1) is too small next to joint inputs for the policy to
# tell forward from backward.
COMMAND_SCALE = (10., 20., 2.5)
LEGACY_COMMAND_SCALE = (1., 1., 1.)
HISTORY_LENGTH = 4
FRAME_SIZE = 47
OBSERVATION_SIZE = HISTORY_LENGTH * FRAME_SIZE
POLICY_COMMANDS = {
    "policy_forward": (.1, 0., 0.), "policy_backward": (-.1, 0., 0.),
    "policy_left": (0., .05, 0.), "policy_right": (0., -.05, 0.),
    "policy_turn_left": (0., 0., .4), "policy_turn_right": (0., 0., -.4),
}


def quaternion_heading(quaternion):
    """Yaw of a ROS x/y/z/w quaternion, in the aligned base frame."""
    q = np.asarray(quaternion, dtype=float)
    if q.shape != (4,) or not np.isfinite(q).all() or np.linalg.norm(q) < 1e-6:
        raise ValueError("Invalid IMU orientation quaternion")
    x, y, z, w = q / np.linalg.norm(q)
    return float(np.arctan2(2*(w*z+x*y), 1-2*(y*y+z*z)))


class DirectionCommand:
    """Expose a fixed straight-line heading as a current body-frame command.

    A changed command establishes a new heading. Combined translation/yaw stays
    body-relative so its path curves. No unobservable heading memory is required
    inside the policy network; the aligned IMU supplies it to this controller.
    """

    def __init__(self):
        self.command = None
        self.heading = 0.

    def resolve(self, command, heading):
        command = np.asarray(command, dtype=float)
        if command.shape != (3,) or not np.isfinite(command).all() or not np.isfinite(heading):
            raise ValueError("Direction command requires finite velocity and heading")
        if self.command is None or not np.array_equal(command, self.command):
            self.command = command.copy()
            self.heading = float(heading)
        result = command.copy()
        if abs(command[2]) <= 1e-3:
            angle = self.heading-heading
            c, s = np.cos(angle), np.sin(angle)
            result[:2] = (c*command[0]-s*command[1], s*command[0]+c*command[1])
        return result


def projected_gravity(quaternion):
    """World down in body coordinates; quaternion is ROS x/y/z/w order.

    The IMU must be mounted with its axes aligned to the robot base axes.
    Heading cancels out, so magnetic heading and world yaw are not required.
    """
    q = np.asarray(quaternion, dtype=float)
    if q.shape != (4,) or not np.isfinite(q).all() or np.linalg.norm(q) < 1e-6:
        raise ValueError("Invalid IMU orientation quaternion")
    x, y, z, w = q / np.linalg.norm(q)
    return np.array([2*(w*y-x*z), -2*(y*z+w*x), 2*(x*x+y*y)-1])


class ObservationHistory:
    """Identical reset padding and frame ordering in training and execution."""

    def __init__(self):
        self.frames = deque(maxlen=HISTORY_LENGTH)

    def append(self, frame):
        frame = np.asarray(frame, dtype=np.float32)
        if frame.shape != (FRAME_SIZE,) or not np.isfinite(frame).all():
            raise ValueError("Invalid balance observation frame")
        if not self.frames:
            self.frames.extend(frame.copy() for _ in range(HISTORY_LENGTH-1))
        self.frames.append(frame.copy())
        return np.concatenate(self.frames)


def gait_frequency(command, *, legacy=False):
    """Return the commanded gait cadence in cycles per second."""
    command = np.asarray(command, dtype=float)
    if command.shape != (3,) or not np.isfinite(command).all():
        raise ValueError("Gait cadence requires a finite velocity command")
    speed = float(np.linalg.norm(command[:2]))
    if legacy:
        return float(np.clip(1.5 + 6.*speed + 1.5*abs(command[2]), 1.2, 3.5))
    cadence = GAIT_BASE_HZ + GAIT_SPEED_GAIN*speed + GAIT_YAW_GAIN*abs(command[2])
    return float(np.clip(cadence, GAIT_MIN_HZ, GAIT_MAX_HZ))


def advance_gait_phase(phase, command, dt=PERIOD, *, legacy=False):
    """Advance the shared trot clock by one control step."""
    if not np.isfinite(phase) or not np.isfinite(dt) or dt <= 0:
        raise ValueError("Gait phase and interval must be finite and positive")
    return float((phase + 2*np.pi*gait_frequency(command, legacy=legacy)*dt) % (2*np.pi))


def observation(positions, previous_positions, previous_action, command, dt=PERIOD,
                phase=None, gravity=None, angular_velocity=None,
                command_scale=LEGACY_COMMAND_SCALE):
    q = np.asarray(positions, dtype=float)
    if not np.isfinite(dt) or dt <= 0:
        raise ValueError("Observation interval must be positive")
    velocity = np.clip((q-previous_positions)/dt/NO_LOAD_SPEED, -1, 1)
    command = np.asarray(command, dtype=float)*np.asarray(command_scale, dtype=float)
    result = np.concatenate((q/np.pi, velocity, previous_action, command)).astype(np.float32)
    if result.shape != (39,) or not np.isfinite(result).all():
        raise ValueError("Policy requires twelve fresh joint positions and a finite velocity command")
    if phase is None:
        return result
    if not np.isfinite(phase):
        raise ValueError("Gait phase must be finite")
    clock = np.array([np.sin(phase), np.cos(phase)], dtype=np.float32)
    if gravity is not None or angular_velocity is not None:
        gravity = np.asarray(gravity, dtype=float)
        angular_velocity = np.asarray(angular_velocity, dtype=float)
        if (gravity.shape != (3,) or angular_velocity.shape != (3,)
                or not np.isfinite(gravity).all() or not np.isfinite(angular_velocity).all()):
            raise ValueError("Policy requires finite gravity and body angular velocity")
        result = np.concatenate((result, gravity, np.clip(angular_velocity/5., -1., 1.)))
    return np.concatenate((result, clock))


def gait_prior(phase, command):
    """Joint offsets of the open-loop trot at `phase`; zero for a standstill command."""
    command = np.asarray(command, dtype=float)
    if not np.isfinite(phase) or command.shape != (3,) or not np.isfinite(command).all():
        raise ValueError("Gait prior requires a finite phase and three-axis command")
    if not np.any(np.abs(command) > 1e-3):
        return np.zeros(12)
    # Each pair swings during the half-cycle in which it is not expected to stand.
    lift = np.maximum(0., -_GAIT_PRIOR_PAIR*np.sin(phase))
    # Stride along each foot's commanded travel: feet move with the body while
    # swinging and against it while standing, so the stance pushes the body the
    # requested way. A counter-clockwise turn moves the right feet forward and
    # the left feet back, the front feet left and the back feet right.
    frequency = gait_frequency(command)
    feet = np.asarray(GAIT_PRIOR_FOOT_OFFSETS)
    foot_velocity = np.column_stack((command[0] - command[2]*feet[:, 1],
                                     command[1] + command[2]*feet[:, 0]))
    stride = foot_velocity/(2*frequency)
    largest = float(np.max(np.linalg.norm(stride, axis=1)))
    if largest > GAIT_PRIOR_MAX_STRIDE:
        stride *= GAIT_PRIOR_MAX_STRIDE/largest
    reach = stride*(_GAIT_PRIOR_PAIR*np.cos(phase))[:, None]
    right, left = (np.asarray(vector) for vector in GAIT_PRIOR_LATERAL)
    lateral = np.concatenate([reach[leg, 1]*(left if _GAIT_PRIOR_LEFT[leg] else right)
                              for leg in range(4)])
    return (np.kron(lift, np.asarray(GAIT_PRIOR_LIFT))
            + np.kron(reach[:, 0], np.asarray(GAIT_PRIOR_STRIDE))
            + lateral
            + gait_prior_stance())


def gait_prior_stance():
    """Constant per-joint stance correction the moving trot is built around."""
    return (np.kron(np.full(4, GAIT_PRIOR_STANCE_OFFSET), np.asarray(GAIT_PRIOR_STRIDE))
            - np.kron(np.asarray(GAIT_PRIOR_STANCE_PUSH), np.asarray(GAIT_PRIOR_LIFT)))


def gait_prior_contract():
    return {"version": GAIT_PRIOR_VERSION, "lift": list(GAIT_PRIOR_LIFT),
            "stride": list(GAIT_PRIOR_STRIDE), "max_stride": GAIT_PRIOR_MAX_STRIDE,
            "lateral": [list(vector) for vector in GAIT_PRIOR_LATERAL],
            "foot_offsets": [list(offset) for offset in GAIT_PRIOR_FOOT_OFFSETS],
            "stance_offset": GAIT_PRIOR_STANCE_OFFSET,
            "stance_push": list(GAIT_PRIOR_STANCE_PUSH)}


def action_targets(action, previous_target, bounds, nominal=NOMINAL, speed=POLICY_SPEED,
                   prior=None):
    action = np.asarray(action, dtype=float)
    if action.shape != (12,) or not np.isfinite(action).all():
        raise ValueError("Policy action must contain twelve finite values")
    target = np.asarray(nominal) + ACTION_SCALE*np.clip(action, -1, 1)
    if prior is not None:
        target = target + np.asarray(prior, dtype=float)
    increment = speed*SPEED_UNIT*PERIOD
    target = previous_target + np.clip(target-previous_target, -increment, increment)
    return np.clip(target, bounds[:, 0], bounds[:, 1])


class Policy:
    def __init__(self, path, *, any_gait_prior=False):
        """Load and validate a policy; `any_gait_prior` accepts one trained with an
        older trot prior, only for copying its weights into a new run."""
        path = Path(path)
        if path.stat().st_size > 2_000_000:
            raise ValueError("Policy file exceeds 2 MB")
        self.document = doc = json.loads(path.read_text(encoding="utf-8"))
        version = doc.get("schema_version")
        if (version not in (1, 2, 3) or doc.get("servos") != list(SERVOS)
                or doc.get("signature") != configuration_signature()
                or doc.get("period") != PERIOD or doc.get("action_scale") != ACTION_SCALE
                or doc.get("speed") != POLICY_SPEED):
            raise ValueError("Policy does not match this robot's geometry, calibration or control contract")
        # Schema 1 is the legacy 39-input policy; schema 2 adds sin/cos gait phase.
        self.observation_size = {1: 39, 2: 41, 3: OBSERVATION_SIZE}[version]
        self.command_scale = LEGACY_COMMAND_SCALE
        if version == 3:
            contract = doc.get("observation_contract")
            if not isinstance(contract, dict):
                raise ValueError("Policy balance/history contract does not match this controller")
            contract = dict(contract)
            # Policies exported before command normalization saw raw m/s and rad/s.
            scale = tuple(contract.pop("command_scale", LEGACY_COMMAND_SCALE))
            expected = observation_contract()
            expected.pop("command_scale")
            if contract != expected or scale not in (COMMAND_SCALE, LEGACY_COMMAND_SCALE):
                raise ValueError("Policy balance/history contract does not match this controller")
            self.command_scale = scale
        self.nominal = np.asarray(doc["nominal"], dtype=float)
        self.bounds = np.asarray(doc["bounds"], dtype=float)
        if (self.nominal.shape != (12,) or self.bounds.shape != (12, 2)
                or not np.isfinite(self.nominal).all() or not np.isfinite(self.bounds).all()
                or np.any(self.bounds[:, 0] >= self.bounds[:, 1])
                or np.any(self.nominal < self.bounds[:, 0]) or np.any(self.nominal > self.bounds[:, 1])):
            raise ValueError("Invalid policy nominal pose or bounds")
        prior = doc.get("gait_prior")
        if prior is not None and prior != gait_prior_contract() and not any_gait_prior:
            raise ValueError("Policy was trained with an older gait prior; start a new run")
        self.gait_prior = prior is not None
        self.layers = []
        self.command_limits()
        if not isinstance(doc.get("layers"), list) or len(doc["layers"]) != 3:
            raise ValueError(f"Expected a {self.observation_size}/hidden/hidden/12 policy network")
        try:
            hidden = [len(layer["bias"]) for layer in doc["layers"][:2]]
        except (TypeError, KeyError):
            raise ValueError("Invalid policy network parameters") from None
        if any(size < 1 or size > 512 for size in hidden):
            raise ValueError("Policy hidden layers must have 1..512 units")
        sizes = (self.observation_size, *hidden, 12)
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


def observation_contract():
    return {"history_length": HISTORY_LENGTH, "frame_size": FRAME_SIZE,
            "imu_frame": "base_aligned", "angular_velocity_scale": 5.,
            "command_frame": "heading_corrected_straight_body_turn",
            "cadence": [GAIT_BASE_HZ, GAIT_SPEED_GAIN, GAIT_YAW_GAIN, GAIT_MAX_HZ],
            "command_scale": list(COMMAND_SCALE)}


def export_policy(agent, env, path):
    import torch

    layers = [module for module in agent.policy.mlp_extractor.policy_net
              if isinstance(module, torch.nn.Linear)] + [agent.policy.action_net]
    document = {
        "schema_version": 3, "servos": list(SERVOS), "signature": configuration_signature(),
        "observation_contract": {
            **observation_contract(),
            "command_scale": list(getattr(env, "command_scale", COMMAND_SCALE))},
        "period": PERIOD, "action_scale": ACTION_SCALE, "speed": POLICY_SPEED,
        "nominal": env.sim.initial.tolist(), "bounds": env.sim.bounds.tolist(),
        "training_steps": int(agent.num_timesteps),
        "training_commands": [list(command) for command in env.commands],
        "command_space": env.command_sampler.metadata(),
        "layers": [{"weight": layer.weight.detach().cpu().numpy().tolist(),
                    "bias": layer.bias.detach().cpu().numpy().tolist()} for layer in layers],
    }
    if getattr(env, "gait_prior", False):
        document["gait_prior"] = gait_prior_contract()
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_suffix(".tmp")
    temporary.write_text(json.dumps(document), encoding="utf-8")
    temporary.replace(path)
