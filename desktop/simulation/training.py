"""Continuous walking command distribution and legacy directional anchors."""

import math
from pathlib import Path

MOTION_GROUPS = ("forward_backward", "side_to_side", "turning")
SPEED_LEVELS = ("slow", "medium", "fast")
SPEED_FACTORS = {"slow": 1 / 3, "medium": 2 / 3, "fast": 1.}
DEFAULT_TRAINING_SPEEDS = (.1, .05, .4)
MAX_TRAINING_SPEEDS = (.2, .05, .4)


def training_checkpoint_path(policy_path):
    path = Path(policy_path)
    return path.with_name(path.name + ".ppo.zip")


def training_commands(motions=MOTION_GROUPS, speed_levels=SPEED_LEVELS, *,
                      forward_speed=DEFAULT_TRAINING_SPEEDS[0],
                      side_speed=DEFAULT_TRAINING_SPEEDS[1],
                      turn_speed=DEFAULT_TRAINING_SPEEDS[2]):
    """Return legacy directional metadata anchors; CommandSampler drives training."""
    unknown_motions = set(motions) - set(MOTION_GROUPS)
    unknown_speeds = set(speed_levels) - set(SPEED_LEVELS)
    if unknown_motions or unknown_speeds:
        raise ValueError("Unknown training motion or speed selection")
    if not motions:
        raise ValueError("Select at least one motion")
    if not speed_levels:
        raise ValueError("Select at least one training speed")
    speeds = (forward_speed, side_speed, turn_speed)
    if any(not math.isfinite(speed) or not 0 <= speed <= maximum
           for speed, maximum in zip(speeds, MAX_TRAINING_SPEEDS)):
        raise ValueError("Training speeds are outside the supported ranges")

    commands = []
    for speed in speed_levels:
        factor = SPEED_FACTORS[speed]
        if "forward_backward" in motions:
            if forward_speed == 0:
                raise ValueError("Forward/backward training speed must be greater than zero")
            commands.extend(((forward_speed * factor, 0., 0.),
                             (-forward_speed * factor, 0., 0.)))
        if "side_to_side" in motions:
            if side_speed == 0:
                raise ValueError("Side-to-side training speed must be greater than zero")
            commands.extend(((0., side_speed * factor, 0.),
                             (0., -side_speed * factor, 0.)))
        if "turning" in motions:
            if turn_speed == 0:
                raise ValueError("Turning training speed must be greater than zero")
            commands.extend(((0., 0., turn_speed * factor),
                             (0., 0., -turn_speed * factor)))
    return tuple(commands)


class CommandSampler:
    """Sample speed bands continuously, with standstill, pure and combined motion."""

    def __init__(self, motions=MOTION_GROUPS, speed_levels=SPEED_LEVELS, **speeds):
        self.anchors = training_commands(motions, speed_levels, **speeds)
        self.motions = tuple(motions)
        self.speed_levels = tuple(speed_levels)
        self.limits = tuple(speeds.get(key, default) if motion in motions else 0.
                            for key, default, motion in zip(
                                ("forward_speed", "side_speed", "turn_speed"),
                                DEFAULT_TRAINING_SPEEDS, MOTION_GROUPS))

    def factor(self, rng):
        high = SPEED_FACTORS[self.speed_levels[rng.integers(len(self.speed_levels))]]
        return rng.uniform(high - 1/3, high)

    def sample(self, rng):
        mode = rng.random()
        if mode < .1:
            return (0., 0., 0.)
        x = y = yaw = 0.
        # 20% pure translation, 20% pure turning, 50% combined; when a
        # family is disabled the remaining family gets all nonzero samples.
        translate = mode >= .5 or mode < .3 or not self.limits[2]
        turn = mode >= .3 or not any(self.limits[:2])
        if translate and any(self.limits[:2]):
            angle = rng.uniform(-math.pi, math.pi)
            radius = self.factor(rng)
            if all(self.limits[:2]):
                x, y = self.limits[0]*radius*math.cos(angle), self.limits[1]*radius*math.sin(angle)
            elif self.limits[0]:
                x = self.limits[0]*radius*rng.choice((-1, 1))
            else:
                y = self.limits[1]*radius*rng.choice((-1, 1))
        if turn and self.limits[2]:
            yaw = self.limits[2]*self.factor(rng)*rng.choice((-1, 1))
        return (x, y, yaw)

    def metadata(self):
        maximum = max(SPEED_FACTORS[level] for level in self.speed_levels)
        return {"version": 1, "sampling": "continuous_ellipse",
                "limits": [value*maximum for value in self.limits],
                "motions": list(self.motions), "speed_levels": list(self.speed_levels)}

    def evaluation_commands(self):
        """Deterministic probes complement the continuously sampled training task."""
        commands = [(0., 0., 0.), *self.anchors]
        for level in self.speed_levels:
            factor = SPEED_FACTORS[level] - 1/6
            if all(self.limits[:2]):
                translations = [(self.limits[0]*factor*math.cos(angle),
                                 self.limits[1]*factor*math.sin(angle))
                                for angle in (math.pi/4, 3*math.pi/4, 5*math.pi/4, 7*math.pi/4)]
            else:
                translations = [(sign*self.limits[0]*factor, sign*self.limits[1]*factor)
                                for sign in (-1, 1)]
            turns = (0., -self.limits[2]*factor, self.limits[2]*factor)
            commands.extend((x, y, yaw) for x, y in translations for yaw in turns)
        return tuple(dict.fromkeys(commands))
