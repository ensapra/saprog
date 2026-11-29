"""Continuous walking command distribution and legacy directional anchors."""

import math
from collections import deque
from pathlib import Path

MOTION_GROUPS = ("forward_backward", "side_to_side", "turning")
SPEED_LEVELS = ("slow", "medium", "fast")
SPEED_FACTORS = {"slow": 1 / 3, "medium": 2 / 3, "fast": 1.}
# Curriculum advancement requires demonstrated competence, never elapsed samples.
CURRICULUM_WINDOW = 40
CURRICULUM_STAGES = ("stand", "forward", "translation", "slow_turns", "full")
DEFAULT_TRAINING_SPEEDS = (.1, .05, .4)
MAX_TRAINING_SPEEDS = (.2, .05, .4)
# The forward stage uses a real walking speed: a few cm/s can be "delivered" by
# shuffling, which teaches nothing about stepping.
FORWARD_STAGE_FACTORS = (.5, 1.)
# Advancing needs sustained progress and some diagonal alternation, not a
# polished trot; the later stages keep shaping the gait.
CURRICULUM_PROGRESS = .5
CURRICULUM_GAIT = .25
# Survival is judged on training episodes, with exploration noise. Standing
# survives that noise reliably; walking does not (a policy at 90-100% in
# noise-free evaluations survived 62-72% of its noisy training episodes), so
# a 95% walking bar kept runs in the forward-only stage indefinitely.
CURRICULUM_STAND_SURVIVAL = .95
CURRICULUM_SURVIVAL = .85
CURRICULUM_STANDING = .95  # stand stage: share of episodes that stay put
# What each stage samples, for progress displays.
CURRICULUM_DESCRIPTIONS = {
    "stand": "standstill commands only",
    "forward": "forward commands only (half to full speed)",
    "translation": "any translation direction incl. backward and sideways, slow/medium, no turning",
    "slow_turns": "translation, turning and both combined, slow/medium",
    "full": "every motion at every selected speed",
}


def curriculum_summary(states):
    """Summarize per-worker curriculum states for display.

    Returns the least advanced stage across workers (training data still
    includes it), what it samples, what advancing needs, and the workers'
    current window averages for those requirements.
    """
    states = [state for state in states or [] if isinstance(state, dict)]
    if not states:
        return None
    stage = min(int(state["stage"]) for state in states)
    name = CURRICULUM_STAGES[stage]
    outcomes = [row for state in states if int(state["stage"]) == stage
                for row in state.get("outcomes", [])]

    def mean(index):
        return sum(row[index] for row in outcomes)/len(outcomes) if outcomes else None
    if stage == len(CURRICULUM_STAGES)-1:
        requirements = {}
    elif stage == 0:
        requirements = {"survival": CURRICULUM_STAND_SURVIVAL, "standing": CURRICULUM_STANDING}
    else:
        requirements = {"survival": CURRICULUM_SURVIVAL, "progress": CURRICULUM_PROGRESS,
                        "gait": CURRICULUM_GAIT}
    current = {"survival": mean(0), "standing": mean(1), "progress": mean(1), "gait": mean(2)}
    return {
        "stage": stage, "name": name, "count": len(CURRICULUM_STAGES),
        "description": CURRICULUM_DESCRIPTIONS[name],
        "next": CURRICULUM_STAGES[stage+1] if stage+1 < len(CURRICULUM_STAGES) else None,
        "workers": [CURRICULUM_STAGES[int(state["stage"])] for state in states],
        "window": len(outcomes), "window_needed": CURRICULUM_WINDOW*sum(
            int(state["stage"]) == stage for state in states),
        "requirements": {key: {"needed": value, "current": current[key]}
                         for key, value in requirements.items()},
    }


def curriculum_stage_label(record):
    """Short stage label for a progress bar, e.g. 'stage 2/5 forward'."""
    summary = (record or {}).get("curriculum_summary")
    if not summary:
        return ""
    return f"stage {summary['stage']+1}/{summary['count']} {summary['name']}"


def curriculum_text(record):
    """Multi-line curriculum status for a training progress record."""
    record = record or {}
    summary = record.get("curriculum_summary")
    if not summary:
        names = record.get("curriculum") or []
        return f"Curriculum: {', '.join(names) or 'initializing'}"
    lines = [f"Curriculum stage {summary['stage']+1} of {summary['count']}: "
             f"{summary['name']} — {summary['description']}"]
    if len(set(summary["workers"])) > 1:
        lines.append(f"Workers: {', '.join(summary['workers'])}")
    if summary["next"] is None:
        lines.append("Final stage: training every selected motion and speed.")
        return "\n".join(lines)
    checks = []
    for key, value in summary["requirements"].items():
        current = value["current"]
        now = "—" if current is None else f"{100*current:.0f}%"
        mark = "" if current is None else (" ✓" if current >= value["needed"] else "")
        checks.append(f"{key} {now} / {100*value['needed']:.0f}%{mark}")
    lines.append(f"Next: {summary['next']} when the last {CURRICULUM_WINDOW} episodes per worker reach "
                 + ", ".join(checks)
                 + f" ({summary['window']}/{summary['window_needed']} episodes recorded)")
    return "\n".join(lines)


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

    def __init__(self, motions=MOTION_GROUPS, speed_levels=SPEED_LEVELS, *,
                 curriculum=False, **speeds):
        self.anchors = training_commands(motions, speed_levels, **speeds)
        self.motions = tuple(motions)
        self.speed_levels = tuple(speed_levels)
        self.limits = tuple(speeds.get(key, default) if motion in motions else 0.
                            for key, default, motion in zip(
                                ("forward_speed", "side_speed", "turn_speed"),
                                DEFAULT_TRAINING_SPEEDS, MOTION_GROUPS))
        self.curriculum = bool(curriculum)
        self.sample_count = 0
        self.stage = 0
        self.outcomes = deque(maxlen=CURRICULUM_WINDOW)

    def record_outcome(self, survived, progress, gait):
        if not self.curriculum or self.stage == len(CURRICULUM_STAGES)-1:
            return
        self.outcomes.append((bool(survived), float(progress), float(gait)))
        if len(self.outcomes) < CURRICULUM_WINDOW:
            return
        survival = sum(row[0] for row in self.outcomes)/len(self.outcomes)
        progress = sum(row[1] for row in self.outcomes)/len(self.outcomes)
        gait = sum(row[2] for row in self.outcomes)/len(self.outcomes)
        competent = (progress >= CURRICULUM_STANDING if self.stage == 0 else
                     progress >= CURRICULUM_PROGRESS and gait >= CURRICULUM_GAIT)
        needed = CURRICULUM_STAND_SURVIVAL if self.stage == 0 else CURRICULUM_SURVIVAL
        if survival >= needed and competent:
            self.stage += 1
            self.outcomes.clear()

    def state(self):
        return {"stage": self.stage, "sample_count": self.sample_count,
                "outcomes": list(self.outcomes)}

    def restore(self, state):
        self.stage = int(state["stage"])
        self.sample_count = int(state["sample_count"])
        self.outcomes = deque(state["outcomes"], maxlen=CURRICULUM_WINDOW)
        if not 0 <= self.stage < len(CURRICULUM_STAGES):
            raise ValueError("Invalid curriculum stage")

    def factor(self, rng, levels=None):
        levels = levels or self.speed_levels
        high = SPEED_FACTORS[levels[rng.integers(len(levels))]]
        return rng.uniform(high - 1/3, high)

    def _translation(self, rng, levels=None):
        if not any(self.limits[:2]):
            return (0., 0.)
        angle = rng.uniform(-math.pi, math.pi)
        radius = self.factor(rng, levels)
        if all(self.limits[:2]):
            return (self.limits[0]*radius*math.cos(angle),
                    self.limits[1]*radius*math.sin(angle))
        if self.limits[0]:
            return (self.limits[0]*radius*rng.choice((-1, 1)), 0.)
        return (0., self.limits[1]*radius*rng.choice((-1, 1)))

    def _full_sample(self, rng, levels=None):
        mode = rng.random()
        if mode < .1:
            return (0., 0., 0.)
        x = y = yaw = 0.
        # 20% pure translation, 20% pure turning, 50% combined; when a
        # family is disabled the remaining family gets all nonzero samples.
        translate = mode >= .5 or mode < .3 or not self.limits[2]
        turn = mode >= .3 or not any(self.limits[:2])
        if translate and any(self.limits[:2]):
            x, y = self._translation(rng, levels)
        if turn and self.limits[2]:
            yaw = self.limits[2]*self.factor(rng, levels)*rng.choice((-1, 1))
        return (x, y, yaw)

    def _curriculum_sample(self, rng):
        if self.stage == 0:
            return (0., 0., 0.)
        if self.stage == 1:
            # Forward first (or the sole enabled motion family).
            maximum = max(SPEED_FACTORS[level] for level in self.speed_levels)
            factor = maximum*rng.uniform(*FORWARD_STAGE_FACTORS)
            axis = next(index for index, limit in enumerate(self.limits) if limit)
            command = [0., 0., 0.]
            command[axis] = self.limits[axis]*factor
            return tuple(command)
        # Intermediate stages may use lower bands, but never exceed the
        # maximum selected for the exported policy and evaluation probes.
        maximum = max(SPEED_FACTORS[level] for level in self.speed_levels)
        intermediate = tuple(level for level in ("slow", "medium")
                             if SPEED_FACTORS[level] <= maximum)
        if self.stage == 2 and any(self.limits[:2]):
            if rng.random() < .15 or not any(self.limits[:2]):
                return (0., 0., 0.)
            x, y = self._translation(rng, intermediate)
            return (x, y, 0.)
        if self.stage < 4:
            if rng.random() < .1:
                return (0., 0., 0.)
            if self.limits[2] and rng.random() < .25:
                return (0., 0., self.limits[2]*self.factor(
                    rng, intermediate)*rng.choice((-1, 1)))
            return self._full_sample(rng, intermediate)
        return self._full_sample(rng)

    def sample(self, rng):
        self.sample_count += 1
        if self.curriculum:
            return self._curriculum_sample(rng)
        return self._full_sample(rng)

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
