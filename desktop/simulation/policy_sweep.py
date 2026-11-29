"""Drive the interactive simulation through every command saved in a policy."""

from collections import deque

import numpy as np
from PySide6.QtCore import QObject, Signal

from .environment import (
    DiagonalAlternations,
    contact_states,
    foot_contact_speeds,
    foot_geometries,
    foot_positions,
    gait_pattern_terms,
    has_fallen,
    world_command,
)
from .live_policy import command_tracking, summarize_command
from .policy import Policy, advance_gait_phase
from .policy_runner import PolicyRunner


class PolicySweep(QObject):
    """Run each deterministic probe in the live simulator, measuring real motion.

    This is a manual visual test: it resets to the nominal pose between
    directions and reports both velocity tracking and net displacement along
    each commanded direction. It never writes to a policy or a trainer.
    """

    progress = Signal(object)
    status = Signal(str)

    def __init__(self, manager, parent=None):
        super().__init__(parent)
        self.manager = manager
        self.runner = PolicyRunner(manager, self)
        self.runner.status_changed.connect(self.status.emit)
        self.runner.status_changed.connect(self._runner_status)
        self.manager.position_published.connect(self._published)
        self.switching = False
        self.active = False
        self.owner = None
        self.commands = []
        self.rows = []
        self.index = 0

    def start(self, owner, path, *, seconds=10.):
        self.stop()
        policy = Policy(path)
        self.legacy_clock = policy.document.get("schema_version", 1) < 3
        commands = policy.document.get("training_commands")
        if not isinstance(commands, list) or not commands:
            raise ValueError("Policy has no saved evaluation commands")
        self.commands = [tuple(float(value) for value in command) for command in commands]
        if any(len(command) != 3 or not np.isfinite(command).all()
               for command in self.commands):
            raise ValueError("Policy contains invalid evaluation commands")
        self.owner, self.policy_path = owner, str(path)
        self.seconds = float(seconds)
        self.index = 0
        self.rows = [{"command": list(command), "tracking_percent": 0,
                      "mean_speed": 0., "target_speed": 0.,
                      "speed_ratio_percent": None, "progress_percent": None,
                      "net_progress": 0., "expected_progress": 0.,
                      "standstill_drift": 0., "fall_free_percent": 0,
                      "mean_return": 0., "episodes": 0, "state": "pending"}
                     for command in self.commands]
        self.active = True
        self._begin()

    def stop(self):
        self.active = False
        self.owner = None
        self.runner.stop()

    def _runner_status(self, message):
        # The sweep advances only on the runner's published commands, so a runner
        # that stops itself mid-direction (watchdog, invalid feedback, limits)
        # would otherwise leave the sweep waiting forever on that direction.
        if not self.active or self.switching or self.runner.owner is not None:
            return
        if self.index >= len(self.rows):
            return
        self.rows[self.index]["state"] = "interrupted"
        self.rows[self.index]["interrupted"] = message
        self.status.emit(f"Direction {self.index+1}/{len(self.commands)} interrupted "
                         f"({message}); continuing with the next one")
        self.index += 1
        self._begin()

    def _begin(self):
        self.switching = True
        try:
            self._begin_direction()
        finally:
            self.switching = False

    def _begin_direction(self):
        if self.index >= len(self.commands):
            self.active = False
            self.runner.stop()
            self.status.emit("All directions tested")
            self.progress.emit(self.rows)
            return
        # Stop first: the canonical reset emits fresh feedback at time zero, and a
        # stopped runner clears its previous stamp before the next probe begins.
        self.runner.stop()
        self.manager.reset(grounded=True)
        engine = self.manager.engine
        command = np.asarray(self.commands[self.index], dtype=float)
        self.command = command
        self.runner.start(self.owner, self.policy_path,
                          command=tuple(command), torque=1023)
        rotation = engine.data.body("base").xmat.reshape(3, 3)
        self.command_world = world_command(command, rotation)
        self.before = engine.data.body("base").xpos.copy()
        self.nominal_height = float(self.before[2])
        self.started = self.last_time = self.last_emit = self.manager.clock()
        self.foot_geoms = foot_geometries(engine) if hasattr(engine, "model") else {}
        self.gait_positions = foot_positions(engine, self.foot_geoms)
        self.gait_counts = {leg: 0 for leg in self.foot_geoms}
        self.gait_steps = 0
        self.contact_window = deque(maxlen=40)
        self.gait_phase = 0.
        self.alternations = 0
        self.diagonal_switches = DiagonalAlternations()
        velocity = np.asarray(engine.data.qvel, dtype=float)
        self.previous_angular_rate = velocity[3:5].copy() if velocity.size >= 5 else np.zeros(2)
        self.stats = {"returns": [0.], "falls": 0, "episodes": 1, "steps": 0,
                      "tracking_sum": 0., "speed_sum": 0., "target_sum": 0.,
                      "moving_speed_sum": 0., "moving_target_sum": 0.,
                      "progress_sum": 0., "expected_sum": 0., "drift_sum": 0.,
                      "yaw_sum": 0., "yaw_expected": 0.,
                      "gait_steps": 0, "gait_sum": 0., "slip_sum": 0.,
                      "cadence_sum": 0., "oscillation_sum": 0., "duty_sum": 0.}
        self.rows[self.index] = {**summarize_command(command, self.stats),
                                 "state": "running"}
        self.status.emit(f"Testing direction {self.index+1}/{len(self.commands)}: "
                         f"({command[0]:.3f}, {command[1]:.3f}, {command[2]:.3f})")
        self.progress.emit(self.rows)
        # Reset feedback preceded subscription. Publish the reset state again so
        # the runner queues its first action before any physics is advanced.
        self.manager.feedback()

    def _published(self, command_id, _stamp):
        if not self.active or command_id != self.runner.pending:
            return
        engine = self.manager.engine
        if engine is None:
            return
        now = self.manager.clock()
        dt = now - self.last_time
        if dt <= 0:
            return
        (tracking, speed, target_speed, progress, expected,
         drift) = command_tracking(engine.data, self.command, self.before,
                                   dt, self.command_world)
        self.before = engine.data.body("base").xpos.copy()
        self.last_time = now
        self.stats["tracking_sum"] += tracking
        self.stats["speed_sum"] += speed
        self.stats["target_sum"] += target_speed
        self.stats["progress_sum"] += progress
        self.stats["expected_sum"] += expected
        self.stats["drift_sum"] += drift
        self.stats["steps"] += 1
        self.stats["yaw_sum"] += float(np.sign(self.command[2])*engine.data.qvel[5]*dt)
        self.stats["yaw_expected"] += abs(self.command[2])*dt
        if target_speed > 1e-3 or abs(self.command[2]) > 1e-3:
            self.stats["moving_speed_sum"] += speed
            self.stats["moving_target_sum"] += target_speed
            if self.foot_geoms:
                positions = foot_positions(engine, self.foot_geoms)
                contacts = contact_states(engine, self.foot_geoms)
                self.contact_window.append(contacts)
                self.gait_counts = {leg: sum(sample[leg] for sample in self.contact_window)
                                    for leg in contacts}
                self.alternations = self.diagonal_switches.update(contacts, now)
                _score, _penalty, details = gait_pattern_terms(
                    contacts, positions, self.gait_positions, len(self.contact_window),
                    max(target_speed, .1*abs(self.command[2])), dt,
                    contact_counts=self.gait_counts, phase=self.gait_phase,
                    alternations=self.alternations,
                    contact_speeds=foot_contact_speeds(engine, self.foot_geoms))
                self.gait_phase = advance_gait_phase(self.gait_phase, self.command, dt,
                                                     legacy=self.legacy_clock)
                self.gait_positions = positions
                self.gait_steps += 1
                velocity = np.asarray(engine.data.qvel, dtype=float)
                angular_rate = velocity[3:5] if velocity.size >= 5 else np.zeros(2)
                angular_acceleration = (angular_rate-self.previous_angular_rate)/dt
                oscillation = float(np.clip(
                    abs(velocity[2])/.2 + np.linalg.norm(angular_acceleration)/8., 0., 1.))
                self.previous_angular_rate = angular_rate.copy()
                self.stats["gait_sum"] += details["diagonal_coherence"]
                self.stats["slip_sum"] += details["foot_slip"]
                self.stats["cadence_sum"] += self.alternations/(2*min(2., max(dt, now-self.started)))
                self.stats["oscillation_sum"] += oscillation
                self.stats["duty_sum"] += details["duty_error"]
                self.stats["gait_steps"] += 1
        metrics = engine.metrics()
        fallen = has_fallen(metrics["height"], metrics["tilt"], self.nominal_height)
        self.stats["falls"] += bool(fallen)
        if fallen:
            self.stats["expected_sum"] += target_speed*max(0., self.seconds-(now-self.started))
            self.stats["yaw_expected"] += abs(self.command[2])*max(
                0., self.seconds-(now-self.started))
        row = summarize_command(self.commands[self.index], self.stats)
        row["state"] = "fell" if fallen else "running"
        self.rows[self.index] = row
        if fallen or now-self.started >= self.seconds - 1e-9:
            row["state"] = "fell" if fallen else "done"
            self.index += 1
            self._begin()
        elif now-self.last_emit >= .5:
            self.last_emit = now
            self.progress.emit(self.rows)
