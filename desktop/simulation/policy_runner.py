"""Feedback-gated policy execution through either logical command backend."""

import time

import numpy as np
from PySide6.QtCore import QObject, QTimer, Signal
from servo_limits import get_servo_limits

from .model import SERVOS
from .policy import (PERIOD, POLICY_SPEED, Policy, action_targets, advance_gait_phase,
                     observation)


class PolicyRunner(QObject):
    status_changed = Signal(str)

    def __init__(self, manager, parent=None):
        super().__init__(parent)
        self.manager = manager
        self.limits = get_servo_limits(manager)
        self.owner = None
        self.token = None
        self.pending = None
        self.feedback = None
        self.stamp = None
        self.used_stamp = None
        self.timer = QTimer(self)
        self.timer.setInterval(10)
        self.timer.timeout.connect(self.tick)
        self.limits.changed.connect(lambda _: self.stop("Policy stopped: limits changed"))
        if manager is not None:
            manager.message_received.connect(self.observe)
            manager.command_result.connect(self.result)
            manager.position_published.connect(self.published)
            manager.torque_release_requested.connect(self.stop)

    def start(self, owner, path, *, command=(.1, 0., 0.), command_key=None, torque=400):
        self.stop()
        self.policy = Policy(path)
        if command_key is not None:
            command = self.policy.command_for_action(command_key)
        backend = getattr(self.manager, "backend", self.manager)
        engine = getattr(backend, "engine", None)
        if engine is not None and engine.signature != self.policy.document["signature"]:
            raise ValueError("Policy was trained for a different URDF")
        self.limits.require(SERVOS)
        bounds = np.asarray([self.limits.bounds[s] for s in SERVOS])
        # Keep actions inside BOTH the trained envelope and current hardware limits.
        self.bounds = np.column_stack((np.maximum(bounds[:, 0], self.policy.bounds[:, 0]),
                                       np.minimum(bounds[:, 1], self.policy.bounds[:, 1])))
        if (np.any(self.bounds[:, 0] >= self.bounds[:, 1])
                or np.any(self.policy.nominal < self.bounds[:, 0])
                or np.any(self.policy.nominal > self.bounds[:, 1])):
            raise ValueError("Policy pose is incompatible with current target limits")
        self.command = self.policy.bounded_command(command)
        self.torque = int(torque)
        self.token = self.manager.request_topic("/saprog/joint_states", "sensor_msgs/msg/JointState",
                                                package="saprog_dynamixel", executable="dynamixel_control_node")
        self.owner, self.started = owner, time.monotonic()
        self.last_control = -float("inf")
        self.feedback, self.stamp, self.used_stamp = None, None, None
        self.previous_q = self.previous_target = None
        self.previous_action = np.zeros(12)
        self.gait_phase = 0.
        self.timer.start()
        self.status_changed.emit("Policy waiting for fresh feedback")

    def update_command(self, owner, command):
        if self.owner != owner:
            return
        try:
            self.command = self.policy.bounded_command(command)
        except (ValueError, TypeError):
            self.stop("Policy stopped: invalid velocity command")
            raise

    def stop(self, message="Policy stopped"):
        active = self.owner is not None
        self.command = np.zeros(3)
        self.owner = None
        self.timer.stop()
        pending, self.pending = self.pending, None
        if pending is not None:
            self.manager.cancel_commands([pending])
        if self.token is not None:
            self.manager.release(self.token)
            self.token = None
        if active:
            self.status_changed.emit(message)

    def release(self, owner):
        if self.owner == owner:
            self.stop()

    def observe(self, topic, message):
        if self.owner is None or topic != "/saprog/joint_states":
            return
        try:
            stamp = message["header"]["stamp"]
            stamp = int(stamp["sec"])*10**9+int(stamp["nanosec"])
            if self.stamp is not None and stamp <= self.stamp:
                return
            if not 0 <= message["_ros_received_at_ns"]-stamp <= 250_000_000:
                return
            values = dict(zip(message["name"], message["position"]))
            q = np.array([values[s] for s in SERVOS])
            if not np.isfinite(q).all():
                raise ValueError("Non-finite feedback")
            self.feedback, self.stamp, self.received = q, stamp, time.monotonic()
        except (ValueError, KeyError, TypeError):
            self.stop("Policy stopped: incomplete or invalid feedback")

    def published(self, command_id, _stamp):
        if self.owner is not None and command_id != self.pending:
            self.stop("Policy stopped: another motion publisher took control")

    def result(self, command_id, success, message):
        if command_id == self.pending:
            self.pending = None
            if not success:
                self.stop(f"Policy command failed: {message}")

    def tick(self):
        if self.owner is None:
            return
        backend = getattr(self.manager, "backend", self.manager)
        if getattr(backend, "paused", False):
            # Suspension must not consume wall-clock startup/transport deadlines.
            self.received = self.started = self.sent = time.monotonic()
            return
        now = time.monotonic()
        if self.feedback is None:
            if now-self.started > 3:
                self.stop("Policy stopped: no complete fresh feedback")
            return
        if now-self.received > .25 or (self.pending is not None and now-self.sent > .5):
            self.stop("Policy stopped: stale feedback or command timeout")
            return
        if self.pending is not None or self.used_stamp == self.stamp:
            return
        control_time = self.manager.clock() if hasattr(self.manager, "clock") else now
        if control_time - self.last_control < PERIOD-1e-8:
            return
        try:
            q = self.feedback
            if self.previous_q is None:
                if np.max(abs(q-self.policy.nominal)) > .3:
                    raise ValueError("Move to the policy nominal pose before enabling walking")
                self.previous_q = q.copy()
                self.previous_target = q.copy()
            if np.any(q < self.bounds[:, 0]-.05) or np.any(q > self.bounds[:, 1]+.05):
                raise ValueError("Measured joint outside policy/hardware bounds")
            dt = (self.stamp-self.used_stamp)/1e9 if self.used_stamp is not None else PERIOD
            phased = getattr(self.policy, "observation_size", 39) == 41
            if phased:
                obs = observation(q, self.previous_q, self.previous_action, self.command,
                                  dt, phase=self.gait_phase)
            else:
                obs = observation(q, self.previous_q, self.previous_action, self.command, dt)
            action = self.policy.predict(obs)
            targets = action_targets(action, self.previous_target, self.bounds, self.policy.nominal)
            self.pending = self.manager.publish_joint_command(SERVOS, targets.tolist(), POLICY_SPEED, self.torque)
            self.sent = now
            self.previous_q, self.previous_action, self.previous_target = q.copy(), action, targets
            if phased:
                self.gait_phase = advance_gait_phase(self.gait_phase, self.command)
            self.used_stamp = self.stamp
            self.last_control = control_time
        except (ValueError, RuntimeError) as error:
            self.stop(f"Policy stopped: {error}")
