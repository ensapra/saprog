"""Qt adapter with the same logical command/feedback contract as ROS hardware."""

import time
import uuid

from PySide6.QtCore import QObject, QTimer, Signal
from servo_limits.service import ServoLimits

from .model import SERVOS
from .policy import PERIOD


class SimulationLimits(ServoLimits):
    def refresh(self):
        self._status("Explicit offline simulation bounds; not hardware EEPROM limits")

    def require(self, joints):
        if not self.available or set(joints) - self.bounds.keys():
            raise ValueError("Start MuJoCo first to load its offline bounds")
        return self.bounds


class SimulationManager(QObject):
    message_received = Signal(str, object)
    status_changed = Signal(str, str)
    command_result = Signal(str, bool, str)
    position_published = Signal(str, object)
    torque_release_requested = Signal()
    updated = Signal(object)
    lifecycle_changed = Signal()
    control_boundary = Signal()

    def __init__(self, parent=None):
        super().__init__(parent)
        self.engine = None
        self.paused = False
        self.rate = 1.
        self.viewer = None
        self._commands = {}
        self._servo_limits_service = SimulationLimits(self)
        self.timer = QTimer(self)
        self.timer.setInterval(10)
        self.timer.timeout.connect(self.tick)
        self._last = time.monotonic()
        self._remaining = 0.
        self._generation = 0
        self._display = 0.

    @property
    def servo_limits(self):
        return self._servo_limits_service

    def clock(self):
        return float(self.engine.data.time) if self.engine else 0.

    def start(self, **options):
        from .engine import Simulation

        options.setdefault("height", .3)
        candidate = Simulation(**options)
        candidate.enabled.fill(False)
        self.stop()
        self.engine = candidate
        self.servo_limits._bounds.update(candidate.profile["servo_bounds"])
        self.servo_limits.changed.emit(self.servo_limits.bounds)
        self._last, self._remaining, self._display = time.monotonic(), 0., 0.
        self.paused = False
        self.timer.start()
        self.lifecycle_changed.emit()
        self.feedback()

    def stop(self):
        self._generation += 1
        self.torque_release_requested.emit()
        self.cancel_commands(list(self._commands))
        self.timer.stop()
        self.close_viewer()
        self.engine = None
        self.servo_limits.invalidate("Simulation stopped")
        self.lifecycle_changed.emit()

    def reset(self, *, drop_height=None, grounded=False):
        self.require_engine()
        if drop_height is not None and not .2 <= drop_height <= 2:
            raise ValueError("Drop height must be between 0.2 and 2 metres")
        self._generation += 1
        self.torque_release_requested.emit()
        self.cancel_commands(list(self._commands))
        if grounded:
            self.engine.reset_grounded()
        else:
            self.engine.reset()
        if drop_height is not None:
            joint_id = self.engine.mj.mj_name2id(
                self.engine.model, self.engine.mj.mjtObj.mjOBJ_JOINT, "floating_base")
            if joint_id < 0:
                raise ValueError("Dropping requires a free robot body")
            address = self.engine.model.jnt_qposadr[joint_id]
            self.engine.model.qpos0[address+2] = drop_height
            self.engine.data.qpos[address+2] = drop_height
            self.engine.mj.mj_forward(self.engine.model, self.engine.data)
        # Grounded policy resets retain the torque-supported servo state used
        # during training; ordinary resets and drops remain torque-free.
        if not grounded or drop_height is not None:
            self.engine.enabled.fill(False)
        self.paused = False
        self._last, self._remaining = time.monotonic(), 0.
        self.lifecycle_changed.emit()
        self.feedback()

    def require_engine(self):
        if self.engine is None:
            raise ValueError("Start MuJoCo in Simulation first")
        return self.engine

    def request_topic(self, topic, message_type, **_provider):
        if topic not in ("/saprog/joint_states", "/saprog/imu/data_raw", "/saprog/imu/orientation"):
            raise ValueError("Simulation supplies joint and IMU feedback")
        self.require_engine()
        return uuid.uuid4().hex

    def release(self, _token):
        pass

    def refresh_servo_limits(self):
        return self.servo_limits.refresh()

    def publish_joint_command(self, joints, positions, speed, torque):
        self.require_engine()
        return self._queue(lambda: self.engine.command(joints, positions, speed, torque), position=True)

    def set_servo_torque(self, joint, enabled):
        self.require_engine()
        index = SERVOS.index(joint)

        def apply():
            self.engine.enabled[index] = bool(enabled)
            if enabled:
                self.engine.reference[index] = self.engine.positions[index]

        return self._queue(apply)

    def release_all_torque(self):
        self.require_engine()
        self.torque_release_requested.emit()
        self.cancel_commands(list(self._commands))
        return self._queue(lambda: self.engine.enabled.fill(False))

    def _queue(self, callback, position=False):
        command_id = uuid.uuid4().hex
        self._commands[command_id] = (callback, position)
        return command_id

    def cancel_commands(self, ids):
        for command_id in list(ids):
            if self._commands.pop(command_id, None) is not None:
                self.command_result.emit(command_id, False, "Simulation command cancelled")

    def feedback(self):
        if not self.engine:
            return
        stamp = round(self.clock() * 1e9)
        self._feedback_time = self.clock()
        self.message_received.emit("/saprog/joint_states", {
            "name": list(SERVOS), "position": self.engine.positions.tolist(),
            "velocity": self.engine.velocities.tolist(),
            "header": {"stamp": {"sec": stamp//10**9, "nanosec": stamp % 10**9}},
            "_ros_received_at_ns": stamp})
        header = {"stamp": {"sec": stamp//10**9, "nanosec": stamp % 10**9}}
        quaternion = self.engine.data.qpos[3:7]  # MuJoCo w/x/y/z
        angular = self.engine.data.qvel[3:6]  # free-joint angular velocity is body-frame
        self.message_received.emit("/saprog/imu/data_raw", {
            "header": header, "_ros_received_at_ns": stamp,
            "angular_velocity": dict(zip(("x", "y", "z"), angular.tolist()))})
        self.message_received.emit("/saprog/imu/orientation", {
            "header": header, "_ros_received_at_ns": stamp,
            "quaternion": dict(zip(("w", "x", "y", "z"), quaternion.tolist()))})
        self.updated.emit(self.engine.metrics())
        self.control_boundary.emit()

    def _apply_commands(self):
        generation = self._generation
        for command_id in list(self._commands):
            command = self._commands.pop(command_id, None)
            if command is None:
                continue
            callback, position = command
            try:
                callback()
                if position:
                    self.position_published.emit(command_id, round(self.clock()*1e9))
                if self._generation != generation:
                    return
                self.command_result.emit(command_id, True, "Simulated command applied")
            except (ValueError, RuntimeError) as error:
                self.command_result.emit(command_id, False, str(error))

    def tick(self):
        now = time.monotonic()
        elapsed, self._last = min(now-self._last, .1), now
        if self.engine is None or self.paused:
            return
        generation = self._generation
        try:
            self._apply_commands()
            if self._generation != generation:
                return
            self._remaining += elapsed * self.rate
            dt = self.engine.model.opt.timestep
            budget = min(100, int((self._remaining+1e-10)/dt))
            while budget:
                until_feedback = max(1, round((self._feedback_time + PERIOD-self.clock())/dt))
                count = min(budget, until_feedback)
                self.engine.step(count)
                self._remaining -= count*dt
                budget -= count
                if self.clock()-self._feedback_time >= PERIOD-dt/2:
                    self.feedback()
                    if self._generation != generation:
                        return
                    # Policy inference runs on the boundary signal. Apply its
                    # command before advancing any remaining simulation time.
                    self._apply_commands()
                    if self._generation != generation:
                        return
            self._display += elapsed
            if self._display >= 1/30:
                self._display = 0.
                if self.viewer is not None:
                    if self.viewer.is_running():
                        self.viewer.sync()
                    else:
                        self.close_viewer()
        except Exception as error:
            self.stop()
            self.status_changed.emit("", f"Simulation stopped: {error}")

    def open_viewer(self):
        import mujoco.viewer

        self.require_engine()
        if self.viewer is None:
            self.viewer = mujoco.viewer.launch_passive(self.engine.model, self.engine.data)
            with self.viewer.lock():
                self.viewer.opt.geomgroup[1] = 0
                self.viewer.cam.distance = .65
                self.viewer.cam.lookat[:] = (0, 0, .12)

    def close_viewer(self):
        if self.viewer is not None:
            self.viewer.close()
            self.viewer = None

    close = stop


class RoutedLimits(QObject):
    changed = Signal(object)
    status_changed = Signal(str)

    def __init__(self, router):
        super().__init__(router)
        self.router = router
        for backend in (router.hardware, router.simulation):
            backend.servo_limits.changed.connect(
                lambda bounds, b=backend: self.changed.emit(bounds) if router.backend is b else None)

    @property
    def bounds(self):
        return self.router.backend.servo_limits.bounds

    @property
    def available(self):
        return self.router.backend.servo_limits.available

    def refresh(self):
        return self.router.backend.servo_limits.refresh()

    def require(self, joints):
        return self.router.backend.servo_limits.require(joints)

    def clamp(self, positions):
        return self.router.backend.servo_limits.clamp(positions)


class ControlRouter(QObject):
    """Controller-only destination; changing targets stops every producer first."""

    message_received = Signal(str, object)
    status_changed = Signal(str, str)
    command_result = Signal(str, bool, str)
    position_published = Signal(str, object)
    torque_release_requested = Signal()
    target_changed = Signal(str)
    control_boundary = Signal()

    def __init__(self, hardware, simulation):
        super().__init__(hardware)
        self.hardware, self.simulation = hardware, simulation
        self.backend = simulation
        self.tokens = {}
        self._servo_limits_service = RoutedLimits(self)
        simulation.control_boundary.connect(
            lambda: self.control_boundary.emit() if self.backend is simulation else None)
        for backend in (hardware, simulation):
            for name in ("message_received", "status_changed", "command_result",
                         "position_published", "torque_release_requested"):
                signal = getattr(self, name)
                getattr(backend, name).connect(
                    lambda *args, b=backend, s=signal: s.emit(*args) if self.backend is b else None)

    @property
    def servo_limits(self):
        return self._servo_limits_service

    def clock(self):
        return self.simulation.clock() if self.backend is self.simulation else time.monotonic()

    def select(self, target):
        if target not in ("simulation", "hardware"):
            raise ValueError("Unknown control target")
        backend = self.simulation if target == "simulation" else self.hardware
        if backend is self.backend:
            return
        self.torque_release_requested.emit()
        self.backend = backend
        # Keep subscription ownership valid for clients which retain their token.
        for token, (old, original, args, kwargs) in list(self.tokens.items()):
            old.release(original)
            self.tokens[token] = (backend, None, args, kwargs)
        self.servo_limits.changed.emit(self.servo_limits.bounds)
        self.target_changed.emit(target)

    def request_topic(self, *args, **kwargs):
        token = uuid.uuid4().hex
        self.tokens[token] = (self.backend, self.backend.request_topic(*args, **kwargs), args, kwargs)
        return token

    def _ensure_subscriptions(self):
        for token, (backend, original, args, kwargs) in list(self.tokens.items()):
            if original is None:
                self.tokens[token] = (backend, backend.request_topic(*args, **kwargs), args, kwargs)

    def release(self, token):
        if token in self.tokens:
            backend, original, _, _ = self.tokens.pop(token)
            if original is not None:
                backend.release(original)

    def publish_joint_command(self, *args):
        self._ensure_subscriptions()
        return self.backend.publish_joint_command(*args)

    def set_servo_torque(self, *args):
        self._ensure_subscriptions()
        return self.backend.set_servo_torque(*args)

    def release_all_torque(self):
        return self.backend.release_all_torque()

    def cancel_commands(self, ids):
        return self.backend.cancel_commands(ids)


def attach_simulation(hardware):
    if not hasattr(hardware, "simulation"):
        hardware.simulation = SimulationManager(hardware)
        hardware.controller_router = ControlRouter(hardware, hardware.simulation)
    return hardware.simulation
