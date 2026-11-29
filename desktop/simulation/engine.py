"""Deterministic fixed-step AX-style actuation, shared by desktop and Gym."""

import xml.etree.ElementTree as ET
from collections import deque

import numpy as np
from robot_calibration import model_calibration

from .actuator import MAX_REGISTER, NO_LOAD_SPEED, SPEED_UNIT, torque_capacity
from .model import JOINTS, SERVOS, URDF, bounds_profile, build_model, configuration_signature

# Policy nominal stand: snapshots/stand.json, per leg (x1, x2, x3) = (0, 0.5, 0.4).
# More upright than the earlier (0, 0.55, 0.55) crouch and steadier on the robot.
NOMINAL = np.array([{"1": 0., "2": .5, "3": .4}[s[-1]] for s in SERVOS])
POLICY_SPAWN_HEIGHT = .16


class Simulation:
    def __init__(self, *, urdf=URDF, profile=None, supported=False, timestep=.001,
                 height=.16, initial=None):
        import mujoco

        self.mj = mujoco
        self.signature = configuration_signature(urdf)
        self.profile = profile or bounds_profile()
        self.bounds = np.array([self.profile["servo_bounds"][s] for s in SERVOS])
        self.model = build_model(urdf=urdf, profile=self.profile, supported=supported,
                                 timestep=timestep, height=height)
        self.data = mujoco.MjData(self.model)
        self.base_id = self.model.body("base").id
        self.floor_id = self.model.geom("floor").id
        self.default_body_mass = self.model.body_mass.copy()
        self.default_body_ipos = self.model.body_ipos.copy()
        self.default_solref = self.model.geom_solref.copy()
        self.qadr = np.array([self.model.joint(j).qposadr[0] for j in JOINTS])
        self.vadr = np.array([self.model.joint(j).dofadr[0] for j in JOINTS])
        self.aids = np.array([self.model.actuator(s).id for s in SERVOS])
        self.gains, self.offsets = np.array([model_calibration(s) for s in SERVOS]).T
        self.initial = NOMINAL.copy() if initial is None else np.array([initial[s] for s in SERVOS])
        if (not np.isfinite(self.initial).all() or np.any(self.initial < self.bounds[:, 0])
                or np.any(self.initial > self.bounds[:, 1])):
            raise ValueError("Initial pose is outside the simulation bounds")
        self.mimics = [(j.get("name"), m.get("joint"), float(m.get("multiplier", "1")),
                        float(m.get("offset", "0"))) for j in ET.parse(urdf).getroot().findall("joint")
                       if (m := j.find("mimic")) is not None]
        self.strength = 1.
        self.x3_worst_case_factor = float(self.profile.get("mechanism", {}).get(
            "x3_worst_case_factor", 1.))
        self.x3_indices = np.array([index for index, servo in enumerate(SERVOS)
                                    if servo.endswith(("13", "23", "33", "43"))])
        self.kp = 12.
        self.kd = .12
        self.latency_steps = 0
        self.strength_factors = np.ones(12)
        self.deadband = 0.
        self._target_queue = deque()
        self.reset()

    @property
    def positions(self):
        return (self.data.qpos[self.qadr] - self.offsets) / self.gains

    @property
    def velocities(self):
        return self.data.qvel[self.vadr] / self.gains

    def reset(self):
        self.model.body_mass[:] = self.default_body_mass
        self.model.body_ipos[:] = self.default_body_ipos
        self.model.geom_solref[:] = self.default_solref
        self.mj.mj_setConst(self.model, self.data)
        self.latency_steps = 0
        self.strength_factors = np.ones(12)
        self.deadband = 0.
        self._target_queue.clear()
        self.mj.mj_resetData(self.model, self.data)
        self.data.qpos[self.qadr] = self.initial * self.gains + self.offsets
        for follower, driver, multiplier, offset in self.mimics:
            self.data.qpos[self.model.joint(follower).qposadr[0]] = (
                multiplier * self.data.qpos[self.model.joint(driver).qposadr[0]] + offset)
        self.targets = self.initial.copy()
        self.reference = self.targets.copy()
        self.speeds = np.full(12, 100 * SPEED_UNIT)
        self.torque = np.ones(12)
        self.enabled = np.ones(12, dtype=bool)
        self.saturation = np.zeros(12, dtype=bool)
        self.mj.mj_forward(self.model, self.data)

    def randomize_dynamics(self, rng):
        """Apply bounded actuator, contact, mass and feedback imperfections."""
        self.latency_steps = int(rng.integers(0, 2))
        self.strength_factors = rng.uniform(.9, 1.1, 12)
        self.deadband = rng.uniform(0., .008)
        self.model.body_mass[self.base_id] = (self.default_body_mass[self.base_id]
                                              * rng.uniform(.95, 1.05))
        self.model.body_ipos[self.base_id, :2] = (self.default_body_ipos[self.base_id, :2]
                                                  + rng.normal(0., .004, 2))
        self.model.geom_solref[self.floor_id, 0] = (self.default_solref[self.floor_id, 0]
                                                    * rng.uniform(.7, 1.4))
        # mj_setConst evaluates the model at qpos0 using `data` as scratch, which
        # overwrites the state. Preserve the grounded stand (and any pose offset)
        # so randomized episodes do not restart from the airborne model default.
        qpos, qvel = self.data.qpos.copy(), self.data.qvel.copy()
        act, time = self.data.act.copy(), self.data.time
        self.mj.mj_setConst(self.model, self.data)
        self.data.qpos[:], self.data.qvel[:] = qpos, qvel
        self.data.act[:], self.data.time = act, time
        self.data.qacc_warmstart[:] = 0.
        self.mj.mj_forward(self.model, self.data)

    def reset_grounded(self):
        """Reset a policy episode to a repeatable, torque-supported stand.

        Cache the settled pose, not an airborne spawn. Interactive reset/drop
        keeps using reset() and its existing torque-free behavior.
        """
        self.reset()
        if not hasattr(self, "_standing_qpos"):
            # Interactive drop height is configurable, but policy training
            # always settles from the same free-body starting height.
            joint_id = self.mj.mj_name2id(
                self.model, self.mj.mjtObj.mjOBJ_JOINT, "floating_base")
            if joint_id >= 0:
                self.data.qpos[self.model.jnt_qposadr[joint_id]+2] = POLICY_SPAWN_HEIGHT
                self.mj.mj_forward(self.model, self.data)
            self.step(round(1. / self.model.opt.timestep))
            metrics = self.metrics()
            if metrics["height"] < .065 or metrics["tilt"] > .35:
                raise ValueError("Nominal pose cannot settle into a stable stand")
            self._standing_qpos = self.data.qpos.copy()
        self.data.qpos[:] = self._standing_qpos
        self.data.qvel[:] = 0.
        self.data.qacc_warmstart[:] = 0.
        self.data.time = 0.
        self.targets = self.initial.copy()
        self.reference = self.initial.copy()
        self.mj.mj_forward(self.model, self.data)

    def apply_pose_offset(self, offset):
        """Offset the reset pose slightly without moving the servo targets."""
        pose = np.clip(self.initial + np.asarray(offset, dtype=float),
                       self.bounds[:, 0], self.bounds[:, 1])
        self.data.qpos[self.qadr] = pose * self.gains + self.offsets
        for follower, driver, multiplier, joint_offset in self.mimics:
            self.data.qpos[self.model.joint(follower).qposadr[0]] = (
                multiplier * self.data.qpos[self.model.joint(driver).qposadr[0]]
                + joint_offset)
        self.mj.mj_forward(self.model, self.data)

    def command(self, joints, positions, speed, torque):
        joints = list(joints)
        values = np.asarray(positions, dtype=float)
        speeds = np.broadcast_to(np.asarray(speed, dtype=float), (len(joints),))
        if (not joints or len(set(joints)) != len(joints) or set(joints) - set(SERVOS)
                or values.shape != (len(joints),) or not np.isfinite(values).all()
                or not np.isfinite(speeds).all() or np.any((speeds < 1) | (speeds > 1023))
                or not np.isfinite(torque) or not 0 <= torque <= 1023):
            raise ValueError("Invalid logical servo command")
        indices = [SERVOS.index(s) for s in joints]
        for index in indices:
            if not self.enabled[index]:
                self.reference[index] = self.positions[index]
        clipped = np.clip(values, self.bounds[indices, 0], self.bounds[indices, 1])
        if self.latency_steps:
            self._target_queue.append(clipped.copy())
            if len(self._target_queue) > self.latency_steps:
                self.targets[indices] = self._target_queue.popleft()
        else:
            self.targets[indices] = clipped
        self.speeds[indices] = np.minimum(speeds * SPEED_UNIT, NO_LOAD_SPEED)
        self.torque[indices] = torque / MAX_REGISTER
        self.enabled[indices] = True

    def step(self, count=1):
        for _ in range(count):
            q, v = self.positions, self.velocities
            step = self.speeds * self.model.opt.timestep
            self.reference += np.clip(self.targets - self.reference, -step, step)
            error = self.reference - q
            error[abs(error) < self.deadband] = 0.
            requested = self.kp * error - self.kd * v
            strengths = self.strength * self.strength_factors
            strengths[self.x3_indices] /= self.x3_worst_case_factor
            cap = torque_capacity(requested, v, self.torque, strengths)
            force = np.clip(requested, -cap, cap) * self.enabled
            self.saturation = (abs(requested) > cap) & self.enabled
            self.data.ctrl[self.aids] = force / self.gains
            self.mj.mj_step(self.model, self.data)
            if not np.isfinite(self.data.qpos).all() or not np.isfinite(self.data.qvel).all():
                raise RuntimeError("Physics became non-finite; reduce timestep or servo gains")
        if count:
            # mj_step integrates qpos after calculating transforms. Refresh once
            # at the control boundary so rewards, contacts and IMU share a pose.
            self.mj.mj_forward(self.model, self.data)

    def metrics(self):
        body = self.data.body("base")
        return {"time": float(self.data.time), "height": float(body.xpos[2]),
                "tilt": float(np.arccos(np.clip(body.xmat.reshape(3, 3)[2, 2], -1, 1))),
                "tracking_error": float(np.max(abs(self.targets-self.positions))),
                "saturated": int(self.saturation.sum()), "contacts": int(self.data.ncon)}
