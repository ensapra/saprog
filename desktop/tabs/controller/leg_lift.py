"""Coordinated Cartesian actions using the single-leg kinematics and live engine."""

import numpy as np
from robot_calibration import REFERENCE_RADIANS, apply_model_calibration

from tabs.leg_test.joystick import CartesianJoystick
from tabs.leg_test.urdf_model import DESCRIPTION, LEGS, SingleLegModel

LEG_DIRECTIONS = {
    "legs_up": (0., 0., 1.), "legs_down": (0., 0., -1.),
    "legs_left": (0., 1., 0.), "legs_right": (0., -1., 0.),
    "legs_forward": (1., 0., 0.), "legs_backward": (-1., 0., 0.),
}

HARDWARE_REFERENCE_RADIANS = REFERENCE_RADIANS


class AllLegModel:
    """Expose four feet as one displacement from their captured starting positions."""

    def __init__(self, bounds):
        self.legs = [SingleLegModel(DESCRIPTION / "urdf/URDF.urdf", leg, bounds)
                     for leg in LEGS]
        for leg in self.legs:
            apply_model_calibration(leg.mappings)
        self.bounds = bounds
        self.mappings = [mapping for leg in self.legs for mapping in leg.mappings]
        # All three joints participate so feet can move in X, Y and Z from the
        # actual pose. Single-leg live control still centers and locks its x1.
        self.x1_servos = ()

    def in_limits(self, pose):
        return all(leg.in_limits(pose) for leg in self.legs)

    def foot_position(self, pose):
        self.origins = [leg.foot_position(pose) for leg in self.legs]
        return np.zeros(3)

    def cartesian_jog(self, displacement, seed, *, target=None, max_joint_step=None, fixed=None):
        # Solve the same increment for every leg. If any leg reaches a boundary,
        # shorten the whole step, so the remaining feet cannot keep moving alone.
        target = np.zeros(3) if target is None else target
        displacement = np.asarray(displacement, dtype=float)
        if displacement.shape != (3,) or not np.isfinite(displacement).all():
            raise ValueError("Foot motion must contain three finite coordinates")
        fraction = 1.
        for _ in range(12):
            proposed = target + displacement*fraction
            pose = {}
            try:
                for leg, origin in zip(self.legs, self.origins):
                    leg_seed = {m.servo: seed[m.servo] for m in leg.mappings}
                    leg_fixed = {s: v for s, v in (fixed or {}).items() if s in leg_seed}
                    solved = leg.solve(origin+proposed, leg_seed, tolerance=1e-6,
                                       max_iterations=24, fixed=leg_fixed)
                    if max_joint_step is not None and any(
                        abs(solved[s]-seed[s]) > max_joint_step+1e-9 for s in solved
                    ):
                        raise ValueError("Servo speed ceiling reached")
                    pose.update(solved)
                return pose, proposed
            except ValueError:
                fraction *= .5
        return dict(seed), target.copy()


class MappedLegJoystick(CartesianJoystick):
    """Receive a normalized XYZ velocity from the Controller's regular mappings."""

    def _direction(self):
        return np.asarray(self.axes, dtype=float)
