"""AX-18A endpoint specifications at 12 V, from the ROBOTIS e-Manual.

https://emanual.robotis.com/docs/en/dxl/ax/ax-18a/
The motoring torque-speed line is an approximation, not a measured curve.
"""

import math

import numpy as np

STALL_TORQUE = 1.8  # N m; instantaneous/static endpoint, not continuous torque.
NO_LOAD_SPEED = 97 * 2 * math.pi / 60  # rad/s at 12 V.
SPEED_UNIT = .111 * 2 * math.pi / 60  # Moving Speed register units in joint mode.
MAX_REGISTER = 1023


def torque_capacity(requested, velocity, torque_fraction, strength=1.):
    """Intersect the register's torque ceiling with the available motoring torque.

    Retain the command ceiling for braking, rather than reducing braking effort
    at the no-load motoring speed. The supply/electrical response is not modeled.
    """
    envelope = np.where(requested*velocity > 0,
                        np.clip(1-abs(velocity)/NO_LOAD_SPEED, 0, 1), 1.)
    return STALL_TORQUE * strength * np.minimum(torque_fraction, envelope)
