"""Logical servo radians to the unchanged CAD joint frames.

Raw encoder signs/zeros belong exclusively to saprog_dynamixel/saprog.yaml.
These model corrections follow the saved rest/stand poses, not encoder signs.
"""

REFERENCE_RADIANS = .55

# (gain, offset) in q_URDF = gain * logical_servo_radians + offset.
# Hip origins and axes already mirror outward rotation across both sides and
# front/back mounts. Their zero is 0 rad, not the .55 rad linkage reference.
# Shoulder axes differ locally but transform to the same body-frame axis.
# The rest/newStand comparison isolates these motors: all four use identity,
# so increasing x2 swings the feet backward. An extra reflection swapped them.
# Right cranks already contain their reversal in the URDF; left cranks need it
# here so increasing a logical crank angle folds either side.
SERVO_MODEL_CALIBRATION = {
    "servo_11": (1., 0.),
    "servo_12": (1., 0.),
    "servo_13": (1., 0.),
    "servo_21": (1., 0.),
    "servo_22": (1., 0.),
    "servo_23": (1., 0.),
    "servo_31": (1., 0.),
    "servo_32": (1., 0.),
    "servo_33": (-1., 2 * REFERENCE_RADIANS),
    "servo_41": (1., 0.),
    "servo_42": (1., 0.),
    "servo_43": (-1., 2 * REFERENCE_RADIANS),
}


def model_calibration(servo):
    try:
        return SERVO_MODEL_CALIBRATION[servo]
    except KeyError as error:
        raise ValueError(f"No model calibration for {servo}") from error


def apply_model_calibration(mappings):
    for mapping in mappings:
        mapping.gain, mapping.offset = model_calibration(mapping.servo)
