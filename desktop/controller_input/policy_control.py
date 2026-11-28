"""Pure controller-to-velocity mapping; axis numbers are supplied by the user."""

import math


def axis_value(axes, binding):
    if binding is None:
        return 0.
    index, mode = binding
    if type(index) is not int or not 0 <= index < len(axes):
        raise ValueError("Configured policy axis is unavailable")
    value = axes[index]
    if not math.isfinite(value) or abs(value) > 1.001:
        raise ValueError("Invalid policy axis value")
    value = max(-1., min(1., value))
    if mode == "signed":
        return value
    if mode == "inverted":
        return -value
    if mode == "trigger_centered":
        return (value + 1.) / 2.
    if mode == "trigger_reversed":
        return (1. - value) / 2.
    if mode == "trigger_unipolar":
        if value < -0.001:
            raise ValueError("Unipolar trigger must report 0 to 1")
        return max(0., value)
    raise ValueError("Unknown policy axis mode")


def velocity_command(axes, pressed, config):
    """Radial deadzone, direction-preserving elliptical speed cap, independent yaw."""
    if any(not math.isfinite(v) or abs(v) > 1.001 for v in axes):
        raise ValueError("Invalid controller input")
    deadzone = config.get("deadzone", .15)
    limits = config.get("limits", (.1, .05, .4))
    if (not math.isfinite(deadzone) or not 0 <= deadzone < 1 or len(limits) != 3
            or any(not math.isfinite(v) or v < 0 for v in limits)):
        raise ValueError("Invalid policy control limits or deadzone")
    x = axis_value(axes, config.get("x"))
    y = axis_value(axes, config.get("y"))
    if not limits[0]:
        x = 0.
    if not limits[1]:
        y = 0.
    radius = math.hypot(x, y)
    magnitude = max(0., (min(radius, 1.) - deadzone) / (1. - deadzone))
    if magnitude:
        dx, dy = x / radius, y / radius
        scale = magnitude / math.hypot(dx / limits[0] if dx else 0.,
                                       dy / limits[1] if dy else 0.)
        x, y = dx * scale, dy * scale
    else:
        x = y = 0.

    def amount(key):
        value = axis_value(axes, config.get(key))
        return math.copysign(max(0., (abs(value) - deadzone) / (1. - deadzone)), value)

    yaw = (amount("turn") + amount("left") - amount("right")
           + float(config.get("left_button") in pressed)
           - float(config.get("right_button") in pressed))
    return (x, y, max(-1., min(1., yaw)) * limits[2])
