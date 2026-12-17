from __future__ import annotations

import math


def expo_square(v: float) -> float:
    """Expo curve used by joystick position mode: sign(v) * |v|^2."""
    v = float(v)
    return math.copysign(abs(v) * abs(v), v)


def shape_after_deadband(v: float, deadband: float) -> float:
    """Map joystick input to a linear 0..1 range after removing deadband."""
    v = float(v)
    deadband = max(0.0, min(0.95, float(deadband)))
    mag = abs(v)
    if mag <= deadband:
        return 0.0
    scaled = (mag - deadband) / max(1e-6, 1.0 - deadband)
    return math.copysign(max(0.0, min(1.0, scaled)), v)

