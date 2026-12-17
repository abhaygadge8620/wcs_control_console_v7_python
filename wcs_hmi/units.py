from __future__ import annotations

# Motion parameters are now passed through to LCS in angular units:
# - velocity: deg/s
# - accel/decel: deg/s^2
#
# These helpers remain as compatibility wrappers so the rest of the code can
# keep calling the same functions without changing command-shaping logic.
DEG_PER_MM: float = 0.3378
ANGLE_ENCODER_COUNTS_PER_REV: int = 4096
ANGLE_SNAP_DEG: float = 360.0 / float(ANGLE_ENCODER_COUNTS_PER_REV)
ANGLE_PRECISION_DECIMALS: int = 2
VELOCITY_PRECISION_DECIMALS: int = 3
ACCEL_PRECISION_DECIMALS: int = 2


def deg_to_mm(deg: float) -> float:
    return float(deg)


def deg_per_s_to_mm_per_s(deg_per_s: float) -> float:
    return float(deg_per_s)


def deg_per_s2_to_mm_per_s2(deg_per_s2: float) -> float:
    return float(deg_per_s2)


def snap_angle_deg(angle_deg: float, quantum_deg: float = ANGLE_SNAP_DEG) -> float:
    quantum = abs(float(quantum_deg))
    if quantum <= 1e-12:
        return float(angle_deg)
    return round(float(angle_deg) / quantum) * quantum


def round_command_decimals(value: float, decimals: int = ANGLE_PRECISION_DECIMALS) -> float:
    return round(float(value), int(decimals))


def normalize_command_angle_deg(angle_deg: float) -> float:
    # Command targets are dispatched in engineering degrees and the tracker
    # runtime is already quantization-aware upstream. Snapping here to the
    # legacy 12-bit encoder grid collapses successive 0.01 deg tracker steps
    # back onto the same absolute target and prevents live tracking motion.
    return round_command_decimals(float(angle_deg), ANGLE_PRECISION_DECIMALS)


def normalize_positive_command_value(value: float) -> float:
    return max(0.0, round_command_decimals(abs(float(value)), ANGLE_PRECISION_DECIMALS))

def normalize_positive_velocity_command_value(value: float) -> float:
    magnitude = abs(float(value))
    if magnitude <= 0.0:
        return 0.0
    return max(
        10 ** (-VELOCITY_PRECISION_DECIMALS),
        round_command_decimals(magnitude, VELOCITY_PRECISION_DECIMALS),
    )


def normalize_positive_accel_command_value(value: float) -> float:
    magnitude = abs(float(value))
    if magnitude <= 0.0:
        return 0.0
    return max(
        10 ** (-ACCEL_PRECISION_DECIMALS),
        round_command_decimals(magnitude, ACCEL_PRECISION_DECIMALS),
    )


def normalize_signed_velocity_deg_s(value: float, *, zero_epsilon: float = 1e-9) -> float:
    velocity = float(value)
    if abs(velocity) <= float(zero_epsilon):
        return 0.0
    return float(velocity)
