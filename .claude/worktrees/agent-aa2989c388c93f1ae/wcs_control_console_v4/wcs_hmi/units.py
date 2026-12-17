from __future__ import annotations

# Motion parameters are now passed through to LCS in angular units:
# - velocity: deg/s
# - accel/decel: deg/s^2
#
# These helpers remain as compatibility wrappers so the rest of the code can
# keep calling the same functions without changing command-shaping logic.
DEG_PER_MM: float = 0.3378


def deg_to_mm(deg: float) -> float:
    return float(deg)


def deg_per_s_to_mm_per_s(deg_per_s: float) -> float:
    return float(deg_per_s)


def deg_per_s2_to_mm_per_s2(deg_per_s2: float) -> float:
    return float(deg_per_s2)
