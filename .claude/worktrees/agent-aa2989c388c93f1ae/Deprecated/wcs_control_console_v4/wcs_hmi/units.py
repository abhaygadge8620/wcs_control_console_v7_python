from __future__ import annotations

# LCS expects motion parameters in linear units:
# - velocity: mm/s
# - accel/decel: mm/s^2
#
# UI/config currently specify these as angular rates (deg/s, deg/s^2).
# Convert by dividing by this factor:
#   mm = deg / DEG_PER_MM
DEG_PER_MM: float = 0.3378


def deg_to_mm(deg: float) -> float:
    return float(deg) / DEG_PER_MM


def deg_per_s_to_mm_per_s(deg_per_s: float) -> float:
    return float(deg_per_s) / DEG_PER_MM


def deg_per_s2_to_mm_per_s2(deg_per_s2: float) -> float:
    return float(deg_per_s2) / DEG_PER_MM

