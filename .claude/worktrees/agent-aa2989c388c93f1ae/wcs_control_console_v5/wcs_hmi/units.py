from __future__ import annotations

# Motion values are entered in degrees-based units and are now forwarded
# unchanged to the command layer for compatibility with existing callers.


def deg_to_mm(deg: float) -> float:
    return float(deg)


def deg_per_s_to_mm_per_s(deg_per_s: float) -> float:
    return float(deg_per_s)


def deg_per_s2_to_mm_per_s2(deg_per_s2: float) -> float:
    return float(deg_per_s2)

