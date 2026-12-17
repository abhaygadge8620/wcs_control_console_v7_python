from __future__ import annotations


def wrap_0_360(a: float) -> float:
    return float(a) % 360.0


def wrap_m180_180(a: float) -> float:
    return (float(a) + 180.0) % 360.0 - 180.0


def angle_diff_signed(a: float, b: float) -> float:
    return wrap_m180_180(float(a) - float(b))


def abs_encoder_deg_to_ui_rel_deg(abs_raw_deg: float, *, zero_abs_deg: float) -> float:
    abs_norm = wrap_0_360(abs_raw_deg)
    zero_norm = wrap_0_360(zero_abs_deg)
    return angle_diff_signed(abs_norm, zero_norm)


def ui_target_abs_deg_to_drive_rel_deg(target_abs_deg: float, *, zero_abs_deg: float) -> float:
    target_norm = wrap_0_360(target_abs_deg)
    zero_norm = wrap_0_360(zero_abs_deg)
    return angle_diff_signed(target_norm, zero_norm)


def ui_rel_deg_to_abs_encoder_deg(ui_rel_deg: float, *, zero_abs_deg: float) -> float:
    zero_norm = wrap_0_360(zero_abs_deg)
    return wrap_0_360(zero_norm + float(ui_rel_deg))


def ui_deg_to_physical_deg(ui_deg: float, *, zero_offset_deg: float) -> float:
    return ui_rel_deg_to_abs_encoder_deg(ui_deg, zero_abs_deg=zero_offset_deg)


def physical_deg_to_ui_deg(physical_deg: float, *, zero_offset_deg: float) -> float:
    return abs_encoder_deg_to_ui_rel_deg(physical_deg, zero_abs_deg=zero_offset_deg)
