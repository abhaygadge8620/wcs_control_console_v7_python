from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple


@dataclass(frozen=True)
class TrackerOutputSettings:
    jitter_reduction_mode: str = "none"
    publish_mode: str = "free_run"
    publish_cadence_hz: float = 50.0
    publish_period_ms: int = 50
    pixel_deadband_px: float = 4.0
    pixel_hold_band_px: float = 8.0
    angular_deadband_deg: float = 0.03
    max_pan_error_deg: float = 5.0
    max_tilt_error_deg: float = 5.0
    measurement_lowpass_alpha: float = 0.35
    max_measurement_jump_deg: float = 1.0
    publish_when_lost: bool = True
    lost_publish_period_ms: int = 250
    stale_after_ms: int = 300
    include_tracker_metadata: bool = True
    tracker_pan_invert: bool = False
    tracker_tilt_invert: bool = False
    one_euro_min_cutoff_hz: float = 1.0
    one_euro_beta: float = 0.0
    one_euro_derivative_cutoff_hz: float = 1.0


@dataclass
class TrackerMeasurementResult:
    pan_error_deg: float
    tilt_error_deg: float
    raw_pan_error_deg: float
    raw_tilt_error_deg: float
    pan_filter_derivative_deg_per_sec: float
    tilt_filter_derivative_deg_per_sec: float
    pixel_dx: float
    pixel_dy: float
    valid: bool
    reason: str


@dataclass
class TrackerMeasurementState:
    last_publish_monotonic: float = 0.0
    last_valid_monotonic: float = 0.0
    pan_error_filt_deg: float = 0.0
    tilt_error_filt_deg: float = 0.0
    last_pan_error_deg: Optional[float] = None
    last_tilt_error_deg: Optional[float] = None
    target_valid: bool = False
    lost_counter: int = 0
    frame_counter: int = 0
    last_camera_key: str = ""
    last_track_cam_id: int = 0
    last_frame_size: Tuple[int, int] = (0, 0)
    last_hfov_deg: float = 0.0
    last_vfov_deg: float = 0.0
    last_reason: str = "reset"
    last_result: Optional[TrackerMeasurementResult] = None
    last_pixel_dx: float = 0.0
    last_pixel_dy: float = 0.0
    last_raw_pan_error_deg: float = 0.0
    last_raw_tilt_error_deg: float = 0.0
    last_publish_pan_error_deg: float = 0.0
    last_publish_tilt_error_deg: float = 0.0
    last_publish_decision: str = ""
    last_measurement_monotonic: float = 0.0
    one_euro_pan_deg: Optional[float] = None
    one_euro_tilt_deg: Optional[float] = None
    one_euro_pan_derivative: float = 0.0
    one_euro_tilt_derivative: float = 0.0
    metadata: Dict[str, object] = field(default_factory=dict)


def _clamp(value: float, lower: float, upper: float) -> float:
    return max(float(lower), min(float(upper), float(value)))


def _normalize_jitter_reduction_mode(mode: str) -> str:
    normalized = str(mode or "").strip().lower().replace("-", "_")
    if normalized in {"none", "off", "raw", "bypass"}:
        return "none"
    if normalized in {"clamp_lpf", "clamp", "legacy"}:
        return "clamp_lpf"
    if normalized in {"one_euro", "oneeuro", "euro"}:
        return "one_euro"
    return "clamp_lpf"


def _shape_axis_pixels(raw_pixel_error: float, previous_error_deg: Optional[float], config: TrackerOutputSettings) -> Tuple[float, Optional[str]]:
    deadband_px = max(0.0, float(config.pixel_deadband_px))
    hold_band_px = max(deadband_px, float(config.pixel_hold_band_px))
    abs_px = abs(float(raw_pixel_error))
    was_active = previous_error_deg is not None and abs(float(previous_error_deg)) > 1e-9

    if abs_px <= deadband_px:
        return 0.0, "pixel_deadband"
    if not was_active and abs_px <= hold_band_px:
        return 0.0, "pixel_hold_band"
    return float(raw_pixel_error), None


def _pixels_to_angle_deg(pixel_error: float, frame_extent: int, fov_deg: float) -> float:
    half_extent = max(1.0, float(frame_extent) / 2.0)
    half_fov_rad = math.radians(max(1e-6, float(fov_deg))) / 2.0
    normalized = float(pixel_error) / half_extent
    return math.degrees(math.atan(normalized * math.tan(half_fov_rad)))


def _alpha_for_cutoff(cutoff_hz: float, dt_sec: float) -> float:
    safe_cutoff_hz = max(1e-6, float(cutoff_hz))
    safe_dt_sec = max(1e-6, float(dt_sec))
    tau = 1.0 / (2.0 * math.pi * safe_cutoff_hz)
    return 1.0 / (1.0 + (tau / safe_dt_sec))


def _apply_one_euro_filter(
    *,
    raw_value: float,
    previous_filtered_value: Optional[float],
    previous_filtered_derivative: float,
    dt_sec: float,
    min_cutoff_hz: float,
    beta: float,
    derivative_cutoff_hz: float,
) -> Tuple[float, float]:
    if previous_filtered_value is None:
        return float(raw_value), 0.0

    safe_dt_sec = max(1e-6, float(dt_sec))
    raw_derivative = (float(raw_value) - float(previous_filtered_value)) / safe_dt_sec
    derivative_alpha = _alpha_for_cutoff(derivative_cutoff_hz, safe_dt_sec)
    filtered_derivative = float(previous_filtered_derivative) + derivative_alpha * (raw_derivative - float(previous_filtered_derivative))
    cutoff_hz = max(1e-6, float(min_cutoff_hz)) + max(0.0, float(beta)) * abs(filtered_derivative)
    signal_alpha = _alpha_for_cutoff(cutoff_hz, safe_dt_sec)
    filtered_value = float(previous_filtered_value) + signal_alpha * (float(raw_value) - float(previous_filtered_value))
    return filtered_value, filtered_derivative


def _shape_axis_angle(
    *,
    raw_angle_deg: float,
    previous_error_deg: Optional[float],
    angular_limit_deg: float,
    config: TrackerOutputSettings,
) -> Tuple[float, List[str]]:
    reasons: List[str] = []
    shaped = float(raw_angle_deg)

    if abs(shaped) <= max(0.0, float(config.angular_deadband_deg)):
        return 0.0, ["angular_deadband"]

    limit = max(0.0, float(angular_limit_deg))
    if limit > 0.0 and abs(shaped) > limit:
        shaped = math.copysign(limit, shaped)
        reasons.append("angular_clamp")

    jump_limit = max(0.0, float(config.max_measurement_jump_deg))
    if previous_error_deg is not None and jump_limit > 0.0:
        delta = shaped - float(previous_error_deg)
        if abs(delta) > jump_limit:
            shaped = float(previous_error_deg) + math.copysign(jump_limit, delta)
            reasons.append("jump_clamp")

    alpha = _clamp(float(config.measurement_lowpass_alpha), 0.0, 1.0)
    if previous_error_deg is not None and abs(float(previous_error_deg)) > 1e-9 and 0.0 < alpha < 1.0:
        shaped = float(previous_error_deg) + alpha * (shaped - float(previous_error_deg))
        reasons.append("lowpass")

    if abs(shaped) <= max(0.0, float(config.angular_deadband_deg)):
        shaped = 0.0
        reasons.append("angular_deadband")

    return shaped, reasons


def shape_tracker_measurement(
    raw_pixel_dx: float,
    raw_pixel_dy: float,
    frame_width: int,
    frame_height: int,
    hfov_deg: float,
    vfov_deg: float,
    previous_pan_error_deg: Optional[float],
    previous_tilt_error_deg: Optional[float],
    config: TrackerOutputSettings,
    dt_sec: Optional[float] = None,
    previous_pan_filtered_deg: Optional[float] = None,
    previous_tilt_filtered_deg: Optional[float] = None,
    previous_pan_derivative_deg_per_sec: float = 0.0,
    previous_tilt_derivative_deg_per_sec: float = 0.0,
) -> TrackerMeasurementResult:
    """
    Converts tracker pixel error into bounded angular error.

    Positive `raw_pixel_dx` means the target is to the right of image centre.
    Positive published pan means the mount should pan right to bring the reticle to the target.
    Positive `raw_pixel_dy` means the target is below image centre in image coordinates.
    Positive published tilt means the mount should tilt up, so the Y axis is inverted by default.
    """
    if frame_width <= 0 or frame_height <= 0:
        return TrackerMeasurementResult(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, float(raw_pixel_dx), float(raw_pixel_dy), False, "invalid_frame_size")
    if hfov_deg <= 0.0 or vfov_deg <= 0.0:
        return TrackerMeasurementResult(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, float(raw_pixel_dx), float(raw_pixel_dy), False, "invalid_fov")

    pixel_dx, pan_pixel_reason = _shape_axis_pixels(raw_pixel_dx, previous_pan_error_deg, config)
    pixel_dy, tilt_pixel_reason = _shape_axis_pixels(raw_pixel_dy, previous_tilt_error_deg, config)

    raw_pan_error_deg = _pixels_to_angle_deg(raw_pixel_dx, frame_width, hfov_deg)
    raw_tilt_error_deg = -_pixels_to_angle_deg(raw_pixel_dy, frame_height, vfov_deg)
    if bool(config.tracker_pan_invert):
        raw_pan_error_deg *= -1.0
    if bool(config.tracker_tilt_invert):
        raw_tilt_error_deg *= -1.0

    mode = _normalize_jitter_reduction_mode(config.jitter_reduction_mode)

    if mode == "none":
        shaped_pan_error_deg = float(raw_pan_error_deg)
        shaped_tilt_error_deg = float(raw_tilt_error_deg)
        pan_derivative = 0.0
        tilt_derivative = 0.0
        pan_reasons = ["none"]
        tilt_reasons = ["none"]
    elif mode == "one_euro":
        effective_dt_sec = max(1e-6, float(dt_sec if dt_sec is not None else float(config.publish_period_ms) / 1000.0))
        filtered_input_pan_deg = 0.0 if pixel_dx == 0.0 else _pixels_to_angle_deg(pixel_dx, frame_width, hfov_deg)
        filtered_input_tilt_deg = 0.0 if pixel_dy == 0.0 else -_pixels_to_angle_deg(pixel_dy, frame_height, vfov_deg)
        if bool(config.tracker_pan_invert):
            filtered_input_pan_deg *= -1.0
        if bool(config.tracker_tilt_invert):
            filtered_input_tilt_deg *= -1.0

        shaped_pan_error_deg, pan_derivative = _apply_one_euro_filter(
            raw_value=filtered_input_pan_deg,
            previous_filtered_value=previous_pan_filtered_deg,
            previous_filtered_derivative=previous_pan_derivative_deg_per_sec,
            dt_sec=effective_dt_sec,
            min_cutoff_hz=float(config.one_euro_min_cutoff_hz),
            beta=float(config.one_euro_beta),
            derivative_cutoff_hz=float(config.one_euro_derivative_cutoff_hz),
        )
        shaped_tilt_error_deg, tilt_derivative = _apply_one_euro_filter(
            raw_value=filtered_input_tilt_deg,
            previous_filtered_value=previous_tilt_filtered_deg,
            previous_filtered_derivative=previous_tilt_derivative_deg_per_sec,
            dt_sec=effective_dt_sec,
            min_cutoff_hz=float(config.one_euro_min_cutoff_hz),
            beta=float(config.one_euro_beta),
            derivative_cutoff_hz=float(config.one_euro_derivative_cutoff_hz),
        )
        pan_reasons = []
        tilt_reasons = []
        if pan_pixel_reason:
            pan_reasons.append(pan_pixel_reason)
        pan_reasons.append("one_euro")
        if tilt_pixel_reason:
            tilt_reasons.append(tilt_pixel_reason)
        tilt_reasons.append("one_euro")

        pan_limit = max(0.0, float(config.max_pan_error_deg))
        tilt_limit = max(0.0, float(config.max_tilt_error_deg))
        if pan_limit > 0.0 and abs(shaped_pan_error_deg) > pan_limit:
            shaped_pan_error_deg = math.copysign(pan_limit, shaped_pan_error_deg)
            pan_reasons.append("safety_clamp")
        if tilt_limit > 0.0 and abs(shaped_tilt_error_deg) > tilt_limit:
            shaped_tilt_error_deg = math.copysign(tilt_limit, shaped_tilt_error_deg)
            tilt_reasons.append("safety_clamp")
    else:
        pan_derivative = 0.0
        tilt_derivative = 0.0
        if pixel_dx == 0.0:
            shaped_pan_error_deg = 0.0
            pan_reasons = [pan_pixel_reason or "pixel_deadband"]
        else:
            shaped_pan_error_deg, pan_reasons = _shape_axis_angle(
                raw_angle_deg=(raw_pan_error_deg if pixel_dx != 0.0 else 0.0),
                previous_error_deg=previous_pan_error_deg,
                angular_limit_deg=float(config.max_pan_error_deg),
                config=config,
            )

        if pixel_dy == 0.0:
            shaped_tilt_error_deg = 0.0
            tilt_reasons = [tilt_pixel_reason or "pixel_deadband"]
        else:
            shaped_tilt_error_deg, tilt_reasons = _shape_axis_angle(
                raw_angle_deg=(raw_tilt_error_deg if pixel_dy != 0.0 else 0.0),
                previous_error_deg=previous_tilt_error_deg,
                angular_limit_deg=float(config.max_tilt_error_deg),
                config=config,
            )

    reason_parts = []
    for label, reasons in (("pan", pan_reasons), ("tilt", tilt_reasons)):
        cleaned = [reason for reason in reasons if reason and reason != "ok"]
        if cleaned:
            reason_parts.append(f"{label}:{'+'.join(cleaned)}")
    if not reason_parts:
        reason_parts.append("ok")

    return TrackerMeasurementResult(
        pan_error_deg=float(shaped_pan_error_deg),
        tilt_error_deg=float(shaped_tilt_error_deg),
        raw_pan_error_deg=float(raw_pan_error_deg),
        raw_tilt_error_deg=float(raw_tilt_error_deg),
        pan_filter_derivative_deg_per_sec=float(pan_derivative),
        tilt_filter_derivative_deg_per_sec=float(tilt_derivative),
        pixel_dx=float(raw_pixel_dx),
        pixel_dy=float(raw_pixel_dy),
        valid=True,
        reason=",".join(reason_parts),
    )


def demo_tracker_measurement_sequence(
    sequence_px: Tuple[float, ...] = (0, 1, 2, 3, 5, 8, 12, 8, 4, 2, -2, -5, -10, 0),
    *,
    frame_width: int = 1920,
    frame_height: int = 1080,
    hfov_deg: float = 10.0,
    vfov_deg: float = 5.625,
    config: Optional[TrackerOutputSettings] = None,
) -> List[TrackerMeasurementResult]:
    cfg = config or TrackerOutputSettings()
    results: List[TrackerMeasurementResult] = []
    previous_pan: Optional[float] = None
    for pixel_dx in sequence_px:
        result = shape_tracker_measurement(
            raw_pixel_dx=float(pixel_dx),
            raw_pixel_dy=0.0,
            frame_width=frame_width,
            frame_height=frame_height,
            hfov_deg=hfov_deg,
            vfov_deg=vfov_deg,
            previous_pan_error_deg=previous_pan,
            previous_tilt_error_deg=0.0,
            config=cfg,
        )
        results.append(result)
        previous_pan = result.pan_error_deg
    return results


if __name__ == "__main__":
    for index, result in enumerate(demo_tracker_measurement_sequence(), start=1):
        print(
            f"{index:02d} px={result.pixel_dx:+5.1f} raw={result.raw_pan_error_deg:+0.4f} "
            f"out={result.pan_error_deg:+0.4f} valid={int(result.valid)} reason={result.reason}"
        )
