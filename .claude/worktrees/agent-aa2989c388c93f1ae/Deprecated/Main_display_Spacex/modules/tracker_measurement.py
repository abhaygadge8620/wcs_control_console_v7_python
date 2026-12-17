from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple


@dataclass(frozen=True)
class TrackerOutputSettings:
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


@dataclass
class TrackerMeasurementResult:
    pan_error_deg: float
    tilt_error_deg: float
    raw_pan_error_deg: float
    raw_tilt_error_deg: float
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
    metadata: Dict[str, object] = field(default_factory=dict)


def _clamp(value: float, lower: float, upper: float) -> float:
    return max(float(lower), min(float(upper), float(value)))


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
) -> TrackerMeasurementResult:
    """
    Converts tracker pixel error into bounded angular error.

    Positive `raw_pixel_dx` means the target is to the right of image centre.
    Positive published pan means the mount should pan right to bring the reticle to the target.
    Positive `raw_pixel_dy` means the target is below image centre in image coordinates.
    Positive published tilt means the mount should tilt up, so the Y axis is inverted by default.
    """
    if frame_width <= 0 or frame_height <= 0:
        return TrackerMeasurementResult(0.0, 0.0, 0.0, 0.0, float(raw_pixel_dx), float(raw_pixel_dy), False, "invalid_frame_size")
    if hfov_deg <= 0.0 or vfov_deg <= 0.0:
        return TrackerMeasurementResult(0.0, 0.0, 0.0, 0.0, float(raw_pixel_dx), float(raw_pixel_dy), False, "invalid_fov")

    pixel_dx, pan_pixel_reason = _shape_axis_pixels(raw_pixel_dx, previous_pan_error_deg, config)
    pixel_dy, tilt_pixel_reason = _shape_axis_pixels(raw_pixel_dy, previous_tilt_error_deg, config)

    raw_pan_error_deg = _pixels_to_angle_deg(raw_pixel_dx, frame_width, hfov_deg)
    raw_tilt_error_deg = -_pixels_to_angle_deg(raw_pixel_dy, frame_height, vfov_deg)
    if bool(config.tracker_pan_invert):
        raw_pan_error_deg *= -1.0
    if bool(config.tracker_tilt_invert):
        raw_tilt_error_deg *= -1.0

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
