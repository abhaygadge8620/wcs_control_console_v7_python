"""
@file       tracker.py
@brief      Tracker-driven mount slewing logic and tracker-target shaping helpers.
@details    This module converts image-space tracker error into safe pan/tilt target
            corrections for the mount without issuing camera-side control. It stores
            hard-coded camera geometry, validates tracker metadata, and shapes noisy
            tracker data into bounded persistent mount targets before commands are sent.
@author
@date
@version
"""

from __future__ import annotations

from dataclasses import dataclass
import logging
import math
import time
from typing import Optional

from wcs_hmi.axis_calibration import wrap_m180_180


log = logging.getLogger("wcs_hmi.tracker")


CAMERA_DAY = "DAY"
CAMERA_LOW_LIGHT = "LOW_LIGHT"
CAMERA_THERMAL = "THERMAL"

TRACK_CAM_ID_TO_CAMERA = {
    1: CAMERA_THERMAL,
    2: CAMERA_LOW_LIGHT,
    3: CAMERA_DAY,
}

_INVALID_TRACKER_STATUSES = {
    "LOST",
    "INVALID",
    "STALE",
    "CAMERA_SWITCH",
    "CAMERA_CHANGED",
    "SWITCHING",
}

CAMERA_SPECS = {
    CAMERA_DAY: {
        "role": "day_camera",
        "sensor_type": 'CMOS 1/2.8" 2 MP',
        "resolution_px": (1920, 1080),
        "pixel_pitch_um": None,
        "optical_zoom_x": 20.0,
        "frame_rate_fps": 25.0,
        "focal_length_mm": (12.0, 240.0),
        "fov_wide_deg": (27.5, 15.4),
        "fov_narrow_deg": None,
        "sensitivity_lux_color": 0.0077,
        "sensitivity_lux_bw": 0.0008,
        "shutter_speed_s": ("1/25", "1/15000"),
        "notes": "Day camera.",
    },
    CAMERA_LOW_LIGHT: {
        "role": "low_light_camera",
        "sensor_type": '1/2.8" CMOS',
        "resolution_px": (1920, 1080),
        "pixel_pitch_um": None,
        "optical_zoom_x": 30.0,
        "frame_rate_fps": 25.0,
        "focal_length_mm": (4.3, 129.0),
        "fov_wide_deg": (39.0, 22.0),
        "fov_narrow_deg": (1.2, 0.7),
        "sensitivity_lux_color": 0.0077,
        "sensitivity_lux_bw": 0.0008,
        "shutter_speed_s": ("1/25", "1/15000"),
        "notes": "Low-light camera.",
    },
    CAMERA_THERMAL: {
        "role": "thermal_camera",
        "detector": "Cooled InSb",
        "sensor_type": "cooled_insb",
        "resolution_px": (1280, 1024),
        "pixel_pitch_um": (10.0, 10.0),
        "spectral_band_um": (3.6, 4.9),
        "netd_mk": 31.0,
        "optical_zoom_x": 12.0,
        "frame_rate_fps": (25.0, 50.0),
        "focal_length_mm": (33.0, 420.0),
        "f_number": 4.0,
        "fov_wide_deg": (20.0, 11.25),
        "fov_narrow_deg": (1.8, 1.0),
        "video_out": "Ethernet",
        "notes": "Thermal imager.",
    },
}


@dataclass
class TrackerCommand:
    """
    @class      TrackerCommand
    @brief      Command packet returned by the tracker controller.
    @details    The main window consumes this structure to decide whether to hold the
                mount, send new pan/tilt targets, or do nothing during this update
                cycle.
    """

    pan_target_deg: Optional[float] = None
    tilt_target_deg: Optional[float] = None
    enabled: bool = False
    track_valid: bool = False
    hold_position: bool = False
    reason: str = ""
    debug: Optional[dict] = None


@dataclass
class TrackingGeometry:
    """@class TrackingGeometry @brief Derived camera geometry used for image-to-angle conversion."""
    image_width_px: int
    image_height_px: int
    horizontal_fov_deg: float
    vertical_fov_deg: float
    deg_per_pixel_x: float
    deg_per_pixel_y: float


@dataclass
class TrackerTuning:
    """@class TrackerTuning @brief Runtime tuning values for tracker validity and command shaping."""
    update_period_ms: int = 80
    deadband_px: float = 6.0
    command_gain_pct: float = 35.0
    max_position_step_deg: float = 0.08
    tracker_target_lead_limit_deg: float = 1.2
    max_speed_pct: float = 20.0
    max_accel_pct: float = 15.0
    max_command_delta_deg: float = 0.03
    tracker_max_age_ms: int = 250
    tracker_pan_invert: bool = False
    tracker_tilt_invert: bool = False
    target_deadband_deg: float = 0.15
    target_hold_band_deg: float = 0.25
    lowpass_alpha: float = 0.20
    target_arrival_tol_deg: float = 1.0
    disable_arrival_tolerance: bool = False
    # Legacy IMM settings remain in config for compatibility but are not active in
    # the live tracker command loop.
    measurement_noise_px: float = 8.0
    q_stationary: float = 0.8
    q_velocity: float = 4.0
    q_acceleration: float = 12.0
    p_stay_stationary: float = 0.92
    p_stay_velocity: float = 0.90
    p_stay_acceleration: float = 0.80


@dataclass
class AxisTrackerState:
    """@class AxisTrackerState @brief Filtered single-axis estimate of position, velocity, and acceleration."""
    position_deg: float = 0.0
    velocity_deg_s: float = 0.0
    acceleration_deg_s2: float = 0.0


@dataclass
class TrackerMotionState:
    """
    @brief Persistent shaped tracker target state.
    @details Tracker measurements are noisy and must not be converted directly into
             absolute mount commands. The controller integrates a smoothed tracker
             target from the previous tracker target plus a bounded correction so the
             mount does not snap to every instantaneous image-space error sample.
    """

    pan_target_deg: Optional[float] = None
    tilt_target_deg: Optional[float] = None
    pan_error_filt_deg: float = 0.0
    tilt_error_filt_deg: float = 0.0
    last_pan_cmd_deg: Optional[float] = None
    last_tilt_cmd_deg: Optional[float] = None
    last_update_monotonic: float = 0.0
    tracking_active: bool = False
    last_track_cam_id: Optional[int] = None
    last_enable_mode: Optional[int] = None


def compute_deg_per_pixel(
    image_width_px: int,
    image_height_px: int,
    horizontal_fov_deg: float,
    vertical_fov_deg: float,
) -> tuple[float, float]:
    """
    @brief      Convert horizontal and vertical field of view into angular pixel scale.
    @param[in]  image_width_px int Image width in pixels.
    @param[in]  image_height_px int Image height in pixels.
    @param[in]  horizontal_fov_deg float Active horizontal field of view in degrees.
    @param[in]  vertical_fov_deg float Active vertical field of view in degrees.
    @return     tuple[float, float] Horizontal and vertical degrees-per-pixel.
    @throws     ValueError If dimensions or FOV values are non-positive.
    """
    if image_width_px <= 0 or image_height_px <= 0:
        raise ValueError("Image dimensions must be positive.")
    if horizontal_fov_deg <= 0.0 or vertical_fov_deg <= 0.0:
        raise ValueError("FOV must be positive.")
    return (float(horizontal_fov_deg) / float(image_width_px), float(vertical_fov_deg) / float(image_height_px))


def compute_pixel_error(
    target_x_px: float,
    target_y_px: float,
    image_width_px: int,
    image_height_px: int,
) -> tuple[float, float]:
    """@brief Compute target offset from image center in pixels."""
    return (
        float(target_x_px) - (float(image_width_px) / 2.0),
        float(target_y_px) - (float(image_height_px) / 2.0),
    )


def compute_angular_error_from_pixels(
    dx_px: float,
    dy_px: float,
    deg_per_pixel_x: float,
    deg_per_pixel_y: float,
) -> tuple[float, float]:
    """@brief Convert pixel-space error into angular error using the active camera geometry."""
    return (float(dx_px) * float(deg_per_pixel_x), float(dy_px) * float(deg_per_pixel_y))


def fov_from_sensor_and_focal_length(
    sensor_width_mm: float,
    sensor_height_mm: float,
    focal_length_mm: float,
) -> tuple[float, float]:
    """@brief Compute horizontal and vertical field of view from sensor size and focal length."""
    if sensor_width_mm <= 0.0 or sensor_height_mm <= 0.0 or focal_length_mm <= 0.0:
        raise ValueError("Sensor size and focal length must be positive.")
    hfov = math.degrees(2.0 * math.atan(float(sensor_width_mm) / (2.0 * float(focal_length_mm))))
    vfov = math.degrees(2.0 * math.atan(float(sensor_height_mm) / (2.0 * float(focal_length_mm))))
    return (hfov, vfov)


def sensor_size_from_pixel_pitch(
    image_width_px: int,
    image_height_px: int,
    pixel_pitch_x_um: float,
    pixel_pitch_y_um: float,
) -> tuple[float, float]:
    """@brief Convert sensor pixel pitch and image dimensions into physical sensor size."""
    return (
        (float(image_width_px) * float(pixel_pitch_x_um)) / 1000.0,
        (float(image_height_px) * float(pixel_pitch_y_um)) / 1000.0,
    )


def interpolate_focal_length(
    focal_min_mm: float,
    focal_max_mm: float,
    zoom_alpha: float,
) -> float:
    """@brief Interpolate focal length across a normalized zoom range."""
    alpha = max(0.0, min(1.0, float(zoom_alpha)))
    return float(focal_min_mm) + (alpha * (float(focal_max_mm) - float(focal_min_mm)))


def interpolate_fov_from_zoom(
    fov_wide_deg: tuple[float, float],
    fov_narrow_deg: tuple[float, float],
    zoom_alpha: float,
) -> tuple[float, float]:
    """@brief Interpolate FOV between known wide and narrow end points."""
    alpha = max(0.0, min(1.0, float(zoom_alpha)))
    hfov = float(fov_wide_deg[0]) + (alpha * (float(fov_narrow_deg[0]) - float(fov_wide_deg[0])))
    vfov = float(fov_wide_deg[1]) + (alpha * (float(fov_narrow_deg[1]) - float(fov_wide_deg[1])))
    return (hfov, vfov)


def build_tracking_geometry(
    image_width_px: int,
    image_height_px: int,
    horizontal_fov_deg: float,
    vertical_fov_deg: float,
) -> TrackingGeometry:
    """@brief Build a TrackingGeometry structure from image dimensions and active FOV."""
    deg_per_pixel_x, deg_per_pixel_y = compute_deg_per_pixel(
        image_width_px=image_width_px,
        image_height_px=image_height_px,
        horizontal_fov_deg=horizontal_fov_deg,
        vertical_fov_deg=vertical_fov_deg,
    )
    return TrackingGeometry(
        image_width_px=int(image_width_px),
        image_height_px=int(image_height_px),
        horizontal_fov_deg=float(horizontal_fov_deg),
        vertical_fov_deg=float(vertical_fov_deg),
        deg_per_pixel_x=float(deg_per_pixel_x),
        deg_per_pixel_y=float(deg_per_pixel_y),
    )


class _Kalman1D:
    """@brief Internal 1D Kalman-style model used by each IMM axis branch."""
    def __init__(self, model_kind: str, q_value: float) -> None:
        self.model_kind = str(model_kind)
        self.q_value = float(max(0.001, q_value))
        self.x = [0.0, 0.0, 0.0]
        self.P = [
            [100.0, 0.0, 0.0],
            [0.0, 100.0, 0.0],
            [0.0, 0.0, 100.0],
        ]

    def predict(self, dt: float) -> None:
        F = _model_transition(self.model_kind, dt)
        Q = _model_process_noise(self.model_kind, dt, self.q_value)
        self.x = _mat_vec(F, self.x)
        self.P = _mat_add(_mat_mul(_mat_mul(F, self.P), _mat_transpose(F)), Q)

    def update(self, measurement: float, r_value: float) -> float:
        H = [1.0, 0.0, 0.0]
        z_pred = _dot(H, self.x)
        residual = float(measurement) - float(z_pred)
        s = max(1e-6, float(_quad_form(H, self.P)) + float(r_value))
        k = [sum(self.P[i][j] * H[j] for j in range(3)) / s for i in range(3)]
        self.x = [self.x[i] + (k[i] * residual) for i in range(3)]
        kh = [[k[i] * H[j] for j in range(3)] for i in range(3)]
        I = _identity_3()
        self.P = _mat_mul(_mat_sub(I, kh), self.P)
        return _gaussian_likelihood(residual, s)

    def mixed_copy(self, x_mixed: list[float], p_mixed: list[list[float]]) -> "_Kalman1D":
        other = _Kalman1D(self.model_kind, self.q_value)
        other.x = [float(v) for v in x_mixed]
        other.P = [[float(c) for c in row] for row in p_mixed]
        return other

    def axis_state(self) -> AxisTrackerState:
        return AxisTrackerState(
            position_deg=float(self.x[0]),
            velocity_deg_s=float(self.x[1]),
            acceleration_deg_s2=float(self.x[2]),
        )


class _ImmAxisFilter:
    """@brief Internal IMM estimator for a single axis of tracker error."""
    def __init__(self, tuning: TrackerTuning) -> None:
        self._tuning = tuning
        self._models = [
            _Kalman1D("stationary", tuning.q_stationary),
            _Kalman1D("velocity", tuning.q_velocity),
            _Kalman1D("acceleration", tuning.q_acceleration),
        ]
        self._mu = [0.40, 0.45, 0.15]

    def update(self, measurement_deg: float, measurement_variance_deg2: float, dt: float) -> AxisTrackerState:
        pi = _transition_matrix(self._tuning)
        c_j = [0.0, 0.0, 0.0]
        mixed_models: list[_Kalman1D] = []

        for j in range(3):
            c_j[j] = sum(pi[i][j] * self._mu[i] for i in range(3))
            c = max(1e-9, c_j[j])
            mix_weights = [(pi[i][j] * self._mu[i]) / c for i in range(3)]
            x_mix = [0.0, 0.0, 0.0]
            for i in range(3):
                for k in range(3):
                    x_mix[k] += mix_weights[i] * self._models[i].x[k]
            p_mix = [[0.0, 0.0, 0.0] for _ in range(3)]
            for i in range(3):
                dx = [self._models[i].x[k] - x_mix[k] for k in range(3)]
                outer = [[dx[a] * dx[b] for b in range(3)] for a in range(3)]
                term = _mat_add(self._models[i].P, outer)
                p_mix = _mat_add(p_mix, _mat_scale(term, mix_weights[i]))
            mixed_models.append(self._models[j].mixed_copy(x_mix, p_mix))

        likelihoods = []
        r_value = max(1e-9, float(measurement_variance_deg2))
        for model in mixed_models:
            model.predict(dt)
            likelihoods.append(model.update(measurement_deg, r_value))

        mu_new = [likelihoods[j] * c_j[j] for j in range(3)]
        norm = max(1e-9, sum(mu_new))
        self._mu = [v / norm for v in mu_new]
        self._models = mixed_models

        x = [0.0, 0.0, 0.0]
        for j in range(3):
            for k in range(3):
                x[k] += self._mu[j] * self._models[j].x[k]
        return AxisTrackerState(position_deg=x[0], velocity_deg_s=x[1], acceleration_deg_s2=x[2])

    def reset(self) -> None:
        tuning = self._tuning
        self.__init__(tuning)


class TrackerController:
    """
    @class      TrackerController
    @brief      Convert tracker telemetry into safe mount slew targets.
    @details    This controller owns the tracker enable state, camera geometry
                lookup, tracker validity checks, and output shaping used by the main UI.
                It never commands the camera itself; it only generates mount target
                requests that remain inside configured position, speed, and
                acceleration limits.
    @warning    The caller must still run the platform safety gate before emitting
                motion commands to hardware.
    """
    TRACKER_TOGGLE_BUTTON_ID = 6

    def __init__(self, cfg: object | None = None) -> None:
        self._enabled = False
        self._was_actively_slewing = False
        self._last_update_ms = 0
        self._last_reason = "TRACKER DISABLED"
        self._last_debug: dict = {}
        self._tuning = TrackerTuning()
        self._motion = TrackerMotionState()
        if cfg is not None:
            self.apply_settings_from_config(cfg)
    @property
    def enabled(self) -> bool:
        return self._enabled

    @property
    def last_reason(self) -> str:
        return str(self._last_reason or "")

    @property
    def last_debug(self) -> dict:
        return dict(self._last_debug)

    def apply_settings_from_config(self, cfg: object) -> None:
        """@brief Reload tracker validity and command-shaping tuning from the shared app config."""
        tc = getattr(cfg, "tracker_control", None)
        if tc is None:
            return
        self._tuning = TrackerTuning(
            update_period_ms=int(getattr(tc, "update_period_ms", self._tuning.update_period_ms)),
            deadband_px=float(getattr(tc, "deadband_px", self._tuning.deadband_px)),
            command_gain_pct=float(getattr(tc, "command_gain_pct", self._tuning.command_gain_pct)),
            max_position_step_deg=float(getattr(tc, "max_position_step_deg", self._tuning.max_position_step_deg)),
            tracker_target_lead_limit_deg=float(
                getattr(tc, "tracker_target_lead_limit_deg", self._tuning.tracker_target_lead_limit_deg)
            ),
            max_speed_pct=float(getattr(tc, "max_speed_pct", self._tuning.max_speed_pct)),
            max_accel_pct=float(getattr(tc, "max_accel_pct", self._tuning.max_accel_pct)),
            max_command_delta_deg=float(getattr(tc, "max_command_delta_deg", self._tuning.max_command_delta_deg)),
            tracker_max_age_ms=int(getattr(tc, "tracker_max_age_ms", self._tuning.tracker_max_age_ms)),
            target_deadband_deg=float(getattr(tc, "target_deadband_deg", self._tuning.target_deadband_deg)),
            target_hold_band_deg=float(getattr(tc, "target_hold_band_deg", self._tuning.target_hold_band_deg)),
            lowpass_alpha=float(getattr(tc, "lowpass_alpha", self._tuning.lowpass_alpha)),
            target_arrival_tol_deg=float(getattr(tc, "target_arrival_tol_deg", self._tuning.target_arrival_tol_deg)),
            disable_arrival_tolerance=bool(
                getattr(tc, "disable_arrival_tolerance", self._tuning.disable_arrival_tolerance)
            ),
            tracker_pan_invert=bool(getattr(tc, "tracker_pan_invert", self._tuning.tracker_pan_invert)),
            tracker_tilt_invert=bool(getattr(tc, "tracker_tilt_invert", self._tuning.tracker_tilt_invert)),
            measurement_noise_px=float(getattr(tc, "measurement_noise_px", self._tuning.measurement_noise_px)),
            q_stationary=float(getattr(tc, "q_stationary", self._tuning.q_stationary)),
            q_velocity=float(getattr(tc, "q_velocity", self._tuning.q_velocity)),
            q_acceleration=float(getattr(tc, "q_acceleration", self._tuning.q_acceleration)),
            p_stay_stationary=float(getattr(tc, "p_stay_stationary", self._tuning.p_stay_stationary)),
            p_stay_velocity=float(getattr(tc, "p_stay_velocity", self._tuning.p_stay_velocity)),
            p_stay_acceleration=float(getattr(tc, "p_stay_acceleration", self._tuning.p_stay_acceleration)),
        )
        log.info(
            "Tracker tuning loaded: update_period_ms=%s command_gain_pct=%.3f max_position_step_deg=%.3f "
            "tracker_target_lead_limit_deg=%.3f lowpass_alpha=%.3f target_deadband_deg=%.3f "
            "target_hold_band_deg=%.3f max_command_delta_deg=%.3f",
            self._tuning.update_period_ms,
            self._tuning.command_gain_pct,
            self._tuning.max_position_step_deg,
            self._tuning.tracker_target_lead_limit_deg,
            self._tuning.lowpass_alpha,
            self._tuning.target_deadband_deg,
            self._tuning.target_hold_band_deg,
            self._tuning.max_command_delta_deg,
        )
        self.reset_motion_state("SETTINGS CHANGED")

    def set_toggle_button_state(self, pressed: bool) -> None:
        """@brief Toggle tracker-driven slewing when the configured joystick button is pressed."""
        pressed = bool(pressed)
        if not pressed:
            return
        self._enabled = not self._enabled
        self._last_reason = "TRACKER SLEW ENABLED" if self._enabled else "TRACKER SLEW DISABLED"
        if not self._enabled:
            self.reset_motion_state("TRACKER SLEW DISABLED")

    def reset_motion_state(self, reason: str = "") -> None:
        self._motion = TrackerMotionState()
        self._last_update_ms = 0
        self._was_actively_slewing = False
        if reason:
            self._last_reason = str(reason)

    def note_command_sent(self, pan_cmd_deg: Optional[float], tilt_cmd_deg: Optional[float]) -> None:
        if pan_cmd_deg is not None:
            self._motion.last_pan_cmd_deg = float(pan_cmd_deg)
            self._motion.pan_target_deg = float(pan_cmd_deg)
        if tilt_cmd_deg is not None:
            self._motion.last_tilt_cmd_deg = float(tilt_cmd_deg)
            self._motion.tilt_target_deg = float(tilt_cmd_deg)

    def max_command_delta_deg(self) -> float:
        return max(0.0, float(self._tuning.max_command_delta_deg))

    def get_camera_spec(self, camera_name: str) -> dict:
        """@brief Return the hard-coded camera specification for the requested camera key."""
        key = str(camera_name or "").upper().strip()
        if key not in CAMERA_SPECS:
            raise KeyError(f"Unknown camera: {camera_name}")
        return CAMERA_SPECS[key]

    def resolve_camera_name(self, tracker_state: object) -> str:
        """@brief Map tracker telemetry camera identifiers onto the local camera constants."""
        cam_id = _safe_int(getattr(tracker_state, "track_cam_id", None))
        if cam_id is None:
            cam_id = _safe_int(getattr(tracker_state, "tracker_camera_id", None))
        if cam_id in TRACK_CAM_ID_TO_CAMERA:
            return TRACK_CAM_ID_TO_CAMERA[cam_id]
        return CAMERA_DAY

    def get_tracking_geometry(self, tracker_state: object) -> TrackingGeometry:
        """
        @brief      Build the active camera geometry from tracker telemetry.
        @details    The controller prefers the live horizontal FOV reported by
                    telemetry. When that is unavailable it falls back to the hard-
                    coded wide-angle camera specification and derives vertical FOV
                    from the known aspect ratio of the camera's wide FOV.
        """
        camera_name = self.resolve_camera_name(tracker_state)
        spec = self.get_camera_spec(camera_name)
        width_px, height_px = spec["resolution_px"]
        telemetry_hfov = _safe_float(getattr(tracker_state, "tracker_hfov_deg", None))
        if camera_name == CAMERA_DAY:
            telemetry_hfov = telemetry_hfov or _safe_float(getattr(tracker_state, "day_fov_deg", None))
        elif camera_name == CAMERA_LOW_LIGHT:
            telemetry_hfov = telemetry_hfov or _safe_float(getattr(tracker_state, "low_light_fov_deg", None))
        elif camera_name == CAMERA_THERMAL:
            telemetry_hfov = telemetry_hfov or _safe_float(getattr(tracker_state, "thermal_fov_deg", None))
        if telemetry_hfov is None or telemetry_hfov <= 0.0:
            telemetry_hfov = float(spec["fov_wide_deg"][0])
        telemetry_vfov = _safe_float(getattr(tracker_state, "tracker_vfov_deg", None))
        if telemetry_vfov is None or telemetry_vfov <= 0.0:
            hv_ratio = float(spec["fov_wide_deg"][1]) / max(1e-6, float(spec["fov_wide_deg"][0]))
            telemetry_vfov = telemetry_hfov * hv_ratio
        return build_tracking_geometry(
            image_width_px=int(width_px),
            image_height_px=int(height_px),
            horizontal_fov_deg=float(telemetry_hfov),
            vertical_fov_deg=float(telemetry_vfov),
        )

    def compute_pointing_error_deg(self, tracker_state: object) -> tuple[float, float]:
        """@brief Convert tracker pan/tilt image error into filtered angular error inputs."""
        geometry = self.get_tracking_geometry(tracker_state)
        pan_err_px = _safe_float(getattr(tracker_state, "tracker_pan_err", None)) or 0.0
        tilt_err_px = _safe_float(getattr(tracker_state, "tracker_tilt_err", None)) or 0.0
        deadband_px = max(0.0, float(self._tuning.deadband_px))
        if abs(pan_err_px) <= deadband_px:
            pan_err_px = 0.0
        if abs(tilt_err_px) <= deadband_px:
            tilt_err_px = 0.0
        return compute_angular_error_from_pixels(
            dx_px=float(pan_err_px),
            dy_px=float(tilt_err_px),
            deg_per_pixel_x=float(geometry.deg_per_pixel_x),
            deg_per_pixel_y=float(geometry.deg_per_pixel_y),
        )

    def update(
        self,
        *,
        now_ms: int,
        tracker_state: object,
        pan_actual_deg: Optional[float],
        tilt_actual_deg: Optional[float],
        pan_drive_cfg: object,
        tilt_drive_cfg: object,
    ) -> TrackerCommand:
        """
        @brief      Produce the next tracker-driven slew command, if any.
        @details    The update path validates tracker availability, enforces the
                    tracker update rate, seeds the tracker target from live
                    drive feedback when tracking starts, and then advances that
                    persistent target with a shaped tracker integrator. Tracker
                    angular error is processed through deadband, hold-band
                    hysteresis, low-pass filtering, gain scaling, and max-step
                    limiting before being applied to the previous tracker
                    target. The resulting target is clipped to the configured
                    drive travel range. If tracking is disabled or lost after
                    active slewing, the returned command instructs the caller
                    to hold the last known position.
        @return     TrackerCommand Structured command describing whether new motion
                    targets should be sent or the mount should hold position.
        """
        debug = self._build_debug_snapshot(
            now_ms=now_ms,
            dt=0.0,
            pan_actual_deg=pan_actual_deg,
            tilt_actual_deg=tilt_actual_deg,
            pan_raw_error_deg=None,
            tilt_raw_error_deg=None,
            reason="",
        )
        debug["tracker_valid"] = getattr(tracker_state, "tracker_valid", None)
        debug["tracker_status"] = self._normalized_tracker_status(getattr(tracker_state, "tracker_status", None))
        debug["tracker_age_ms"] = _safe_int(getattr(tracker_state, "tracker_age_ms", None))
        if not self._enabled:
            return self._inactive_command("TRACKER SLEW DISABLED", debug=debug)
        if not self._has_valid_track(tracker_state):
            return self._inactive_command("TRACK LOST", disable_tracker=True, debug=debug)
        if pan_actual_deg is None or tilt_actual_deg is None:
            return self._paused_command("TRACKER FEEDBACK INVALID", debug=debug)

        track_cam_id = _safe_int(getattr(tracker_state, "track_cam_id", None))
        if track_cam_id is None:
            track_cam_id = _safe_int(getattr(tracker_state, "tracker_camera_id", None))
        enable_mode = _safe_int(getattr(tracker_state, "tracker_enable_mode", None))
        if (
            self._motion.tracking_active
            and (
                self._motion.last_track_cam_id != track_cam_id
                or self._motion.last_enable_mode != enable_mode
            )
        ):
            self.reset_motion_state("TRACKER SOURCE CHANGED")
        self._motion.last_track_cam_id = track_cam_id
        self._motion.last_enable_mode = enable_mode

        now_monotonic = time.monotonic()
        nominal_dt = max(0.02, float(self._tuning.update_period_ms) / 1000.0)
        dt = nominal_dt if self._motion.last_update_monotonic <= 0.0 else max(
            0.0, now_monotonic - float(self._motion.last_update_monotonic)
        )
        dt = min(max(dt, nominal_dt * 0.25), nominal_dt * 2.0)
        elapsed_update_ms = None if not self._last_update_ms else max(0, int(now_ms) - int(self._last_update_ms))
        debug.update(
            {
                "tracker_nominal_dt_ms": int(round(nominal_dt * 1000.0)),
                "tracker_elapsed_update_ms": elapsed_update_ms,
                "tracker_required_update_ms": int(self._tuning.update_period_ms),
            }
        )

        if self._last_update_ms and (int(now_ms) - int(self._last_update_ms)) < int(self._tuning.update_period_ms):
            debug.update(
                {
                    "dt": dt,
                    "reason_if_not_sent": "TRACKER WAIT",
                    "tracker_wait_shortfall_ms": int(self._tuning.update_period_ms) - int(elapsed_update_ms or 0),
                }
            )
            self._last_debug = dict(debug)
            return TrackerCommand(enabled=True, track_valid=True, hold_position=False, reason="TRACKER WAIT", debug=debug)

        pan_error_deg, tilt_error_deg = self._read_tracker_offsets_deg(tracker_state)
        debug["pan_raw_error_deg"] = pan_error_deg
        debug["tilt_raw_error_deg"] = tilt_error_deg
        if pan_error_deg is None or tilt_error_deg is None:
            return self._inactive_command("TRACKER ANGLES INVALID", disable_tracker=True, debug=debug)

        if self._motion.pan_target_deg is None:
            self._motion.pan_target_deg = float(pan_actual_deg)
        if self._motion.tilt_target_deg is None:
            self._motion.tilt_target_deg = float(tilt_actual_deg)

        pan_target_deg, pan_error_filt_deg, pan_shape_debug = self._shape_tracker_axis(
            measured_error_deg=float(pan_error_deg),
            filtered_error_deg=float(self._motion.pan_error_filt_deg),
            actual_deg=float(pan_actual_deg),
            current_target_deg=float(self._motion.pan_target_deg),
            dt=dt,
            axis_name="PAN",
            axis_drive_cfg=pan_drive_cfg,
        )
        tilt_target_deg, tilt_error_filt_deg, tilt_shape_debug = self._shape_tracker_axis(
            measured_error_deg=float(tilt_error_deg),
            filtered_error_deg=float(self._motion.tilt_error_filt_deg),
            actual_deg=float(tilt_actual_deg),
            current_target_deg=float(self._motion.tilt_target_deg),
            dt=dt,
            axis_name="TILT",
            axis_drive_cfg=tilt_drive_cfg,
        )

        self._motion.pan_error_filt_deg = float(pan_error_filt_deg)
        self._motion.tilt_error_filt_deg = float(tilt_error_filt_deg)
        self._motion.last_update_monotonic = now_monotonic
        self._motion.tracking_active = True
        self._last_update_ms = int(now_ms)
        self._was_actively_slewing = True
        self._last_reason = "TRACKING"

        debug.update(
            {
                "dt": dt,
                "pan_filtered_error_deg": pan_error_filt_deg,
                "tilt_filtered_error_deg": tilt_error_filt_deg,
                "pan_target_deg": pan_target_deg,
                "tilt_target_deg": tilt_target_deg,
                "pan_last_cmd_deg": self._motion.last_pan_cmd_deg,
                "tilt_last_cmd_deg": self._motion.last_tilt_cmd_deg,
                "pan_tracker_deadband_hold": bool(pan_shape_debug.get("deadband_hold")),
                "tilt_tracker_deadband_hold": bool(tilt_shape_debug.get("deadband_hold")),
                "pan_tracker_zero_cross_reset": bool(pan_shape_debug.get("zero_cross_reset")),
                "tilt_tracker_zero_cross_reset": bool(tilt_shape_debug.get("zero_cross_reset")),
                "pan_tracker_lead_damped": bool(pan_shape_debug.get("lead_damped")),
                "tilt_tracker_lead_damped": bool(tilt_shape_debug.get("lead_damped")),
                "pan_tracker_lead_deg": pan_shape_debug.get("lead_deg"),
                "tilt_tracker_lead_deg": tilt_shape_debug.get("lead_deg"),
                "pan_tracker_lead_ratio": pan_shape_debug.get("lead_ratio"),
                "tilt_tracker_lead_ratio": tilt_shape_debug.get("lead_ratio"),
                "pan_tracker_correction_increases_lead": bool(
                    pan_shape_debug.get("correction_increases_lead")
                ),
                "tilt_tracker_correction_increases_lead": bool(
                    tilt_shape_debug.get("correction_increases_lead")
                ),
                "tracker_wait_shortfall_ms": 0,
                "reason_if_not_sent": "",
            }
        )
        self._last_debug = dict(debug)
        return TrackerCommand(
            pan_target_deg=float(pan_target_deg),
            tilt_target_deg=float(tilt_target_deg),
            enabled=True,
            track_valid=True,
            hold_position=False,
            reason="TRACKING",
            debug=debug,
        )

    def allowed_speed_pct(self) -> float:
        """@brief Return the tracker-imposed speed cap as a bounded percentage."""
        return max(1.0, min(100.0, float(self._tuning.max_speed_pct)))

    def allowed_accel_pct(self) -> float:
        """@brief Return the tracker-imposed acceleration cap as a bounded percentage."""
        return max(1.0, min(100.0, float(self._tuning.max_accel_pct)))

    def _inactive_command(self, reason: str, *, disable_tracker: bool = False, debug: Optional[dict] = None) -> TrackerCommand:
        """@brief Build an inactive command and request a hold if tracking just stopped."""
        reason_text = str(reason or "").upper().strip()
        should_hold = bool(self._was_actively_slewing)
        if disable_tracker:
            self._enabled = False
        self.reset_motion_state(reason_text or reason)
        self._last_reason = reason
        if debug is None:
            debug = self._build_debug_snapshot(now_ms=0, dt=0.0, pan_actual_deg=None, tilt_actual_deg=None, pan_raw_error_deg=None, tilt_raw_error_deg=None, reason=reason)
        debug["reason_if_not_sent"] = reason
        self._last_debug = dict(debug)
        return TrackerCommand(enabled=self._enabled, track_valid=False, hold_position=should_hold, reason=reason, debug=debug)

    def _paused_command(self, reason: str, *, debug: Optional[dict] = None) -> TrackerCommand:
        should_hold = bool(self._was_actively_slewing)
        self.reset_motion_state(reason)
        if debug is None:
            debug = self._build_debug_snapshot(now_ms=0, dt=0.0, pan_actual_deg=None, tilt_actual_deg=None, pan_raw_error_deg=None, tilt_raw_error_deg=None, reason=reason)
        debug["reason_if_not_sent"] = reason
        self._last_debug = dict(debug)
        return TrackerCommand(enabled=self._enabled, track_valid=False, hold_position=should_hold, reason=reason, debug=debug)

    def _has_valid_track(self, tracker_state: object) -> bool:
        """@brief Decide whether the current tracker telemetry contains a usable live track."""
        if not self._enabled:
            return False
        if bool(getattr(tracker_state, "stale", True)):
            return False
        if getattr(tracker_state, "tracker_valid", None) is False:
            return False
        status = self._normalized_tracker_status(getattr(tracker_state, "tracker_status", None))
        if status in _INVALID_TRACKER_STATUSES:
            return False
        tracker_age_ms = _safe_int(getattr(tracker_state, "tracker_age_ms", None))
        if tracker_age_ms is not None and tracker_age_ms > max(0, int(self._tuning.tracker_max_age_ms)):
            return False
        bb_w = _safe_int(getattr(tracker_state, "tracker_bb_w", None)) or 0
        bb_h = _safe_int(getattr(tracker_state, "tracker_bb_h", None)) or 0
        if bb_w <= 0 or bb_h <= 0:
            return False
        enable_mode = _safe_int(getattr(tracker_state, "tracker_enable_mode", None)) or 0
        if enable_mode == 0:
            return False
        pan_error_deg, tilt_error_deg = self._read_tracker_offsets_deg(tracker_state)
        if pan_error_deg is None or tilt_error_deg is None:
            return False
        return math.isfinite(float(pan_error_deg)) and math.isfinite(float(tilt_error_deg))

    def _normalized_tracker_status(self, value: object) -> str:
        raw = str(value or "").strip().upper()
        return raw.replace("-", "_").replace(" ", "_")

    def _read_tracker_offsets_deg(self, tracker_state: object) -> tuple[Optional[float], Optional[float]]:
        pan_error_deg = _safe_float(getattr(tracker_state, "tracker_pan_offset_deg", None))
        tilt_error_deg = _safe_float(getattr(tracker_state, "tracker_tilt_offset_deg", None))
        if pan_error_deg is None:
            pan_error_deg = _safe_float(getattr(tracker_state, "pan_deg", None))
        if tilt_error_deg is None:
            tilt_error_deg = _safe_float(getattr(tracker_state, "tilt_deg", None))
        if pan_error_deg is not None and bool(self._tuning.tracker_pan_invert):
            pan_error_deg = -float(pan_error_deg)
        if tilt_error_deg is not None and bool(self._tuning.tracker_tilt_invert):
            tilt_error_deg = -float(tilt_error_deg)
        return pan_error_deg, tilt_error_deg

    def _shape_tracker_axis(
        self,
        *,
        measured_error_deg: float,
        filtered_error_deg: float,
        actual_deg: float,
        current_target_deg: float,
        dt: float,
        axis_name: str,
        axis_drive_cfg: object,
    ) -> tuple[float, float, dict]:
        """
        Return a persistent shaped tracker target for one axis.

        Tracker measurements are noisy. The mount target must remain bounded
        relative to the current live feedback so absolute-position commands do
        not run away from the drive when a tracker offset persists across
        multiple update cycles.
        """
        axis_name = str(axis_name or "").upper().strip()
        measured = float(measured_error_deg)
        filtered = float(filtered_error_deg)
        try:
            actual = float(actual_deg)
        except Exception:
            actual = float("nan")
        try:
            current_target = float(current_target_deg)
        except Exception:
            current_target = float("nan")
        deadband = max(0.0, float(self._tuning.target_deadband_deg))
        hold_band = max(deadband, float(self._tuning.target_hold_band_deg))
        alpha = _clamp(float(self._tuning.lowpass_alpha), 0.01, 1.0)
        nominal_dt = max(0.02, float(self._tuning.update_period_ms) / 1000.0)
        dt_scale = _clamp(float(dt) / nominal_dt, 0.25, 2.0)
        step_limit = max(0.0, float(self._tuning.max_position_step_deg) * dt_scale)
        max_lead_deg = float(self._tuning.tracker_target_lead_limit_deg)
        shape_debug = {
            "deadband_hold": False,
            "zero_cross_reset": False,
            "lead_damped": False,
            "lead_deg": None,
            "lead_ratio": 0.0,
            "correction_increases_lead": False,
        }

        if not math.isfinite(actual):
            safe_target = current_target if math.isfinite(current_target) else 0.0
            safe_filtered = filtered if math.isfinite(filtered) else 0.0
            return float(safe_target), float(safe_filtered), shape_debug
        if not math.isfinite(current_target):
            current_target = actual
        if not math.isfinite(filtered):
            filtered = 0.0

        if abs(measured) <= deadband:
            shape_debug.update(
                {
                    "deadband_hold": True,
                    "lead_deg": float(current_target) - float(actual),
                }
            )
            filtered = 0.0
            correction = 0.0
            target = actual
            if axis_name == "PAN":
                target = wrap_m180_180(target)
            target = _clamp(
                float(target),
                float(getattr(axis_drive_cfg, "min_deg", target)),
                float(getattr(axis_drive_cfg, "max_deg", target)),
            )
            log.debug(
                "Tracker shape axis=%s measured_error_deg=%.6f effective_error_deg=0.000000 "
                "filtered_error_deg=0.000000 correction_deg=0.000000 actual_deg=%.6f "
                "current_target_deg=%.6f lead_deg=%.6f lead_ratio=0.000000 "
                "correction_increases_lead=%s final_target_deg=%.6f",
                axis_name,
                measured,
                actual,
                current_target,
                current_target - actual,
                False,
                target,
            )
            return float(target), float(filtered), shape_debug

        zero_cross_reset = abs(measured) <= hold_band and filtered != 0.0 and (measured * filtered) < 0.0
        if zero_cross_reset:
            shape_debug["zero_cross_reset"] = True
            effective_error = 0.0
            filtered = 0.0
        else:
            effective_error = measured

        filtered = filtered + (alpha * (effective_error - filtered))
        if abs(effective_error) <= deadband and abs(filtered) < deadband:
            filtered = 0.0

        correction = float(filtered) * max(0.0, float(self._tuning.command_gain_pct)) / 100.0
        correction = _clamp(correction, -step_limit, step_limit)
        lead = float(current_target) - float(actual)
        lead_ratio = 0.0
        correction_increases_lead = False
        shape_debug["lead_deg"] = lead
        if max_lead_deg > 0.0:
            lead_ratio = _clamp(abs(lead) / max_lead_deg, 0.0, 1.0)
            correction_increases_lead = (lead * correction) > 0.0
            shape_debug["lead_ratio"] = lead_ratio
            shape_debug["correction_increases_lead"] = correction_increases_lead
            if correction_increases_lead:
                shape_debug["lead_damped"] = lead_ratio > 0.0
                correction *= (1.0 - lead_ratio)

        target = float(current_target) + float(correction)
        if max_lead_deg > 0.0:
            target = _clamp(
                float(target),
                float(actual) - max_lead_deg,
                float(actual) + max_lead_deg,
            )

        if axis_name == "PAN":
            target = wrap_m180_180(target)
        target = _clamp(
            float(target),
            float(getattr(axis_drive_cfg, "min_deg", target)),
            float(getattr(axis_drive_cfg, "max_deg", target)),
        )
        log.debug(
            "Tracker shape axis=%s measured_error_deg=%.6f effective_error_deg=%.6f "
            "filtered_error_deg=%.6f correction_deg=%.6f actual_deg=%.6f "
            "current_target_deg=%.6f lead_deg=%.6f lead_ratio=%.6f "
            "correction_increases_lead=%s final_target_deg=%.6f",
            axis_name,
            measured,
            effective_error,
            filtered,
            correction,
            actual,
            current_target,
            lead,
            lead_ratio,
            correction_increases_lead,
            target,
        )
        return float(target), float(filtered), shape_debug

    def _build_debug_snapshot(
        self,
        *,
        now_ms: int,
        dt: float,
        pan_actual_deg: Optional[float],
        tilt_actual_deg: Optional[float],
        pan_raw_error_deg: Optional[float],
        tilt_raw_error_deg: Optional[float],
        reason: str,
    ) -> dict:
        return {
            "timestamp_ms": int(now_ms),
            "dt": float(dt),
            "tracker_valid": None,
            "tracker_status": "",
            "tracker_age_ms": None,
            "pan_actual_deg": pan_actual_deg,
            "tilt_actual_deg": tilt_actual_deg,
            "pan_raw_error_deg": pan_raw_error_deg,
            "tilt_raw_error_deg": tilt_raw_error_deg,
            "pan_filtered_error_deg": float(self._motion.pan_error_filt_deg),
            "tilt_filtered_error_deg": float(self._motion.tilt_error_filt_deg),
            "pan_target_deg": self._motion.pan_target_deg,
            "tilt_target_deg": self._motion.tilt_target_deg,
            "pan_last_cmd_deg": self._motion.last_pan_cmd_deg,
            "tilt_last_cmd_deg": self._motion.last_tilt_cmd_deg,
            "command_sent": False,
            "reason_if_not_sent": str(reason or ""),
        }


def _transition_matrix(tuning: TrackerTuning) -> list[list[float]]:
    p_stat = _clamp(float(tuning.p_stay_stationary), 0.01, 0.999)
    p_vel = _clamp(float(tuning.p_stay_velocity), 0.01, 0.999)
    p_acc = _clamp(float(tuning.p_stay_acceleration), 0.01, 0.999)
    return [
        [p_stat, 1.0 - p_stat, 0.0],
        [0.5 * (1.0 - p_vel), p_vel, 0.5 * (1.0 - p_vel)],
        [0.0, 1.0 - p_acc, p_acc],
    ]


def _model_transition(model_kind: str, dt: float) -> list[list[float]]:
    if model_kind == "stationary":
        return [
            [1.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
            [0.0, 0.0, 0.0],
        ]
    if model_kind == "velocity":
        return [
            [1.0, dt, 0.0],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 0.0],
        ]
    return [
        [1.0, dt, 0.5 * dt * dt],
        [0.0, 1.0, dt],
        [0.0, 0.0, 1.0],
    ]


def _model_process_noise(model_kind: str, dt: float, q_value: float) -> list[list[float]]:
    q = max(1e-6, float(q_value))
    if model_kind == "stationary":
        return [
            [q, 0.0, 0.0],
            [0.0, q * 0.1, 0.0],
            [0.0, 0.0, q * 0.01],
        ]
    if model_kind == "velocity":
        return [
            [q * dt * dt, 0.0, 0.0],
            [0.0, q, 0.0],
            [0.0, 0.0, q * 0.05],
        ]
    return [
        [q * dt * dt * dt * dt, 0.0, 0.0],
        [0.0, q * dt * dt, 0.0],
        [0.0, 0.0, q],
    ]


def _identity_3() -> list[list[float]]:
    return [
        [1.0, 0.0, 0.0],
        [0.0, 1.0, 0.0],
        [0.0, 0.0, 1.0],
    ]


def _mat_add(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
    return [[a[i][j] + b[i][j] for j in range(3)] for i in range(3)]


def _mat_sub(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
    return [[a[i][j] - b[i][j] for j in range(3)] for i in range(3)]


def _mat_scale(a: list[list[float]], s: float) -> list[list[float]]:
    return [[a[i][j] * float(s) for j in range(3)] for i in range(3)]


def _mat_mul(a: list[list[float]], b: list[list[float]]) -> list[list[float]]:
    out = [[0.0, 0.0, 0.0] for _ in range(3)]
    for i in range(3):
        for j in range(3):
            out[i][j] = sum(a[i][k] * b[k][j] for k in range(3))
    return out


def _mat_transpose(a: list[list[float]]) -> list[list[float]]:
    return [[a[j][i] for j in range(3)] for i in range(3)]


def _mat_vec(a: list[list[float]], x: list[float]) -> list[float]:
    return [sum(a[i][k] * x[k] for k in range(3)) for i in range(3)]


def _dot(a: list[float], x: list[float]) -> float:
    return sum(a[i] * x[i] for i in range(3))


def _quad_form(h: list[float], p: list[list[float]]) -> float:
    return sum(h[i] * sum(p[i][j] * h[j] for j in range(3)) for i in range(3))


def _gaussian_likelihood(residual: float, variance: float) -> float:
    variance = max(1e-9, float(variance))
    return math.exp(-0.5 * ((float(residual) * float(residual)) / variance)) / math.sqrt(2.0 * math.pi * variance)


def _safe_float(value: object) -> Optional[float]:
    try:
        if value is None:
            return None
        return float(value)
    except Exception:
        return None


def _safe_int(value: object) -> Optional[int]:
    try:
        if value is None:
            return None
        return int(value)
    except Exception:
        return None


def _clamp(value: float, lower: float, upper: float) -> float:
    return max(float(lower), min(float(upper), float(value)))
