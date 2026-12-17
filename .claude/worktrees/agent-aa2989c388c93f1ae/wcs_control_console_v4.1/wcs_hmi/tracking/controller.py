from __future__ import annotations

from dataclasses import dataclass
from typing import Optional

from wcs_hmi.axis_calibration import wrap_m180_180
from wcs_hmi.tracking.diagnostics import TrackingDiagnosticsLogger
from wcs_hmi.tracking.estimator import TargetLOSEstimator
from wcs_hmi.tracking.latency import LatencyPredictor
from wcs_hmi.tracking.outer_loop import VisualServoOuterLoop
from wcs_hmi.tracking.trajectory import SmoothTrajectoryGenerator
from wcs_hmi.tracking.types import (
    AxisControlOutput,
    AxisTrajectoryState,
    MountAxisFeedback,
    TargetLOSState,
    TrackingAxisDiagnostics,
    TrackingInputSample,
)


def _clamp(value: float, low: float, high: float) -> float:
    return max(float(low), min(float(high), float(value)))


@dataclass
class TrackingAxisResult:
    trajectory: AxisTrajectoryState
    control: AxisControlOutput
    estimated: TargetLOSState
    predicted_angle_deg: float
    los_measured_deg: float
    following_error_deg: float
    stale_tracker_input: bool
    stale_mount_feedback: bool
    target_loss_state: str
    target_valid: bool
    tracker_confidence: Optional[float]
    diverging: bool = False


@dataclass
class TrackingUpdateResult:
    pan: TrackingAxisResult
    tilt: TrackingAxisResult
    track_valid: bool
    hold_only: bool
    reason: str
    tracker_error_exceeded: bool = False


@dataclass
class _AxisDivergenceState:
    last_camera_error_deg: Optional[float] = None
    consecutive_worsening: int = 0
    baseline_camera_error_deg: Optional[float] = None
    baseline_mount_angle_deg: Optional[float] = None


class TrackingController:
    """Automatic tracking path from angular error input to smooth cyclic drive commands."""

    def __init__(self, cfg: object) -> None:
        self._cfg = cfg
        self._estimator = TargetLOSEstimator(cfg)
        self._predictor = LatencyPredictor(cfg)
        self._outer_loop = VisualServoOuterLoop(cfg)
        self._trajectory = SmoothTrajectoryGenerator(cfg)
        self._diag = TrackingDiagnosticsLogger()
        self._last_update_sec: Optional[float] = None
        self._last_good_tracker_sec: Optional[float] = None
        self._divergence = {
            "PAN": _AxisDivergenceState(),
            "TILT": _AxisDivergenceState(),
        }
        self._center_hold_active = {"PAN": False, "TILT": False}

    def reset(self) -> None:
        self._estimator.reset()
        self._outer_loop.reset()
        self._trajectory.reset()
        self._last_update_sec = None
        self._last_good_tracker_sec = None
        self._divergence = {
            "PAN": _AxisDivergenceState(),
            "TILT": _AxisDivergenceState(),
        }
        self._center_hold_active = {"PAN": False, "TILT": False}

    def update(
        self,
        *,
        now_sec: float,
        sample: TrackingInputSample,
        pan_mount: MountAxisFeedback,
        tilt_mount: MountAxisFeedback,
    ) -> TrackingUpdateResult:
        dt_sec = max(float(self._cfg.tracking_estimator.min_dt_sec), float(now_sec) - float(self._last_update_sec or now_sec))
        self._last_update_sec = float(now_sec)

        stale_tracker = self._is_stale_tracker(sample, now_sec)
        stale_mount_pan = bool(pan_mount.stale) or self._is_stale_feedback(pan_mount, now_sec)
        stale_mount_tilt = bool(tilt_mount.stale) or self._is_stale_feedback(tilt_mount, now_sec)
        tracker_confidence = self._normalized_confidence(sample.tracker_confidence)
        low_confidence = tracker_confidence < float(self._cfg.tracking_loss.confidence_min)
        usable_error_limit_deg = max(0.0, float(getattr(self._cfg.tracking_input, "max_usable_camera_error_deg", 0.0)))
        tracker_error_exceeded = usable_error_limit_deg > 0.0 and (
            abs(float(sample.pan_camera_error_deg)) > usable_error_limit_deg
            or abs(float(sample.tilt_camera_error_deg)) > usable_error_limit_deg
        )

        tracker_good = bool(sample.target_valid) and (not stale_tracker) and (not low_confidence) and (not tracker_error_exceeded)
        if tracker_good:
            self._last_good_tracker_sec = float(sample.timestamp_sec)
        hold_age_sec = None if self._last_good_tracker_sec is None else float(now_sec) - float(self._last_good_tracker_sec)
        tracker_hold = (hold_age_sec is not None) and (hold_age_sec <= float(self._cfg.tracking_loss.prediction_hold_time_sec))

        pan_result = self._update_axis(
            axis="PAN",
            now_sec=float(now_sec),
            dt_sec=dt_sec,
            camera_error_deg=float(sample.pan_camera_error_deg),
            sample=sample,
            mount=pan_mount,
            stale_tracker=stale_tracker,
            stale_mount=stale_mount_pan,
            tracker_good=tracker_good,
            tracker_hold=tracker_hold,
            tracker_confidence=tracker_confidence,
        )
        tilt_result = self._update_axis(
            axis="TILT",
            now_sec=float(now_sec),
            dt_sec=dt_sec,
            camera_error_deg=float(sample.tilt_camera_error_deg),
            sample=sample,
            mount=tilt_mount,
            stale_tracker=stale_tracker,
            stale_mount=stale_mount_tilt,
            tracker_good=tracker_good,
            tracker_hold=tracker_hold,
            tracker_confidence=tracker_confidence,
        )

        diverging = bool(pan_result.diverging or tilt_result.diverging)
        track_valid = tracker_good and (not stale_mount_pan) and (not stale_mount_tilt)
        hold_only = (not track_valid) and tracker_hold
        if tracker_error_exceeded:
            reason = "TRACK ERROR TOO LARGE"
        elif stale_mount_pan or stale_mount_tilt:
            reason = "FEEDBACK STALE"
        elif diverging:
            reason = "TRACKING DIVERGING"
        elif track_valid:
            reason = "TRACKING"
        elif tracker_hold:
            reason = "TRACK HOLD"
        else:
            reason = "TRACK LOST"
        return TrackingUpdateResult(
            pan=pan_result,
            tilt=tilt_result,
            track_valid=track_valid,
            hold_only=hold_only,
            reason=reason,
            tracker_error_exceeded=bool(tracker_error_exceeded),
        )

    def _update_axis(
        self,
        *,
        axis: str,
        now_sec: float,
        dt_sec: float,
        camera_error_deg: float,
        sample: TrackingInputSample,
        mount: MountAxisFeedback,
        stale_tracker: bool,
        stale_mount: bool,
        tracker_good: bool,
        tracker_hold: bool,
        tracker_confidence: float,
    ) -> TrackingAxisResult:
        # Camera angular error is only relative LOS error. The estimator must use
        # mount feedback plus camera error to reconstruct inertial target LOS.
        los_measured_deg = float(mount.angle_deg) + float(camera_error_deg)
        loss_cfg = self._cfg.tracking_loss
        if tracker_good:
            estimated = self._estimator.update_axis(
                axis,
                measurement_deg=los_measured_deg,
                timestamp_sec=float(sample.timestamp_sec),
                confidence=tracker_confidence,
                allow_measurement=True,
                measured_rate_deg_s=float(mount.rate_deg_s),
            )
            target_loss_state = "TRACKING"
            gain_scale = 1.0
        elif tracker_hold and not stale_mount:
            estimated = self._estimator.predict_axis(
                axis,
                timestamp_sec=float(now_sec),
                confidence=tracker_confidence,
                decay_tau_sec=float(loss_cfg.lost_rate_decay_time_sec),
            )
            target_loss_state = "PREDICT_HOLD"
            gain_scale = 0.5
        else:
            estimated = self._estimator.predict_axis(
                axis,
                timestamp_sec=float(now_sec),
                confidence=0.0,
                decay_tau_sec=float(loss_cfg.lost_rate_decay_time_sec),
            )
            target_loss_state = "LOST"
            gain_scale = 0.0

        lead_scale = self._lead_scale(
            camera_error_deg=float(camera_error_deg),
            estimated=estimated,
            tracker_good=tracker_good,
        )
        predicted = self._predictor.predict(estimated, lead_scale=lead_scale)
        # Feed-forward is only predicted LOS rate. There is no speed-profile
        # switching in the outer loop.
        friction_bias = self._friction_bias(
            axis,
            target_loss_state,
            tracker_confidence,
            stale_mount,
            mount,
            predicted.angle_deg,
            predicted.rate_deg_s,
        )
        allow_integral = tracker_good and (not stale_mount)
        feedforward_scale = self._feedforward_scale(
            axis=axis,
            camera_error_deg=float(camera_error_deg),
            estimated=estimated,
            tracker_good=tracker_good,
        )
        control = self._outer_loop.update_axis(
            axis,
            predicted=predicted,
            mount=mount,
            dt_sec=float(dt_sec),
            allow_integral=allow_integral,
            gain_scale=gain_scale,
            friction_bias_deg_s=friction_bias,
            feedforward_scale=feedforward_scale,
        )
        control = self._apply_center_hold(
            axis=axis,
            camera_error_deg=float(camera_error_deg),
            mount=mount,
            estimated=estimated,
            control=control,
            tracker_good=tracker_good,
        )
        diverging = self._is_axis_diverging(
            axis=axis,
            camera_error_deg=float(camera_error_deg),
            mount=mount,
            tracker_good=tracker_good,
            stale_mount=stale_mount,
            control=control,
        )
        trajectory = self._trajectory.update_axis(
            axis,
            mount=mount,
            control=control,
            timestamp_sec=float(now_sec),
            hold_only=(target_loss_state != "TRACKING"),
        )
        if diverging:
            target_loss_state = "DIVERGING"
        following_error = float(trajectory.command_position_deg) - float(mount.angle_deg)
        if axis == "PAN":
            following_error = wrap_m180_180(following_error)
        self._diag.log_axis(
            TrackingAxisDiagnostics(
                axis=axis,
                timestamp_sec=float(now_sec),
                camera_error_deg=float(camera_error_deg),
                raw_pan_error_deg=self._safe_optional_float(sample.raw.get("pan_camera_error_raw_deg")),
                raw_tilt_error_deg=self._safe_optional_float(sample.raw.get("tilt_camera_error_raw_deg")),
                pan_error_sign=self._safe_signed(sample.raw.get("pan_error_sign"), 1.0),
                tilt_error_sign=self._safe_signed(sample.raw.get("tilt_error_sign"), 1.0),
                signed_pan_error_deg=float(sample.pan_camera_error_deg),
                signed_tilt_error_deg=float(sample.tilt_camera_error_deg),
                pixel_error_x=self._safe_optional_float(sample.pixel_error_x),
                pixel_error_y=self._safe_optional_float(sample.pixel_error_y),
                tracker_state=sample.tracker_state,
                tracker_confidence_missing=sample.tracker_confidence is None,
                actual_mount_angle_deg=float(mount.angle_deg),
                actual_mount_rate_deg_s=float(mount.rate_deg_s),
                los_measured_deg=float(los_measured_deg),
                los_estimated_deg=float(estimated.angle_deg),
                los_rate_estimated_deg_s=float(estimated.rate_deg_s),
                los_accel_estimated_deg_s2=float(estimated.accel_deg_s2),
                lead_time_sec=float(predicted.lead_time_sec),
                los_predicted_deg=float(predicted.angle_deg),
                predicted_error_deg=float(control.predicted_error_deg),
                commanded_rate_deg_s=float(control.commanded_rate_deg_s),
                commanded_accel_deg_s2=float(control.commanded_accel_deg_s2),
                command_position_deg=float(trajectory.command_position_deg),
                command_velocity_deg_s=float(trajectory.command_velocity_deg_s),
                command_accel_deg_s2=float(trajectory.command_accel_deg_s2),
                following_error_deg=float(following_error),
                tracker_confidence=sample.tracker_confidence,
                target_valid=bool(sample.target_valid),
                saturation_flags="SAT" if control.saturated else "NONE",
                target_loss_state=target_loss_state,
                stale_tracker_input=bool(stale_tracker),
                stale_mount_feedback=bool(stale_mount),
            )
        )
        return TrackingAxisResult(
            trajectory=trajectory,
            control=control,
            estimated=estimated,
            predicted_angle_deg=float(predicted.angle_deg),
            los_measured_deg=float(los_measured_deg),
            following_error_deg=float(following_error),
            stale_tracker_input=bool(stale_tracker),
            stale_mount_feedback=bool(stale_mount),
            target_loss_state=target_loss_state,
            target_valid=bool(sample.target_valid),
            tracker_confidence=sample.tracker_confidence,
            diverging=bool(diverging),
        )

    def _friction_bias(
        self,
        axis: str,
        target_loss_state: str,
        tracker_confidence: float,
        stale_mount: bool,
        mount: MountAxisFeedback,
        predicted_angle_deg: float,
        predicted_rate_deg_s: float,
    ) -> float:
        friction = self._cfg.tracking_friction
        if not bool(friction.enable_friction_compensation):
            return 0.0
        if target_loss_state != "TRACKING" or stale_mount:
            return 0.0
        if tracker_confidence < float(self._cfg.tracking_loss.confidence_min):
            return 0.0
        threshold = float(friction.friction_enable_threshold_deg_s)
        hysteresis = float(friction.friction_hysteresis_deg_s)
        ramp_start = max(0.0, threshold - hysteresis)
        rate = abs(float(predicted_rate_deg_s))
        if rate < ramp_start:
            return 0.0
        bias = float(friction.pan_friction_rate_bias_deg_s if axis == "PAN" else friction.tilt_friction_rate_bias_deg_s)
        if abs(bias) <= 1e-6:
            return 0.0
        direction_source = float(predicted_rate_deg_s)
        if abs(direction_source) < 1e-3:
            direction_source = self._angle_delta(axis, float(predicted_angle_deg), float(mount.angle_deg))
        if abs(direction_source) < 1e-3:
            return 0.0
        if threshold <= ramp_start:
            scale = 1.0
        else:
            scale = _clamp((rate - ramp_start) / (threshold - ramp_start), 0.0, 1.0)
        return scale * (bias if direction_source > 0.0 else -bias)

    def _apply_center_hold(
        self,
        *,
        axis: str,
        camera_error_deg: float,
        mount: MountAxisFeedback,
        estimated: TargetLOSState,
        control: AxisControlOutput,
        tracker_good: bool,
    ) -> AxisControlOutput:
        axis_name = "PAN" if str(axis).upper() == "PAN" else "TILT"
        if not tracker_good:
            self._center_hold_active[axis_name] = False
            return control
        tracker_cfg = self._cfg.tracker_control
        engage_deadband = float(
            tracker_cfg.deadband_pan_deg if axis_name == "PAN" else tracker_cfg.deadband_tilt_deg
        )
        release_deadband = float(
            tracker_cfg.release_deadband_pan_deg if axis_name == "PAN" else tracker_cfg.release_deadband_tilt_deg
        )
        error_mag = abs(float(camera_error_deg))
        predicted_error_mag = abs(float(control.predicted_error_deg))
        mount_rate_mag = abs(float(mount.rate_deg_s))
        estimated_rate_mag = abs(float(estimated.rate_deg_s))

        active = bool(self._center_hold_active[axis_name])
        if active:
            keep_holding = (
                error_mag <= release_deadband
                and predicted_error_mag <= (2.0 * release_deadband)
                and mount_rate_mag <= 0.35
                and estimated_rate_mag <= 1.25
            )
            if not keep_holding:
                self._center_hold_active[axis_name] = False
                return control
        else:
            should_hold = (
                error_mag <= engage_deadband
                and predicted_error_mag <= max(release_deadband, 2.0 * engage_deadband)
                and mount_rate_mag <= 0.35
                and estimated_rate_mag <= 1.25
            )
            if not should_hold:
                return control
            self._center_hold_active[axis_name] = True

        return AxisControlOutput(
            commanded_rate_deg_s=0.0,
            commanded_accel_deg_s2=0.0,
            predicted_error_deg=0.0,
            rate_error_deg_s=0.0,
            integral_deg=0.0,
            saturated=False,
            friction_bias_applied=0.0,
            reanchor_to_mount=True,
        )

    def _lead_scale(self, *, camera_error_deg: float, estimated: TargetLOSState, tracker_good: bool) -> float:
        latency = self._cfg.tracking_latency
        if not tracker_good:
            return 1.0
        full_error_deg = max(0.1, float(getattr(latency, "full_lead_error_deg", 1.5)))
        min_scale = _clamp(float(getattr(latency, "min_lead_scale", 0.45)), 0.0, 1.0)
        closing_scale = _clamp(float(getattr(latency, "closing_lead_scale", 0.65)), min_scale, 1.0)
        error_mag = abs(float(camera_error_deg))
        scale = _clamp(error_mag / full_error_deg, min_scale, 1.0)
        # When the target is already moving back toward center, excessive lead
        # creates a future-biased rubber-band effect. Compress the lead window
        # near center so the mount settles instead of pulling ahead and back.
        closing_on_target = float(camera_error_deg) * float(estimated.rate_deg_s) < 0.0
        if closing_on_target and error_mag < (2.0 * full_error_deg):
            scale = max(min_scale, scale * closing_scale)
        return scale

    def _feedforward_scale(
        self,
        *,
        axis: str,
        camera_error_deg: float,
        estimated: TargetLOSState,
        tracker_good: bool,
    ) -> float:
        if not tracker_good:
            return 1.0
        outer = self._cfg.tracking_outer_loop
        latency = self._cfg.tracking_latency
        axis_name = "PAN" if str(axis).upper() == "PAN" else "TILT"
        base_scale = float(outer.ff_rate_scale_pan if axis_name == "PAN" else outer.ff_rate_scale_tilt)
        full_error_deg = max(0.1, float(getattr(latency, "full_lead_error_deg", 1.5)))
        error_mag = abs(float(camera_error_deg))
        scale = _clamp(base_scale, 0.2, 1.0)
        closing_on_target = float(camera_error_deg) * float(estimated.rate_deg_s) < 0.0
        reversal_hint = float(estimated.rate_deg_s) * float(estimated.accel_deg_s2) < 0.0
        if closing_on_target and error_mag < (2.0 * full_error_deg):
            scale *= _clamp(float(getattr(outer, "closing_ff_rate_scale", 0.7)), 0.2, 1.0)
        if reversal_hint and error_mag < (3.0 * full_error_deg):
            scale *= _clamp(float(getattr(outer, "reversal_ff_rate_scale", 0.6)), 0.2, 1.0)
        return _clamp(scale, 0.15, 1.0)

    def _normalized_confidence(self, value: Optional[float]) -> float:
        if value is None:
            return 1.0
        return _clamp(float(value), 0.0, 1.0)

    def _safe_optional_float(self, value: object) -> Optional[float]:
        try:
            if value is None:
                return None
            return float(value)
        except Exception:
            return None

    def _safe_signed(self, value: object, default: float) -> float:
        try:
            return float(value)
        except Exception:
            return float(default)

    def _is_axis_diverging(
        self,
        *,
        axis: str,
        camera_error_deg: float,
        mount: MountAxisFeedback,
        tracker_good: bool,
        stale_mount: bool,
        control: AxisControlOutput,
    ) -> bool:
        state = self._divergence["PAN" if str(axis).upper() == "PAN" else "TILT"]
        if (not tracker_good) or stale_mount:
            state.last_camera_error_deg = float(camera_error_deg)
            state.consecutive_worsening = 0
            return False

        loss_cfg = self._cfg.tracking_loss
        error_threshold = max(0.0, float(loss_cfg.divergence_error_deg))
        growth_threshold = max(0.0, float(loss_cfg.divergence_growth_deg))
        cycle_threshold = max(1, int(loss_cfg.divergence_cycles))
        if error_threshold <= 0.0:
            state.last_camera_error_deg = float(camera_error_deg)
            state.consecutive_worsening = 0
            return False
        rate_limit = float(
            self._cfg.tracking_trajectory.max_pan_rate_deg_s
            if str(axis).upper() == "PAN"
            else self._cfg.tracking_trajectory.max_tilt_rate_deg_s
        )
        axis_name = "PAN" if str(axis).upper() == "PAN" else "TILT"
        previous_error = state.last_camera_error_deg
        same_side = previous_error is not None and (float(previous_error) * float(camera_error_deg) > 0.0)
        worsening = same_side and (abs(float(camera_error_deg)) > (abs(float(previous_error)) + growth_threshold))
        mount_fighting_command = float(mount.rate_deg_s) * float(control.commanded_rate_deg_s) < 0.0
        pushing_hard = abs(float(control.commanded_rate_deg_s)) >= (0.80 * max(1.0, abs(rate_limit)))
        command_pushing_with_error = float(control.commanded_rate_deg_s) * float(camera_error_deg) > 0.0

        if (
            state.baseline_camera_error_deg is None
            or state.baseline_mount_angle_deg is None
            or (float(state.baseline_camera_error_deg) * float(camera_error_deg) <= 0.0)
            or (abs(float(camera_error_deg)) < error_threshold)
        ):
            state.baseline_camera_error_deg = float(camera_error_deg)
            state.baseline_mount_angle_deg = float(mount.angle_deg)

        mount_progress_deg = self._angle_delta(axis_name, float(mount.angle_deg), float(state.baseline_mount_angle_deg))
        moved_in_error_direction = mount_progress_deg * float(camera_error_deg) > 0.0
        progress_threshold = max(2.0, float(self._cfg.tracking_trajectory.max_following_error_deg) * 2.0)
        error_growing_from_baseline = abs(float(camera_error_deg)) >= (
            abs(float(state.baseline_camera_error_deg)) + growth_threshold
        )
        mount_rate_threshold = max(0.25, abs(rate_limit) * 0.05)
        mount_motion_meaningful = abs(float(mount.rate_deg_s)) >= mount_rate_threshold
        runaway_after_progress = (
            abs(float(camera_error_deg)) >= error_threshold
            and moved_in_error_direction
            and abs(mount_progress_deg) >= progress_threshold
            and error_growing_from_baseline
            and command_pushing_with_error
            and mount_motion_meaningful
        )
        fighting_motion_runaway = (
            abs(float(camera_error_deg)) >= error_threshold
            and worsening
            and pushing_hard
            and mount_motion_meaningful
            and mount_fighting_command
        )

        if fighting_motion_runaway or runaway_after_progress:
            state.consecutive_worsening += 1
        else:
            state.consecutive_worsening = 0
            if (not error_growing_from_baseline) or (not moved_in_error_direction):
                state.baseline_camera_error_deg = float(camera_error_deg)
                state.baseline_mount_angle_deg = float(mount.angle_deg)

        state.last_camera_error_deg = float(camera_error_deg)
        return state.consecutive_worsening >= cycle_threshold

    def _angle_delta(self, axis: str, current_deg: float, reference_deg: float) -> float:
        delta = float(current_deg) - float(reference_deg)
        if str(axis).upper() == "PAN":
            return wrap_m180_180(delta)
        return delta

    def _is_stale_tracker(self, sample: TrackingInputSample, now_sec: float) -> bool:
        return (float(now_sec) - float(sample.timestamp_sec)) > float(self._cfg.tracking_input.stale_tracker_timeout_sec)

    def _is_stale_feedback(self, mount: MountAxisFeedback, now_sec: float) -> bool:
        return (float(now_sec) - float(mount.timestamp_sec)) > float(self._cfg.tracking_input.stale_feedback_timeout_sec)
