from __future__ import annotations

from dataclasses import dataclass
import logging
from typing import Optional

from wcs_hmi.axis_calibration import wrap_m180_180
from wcs_hmi.tracking.diagnostics import TrackingDiagnosticsLogger
from wcs_hmi.tracking.estimator import TargetLOSEstimator
from wcs_hmi.tracking.latency import LatencyPredictor
from wcs_hmi.tracking.outer_loop import VisualServoOuterLoop
from wcs_hmi.tracking.profiles import AxisTrajectoryLimits, ScheduledTrackingState, TrackingMode
from wcs_hmi.tracking.production_check import build_tracking_startup_messages
from wcs_hmi.tracking.scheduler import TrackingScheduler
from wcs_hmi.tracking.trajectory import SmoothTrajectoryGenerator
from wcs_hmi.tracking.types import (
    AxisControlOutput,
    AxisScheduledRuntime,
    AxisTrajectoryState,
    MountAxisFeedback,
    TargetLOSState,
    TrackingAxisDiagnostics,
    TrackingInputSample,
    TrackingSchedulerDiagnostics,
)

log = logging.getLogger("wcs_hmi.tracking")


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
    scheduled: Optional[AxisScheduledRuntime] = None


@dataclass
class TrackingUpdateResult:
    pan: TrackingAxisResult
    tilt: TrackingAxisResult
    track_valid: bool
    hold_only: bool
    reason: str
    tracker_error_exceeded: bool = False
    mode: TrackingMode = TrackingMode.LEGACY_SINGLE_PROFILE
    profile_name: str = "legacy_single_profile"
    scheduler_reason: str = ""
    vector_error_deg: float = 0.0
    vector_rate_deg_s: float = 0.0
    vector_accel_deg_s2: float = 0.0
    pan_vector_scale: float = 0.0
    tilt_vector_scale: float = 0.0
    pan_participates: bool = False
    tilt_participates: bool = False
    center_hold_allowed: bool = False
    synchronized_dispatch: bool = False
    high_speed_enabled: bool = False
    requires_synchronised_dispatch: bool = False
    safety_limited_reason: str = ""
    scheduler: Optional[TrackingSchedulerDiagnostics] = None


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
        self._scheduler = TrackingScheduler(cfg)
        self._diag = TrackingDiagnosticsLogger()
        self._last_update_sec: Optional[float] = None
        self._last_good_tracker_sec: Optional[float] = None
        self._divergence = {
            "PAN": _AxisDivergenceState(),
            "TILT": _AxisDivergenceState(),
        }
        self._center_hold_active = {"PAN": False, "TILT": False}
        self._center_hold_candidate_since = {"PAN": None, "TILT": None}
        self._center_hold_release_since = {"PAN": None, "TILT": None}
        self._center_hold_last_reason = {"PAN": "", "TILT": ""}
        self._center_hold_last_dwell_state = {"PAN": "", "TILT": ""}
        self._log_scheduler_startup_warnings()

    def reset(self) -> None:
        self._estimator.reset()
        self._outer_loop.reset()
        self._trajectory.reset()
        self._scheduler.reset()
        self._last_update_sec = None
        self._last_good_tracker_sec = None
        self._divergence = {"PAN": _AxisDivergenceState(), "TILT": _AxisDivergenceState()}
        self._center_hold_active = {"PAN": False, "TILT": False}
        self._center_hold_candidate_since = {"PAN": None, "TILT": None}
        self._center_hold_release_since = {"PAN": None, "TILT": None}
        self._center_hold_last_reason = {"PAN": "", "TILT": ""}
        self._center_hold_last_dwell_state = {"PAN": "", "TILT": ""}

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

        pan_estimated, pan_loss_state, pan_gain_scale, pan_los_measured = self._estimate_axis(
            axis="PAN",
            now_sec=float(now_sec),
            sample=sample,
            mount=pan_mount,
            stale_mount=stale_mount_pan,
            tracker_good=tracker_good,
            tracker_hold=tracker_hold,
            tracker_confidence=tracker_confidence,
        )
        tilt_estimated, tilt_loss_state, tilt_gain_scale, tilt_los_measured = self._estimate_axis(
            axis="TILT",
            now_sec=float(now_sec),
            sample=sample,
            mount=tilt_mount,
            stale_mount=stale_mount_tilt,
            tracker_good=tracker_good,
            tracker_hold=tracker_hold,
            tracker_confidence=tracker_confidence,
        )

        tracking_valid = tracker_good and (not stale_mount_pan) and (not stale_mount_tilt)
        manual_override = bool(sample.raw.get("manual_override")) if isinstance(sample.raw, dict) else False
        scheduler_state = self._scheduler.update(
            now_sec=float(now_sec),
            sample=sample,
            pan_state=pan_estimated,
            tilt_state=tilt_estimated,
            pan_mount=pan_mount,
            tilt_mount=tilt_mount,
            tracking_valid=tracking_valid,
            tracker_hold=tracker_hold,
            diverging=False,
            manual_override=manual_override,
        )

        pan_result = self._update_axis(
            axis="PAN",
            now_sec=float(now_sec),
            dt_sec=dt_sec,
            sample=sample,
            camera_error_deg=float(sample.pan_camera_error_deg),
            mount=pan_mount,
            stale_tracker=stale_tracker,
            stale_mount=stale_mount_pan,
            tracker_good=tracker_good,
            tracker_confidence=tracker_confidence,
            estimated=pan_estimated,
            los_measured_deg=pan_los_measured,
            target_loss_state=pan_loss_state,
            gain_scale=pan_gain_scale,
            scheduled=scheduler_state,
        )
        tilt_result = self._update_axis(
            axis="TILT",
            now_sec=float(now_sec),
            dt_sec=dt_sec,
            sample=sample,
            camera_error_deg=float(sample.tilt_camera_error_deg),
            mount=tilt_mount,
            stale_tracker=stale_tracker,
            stale_mount=stale_mount_tilt,
            tracker_good=tracker_good,
            tracker_confidence=tracker_confidence,
            estimated=tilt_estimated,
            los_measured_deg=tilt_los_measured,
            target_loss_state=tilt_loss_state,
            gain_scale=tilt_gain_scale,
            scheduled=scheduler_state,
        )

        diverging = bool(pan_result.diverging or tilt_result.diverging)
        if diverging and scheduler_state.mode not in {TrackingMode.DIVERGING, TrackingMode.LOST, TrackingMode.MANUAL_OVERRIDE}:
            scheduler_state = self._scheduler.update(
                now_sec=float(now_sec),
                sample=sample,
                pan_state=pan_estimated,
                tilt_state=tilt_estimated,
                pan_mount=pan_mount,
                tilt_mount=tilt_mount,
                tracking_valid=tracking_valid,
                tracker_hold=tracker_hold,
                diverging=True,
                manual_override=manual_override,
            )
        track_valid = tracking_valid and not diverging and scheduler_state.mode not in {
            TrackingMode.MANUAL_OVERRIDE,
            TrackingMode.DIVERGING,
            TrackingMode.LOST,
        }
        hold_only = (not track_valid) and (tracker_hold or scheduler_state.mode in {TrackingMode.PREDICT_HOLD, TrackingMode.LOST})
        safety_limited_reason = scheduler_state.reason if scheduler_state.mode == TrackingMode.SAFE_LIMITED_TRACK else ""
        if tracker_error_exceeded:
            reason = "TRACK ERROR TOO LARGE"
        elif stale_mount_pan or stale_mount_tilt:
            reason = "FEEDBACK STALE"
        elif diverging or scheduler_state.mode == TrackingMode.DIVERGING:
            reason = "TRACKING DIVERGING"
        elif scheduler_state.mode == TrackingMode.MANUAL_OVERRIDE:
            reason = "MANUAL OVERRIDE"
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
            mode=scheduler_state.mode,
            profile_name=scheduler_state.active_profile_name,
            scheduler_reason=scheduler_state.reason,
            vector_error_deg=float(scheduler_state.vector_error_deg),
            vector_rate_deg_s=float(scheduler_state.vector_rate_deg_s),
            vector_accel_deg_s2=float(scheduler_state.vector_accel_deg_s2),
            pan_vector_scale=float(scheduler_state.pan_vector_scale),
            tilt_vector_scale=float(scheduler_state.tilt_vector_scale),
            pan_participates=bool(scheduler_state.pan_participates),
            tilt_participates=bool(scheduler_state.tilt_participates),
            center_hold_allowed=bool(scheduler_state.center_hold_allowed),
            synchronized_dispatch=bool(scheduler_state.synchronized_dispatch),
            high_speed_enabled=bool(scheduler_state.high_speed_enabled),
            requires_synchronised_dispatch=bool(scheduler_state.synchronized_dispatch),
            safety_limited_reason=safety_limited_reason,
            scheduler=TrackingSchedulerDiagnostics(
                scheduler_state=scheduler_state,
                safety_limited_reason=safety_limited_reason,
                center_hold_reason=str(self._center_hold_last_reason.get("PAN") or self._center_hold_last_reason.get("TILT") or ""),
                center_hold_dwell_state=str(
                    self._center_hold_last_dwell_state.get("PAN") or self._center_hold_last_dwell_state.get("TILT") or ""
                ),
            ),
        )

    def _estimate_axis(
        self,
        *,
        axis: str,
        now_sec: float,
        sample: TrackingInputSample,
        mount: MountAxisFeedback,
        stale_mount: bool,
        tracker_good: bool,
        tracker_hold: bool,
        tracker_confidence: float,
    ) -> tuple[TargetLOSState, str, float, float]:
        camera_error_deg = float(sample.pan_camera_error_deg if axis == "PAN" else sample.tilt_camera_error_deg)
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
            return estimated, "TRACKING", 1.0, los_measured_deg
        if tracker_hold and not stale_mount:
            estimated = self._estimator.predict_axis(
                axis,
                timestamp_sec=float(now_sec),
                confidence=tracker_confidence,
                decay_tau_sec=float(loss_cfg.lost_rate_decay_time_sec),
            )
            return estimated, "PREDICT_HOLD", 0.5, los_measured_deg
        estimated = self._estimator.predict_axis(
            axis,
            timestamp_sec=float(now_sec),
            confidence=0.0,
            decay_tau_sec=float(loss_cfg.lost_rate_decay_time_sec),
        )
        return estimated, "LOST", 0.0, los_measured_deg

    def _update_axis(
        self,
        *,
        axis: str,
        now_sec: float,
        dt_sec: float,
        sample: TrackingInputSample,
        camera_error_deg: float,
        mount: MountAxisFeedback,
        stale_tracker: bool,
        stale_mount: bool,
        tracker_good: bool,
        tracker_confidence: float,
        estimated: TargetLOSState,
        los_measured_deg: float,
        target_loss_state: str,
        gain_scale: float,
        scheduled: ScheduledTrackingState,
    ) -> TrackingAxisResult:
        lead_scale = self._lead_scale(camera_error_deg=float(camera_error_deg), estimated=estimated, tracker_good=tracker_good, scheduled=scheduled)
        predicted = self._predictor.predict(estimated, lead_scale=lead_scale)
        friction_bias = self._friction_bias(axis, target_loss_state, tracker_confidence, stale_mount, mount, predicted.angle_deg, predicted.rate_deg_s)
        allow_integral = tracker_good and (not stale_mount)
        scheduled_gains = scheduled.pan_gains if axis == "PAN" else scheduled.tilt_gains
        scheduled_limits = scheduled.pan_trajectory_limits if axis == "PAN" else scheduled.tilt_trajectory_limits
        scheduled_limits = self._vector_scaled_limits(axis=axis, camera_error_deg=camera_error_deg, limits=scheduled_limits, scheduled=scheduled)
        feedforward_scale = self._feedforward_scale(
            axis=axis,
            camera_error_deg=float(camera_error_deg),
            estimated=estimated,
            tracker_good=tracker_good,
            scheduled=scheduled,
        )
        control = self._outer_loop.update_axis(
            axis,
            predicted=predicted,
            mount=mount,
            dt_sec=float(dt_sec),
            allow_integral=allow_integral,
            gains=scheduled_gains,
            friction_bias_deg_s=friction_bias,
            feedforward_scale=float(feedforward_scale) * float(gain_scale if scheduled.scheduler_enabled else 1.0),
        )
        control = self._apply_center_hold(
            axis=axis,
            now_sec=float(now_sec),
            camera_error_deg=float(camera_error_deg),
            mount=mount,
            estimated=estimated,
            control=control,
            tracker_good=tracker_good,
            center_hold_allowed=bool(scheduled.center_hold_allowed),
        )
        diverging = self._is_axis_diverging(
            axis=axis,
            camera_error_deg=float(camera_error_deg),
            mount=mount,
            tracker_good=tracker_good,
            stale_mount=stale_mount,
            control=control,
            rate_limit=scheduled_limits.max_rate_deg_s,
            following_error_limit=scheduled_limits.max_following_error_deg,
        )
        hold_mode = scheduled.mode in {
            TrackingMode.PREDICT_HOLD,
            TrackingMode.LOST,
            TrackingMode.DIVERGING,
            TrackingMode.MANUAL_OVERRIDE,
            TrackingMode.STATIC_HOLD,
        }
        trajectory = self._trajectory.update_axis(
            axis,
            mount=mount,
            control=control,
            timestamp_sec=float(now_sec),
            hold_only=hold_mode,
            limits=scheduled_limits,
        )
        if diverging:
            target_loss_state = "DIVERGING"
        following_error = float(trajectory.command_position_deg) - float(mount.angle_deg)
        if axis == "PAN":
            following_error = wrap_m180_180(following_error)
        center_hold_active = bool(self._center_hold_active["PAN" if axis == "PAN" else "TILT"])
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
                scheduler_enabled=bool(scheduled.scheduler_enabled),
                tracking_mode=scheduled.mode.value,
                active_profile_name=scheduled.active_profile_name,
                target_profile_name=scheduled.target_profile_name,
                scheduler_reason=scheduled.reason,
                vector_error_deg=float(scheduled.vector_error_deg),
                vector_rate_deg_s=float(scheduled.vector_rate_deg_s),
                vector_accel_deg_s2=float(scheduled.vector_accel_deg_s2),
                pan_vector_scale=float(scheduled.pan_vector_scale),
                tilt_vector_scale=float(scheduled.tilt_vector_scale),
                scheduled_kp_pan=float(scheduled.pan_gains.kp),
                scheduled_kd_pan=float(scheduled.pan_gains.kd),
                scheduled_ki_pan=float(scheduled.pan_gains.ki),
                scheduled_kp_tilt=float(scheduled.tilt_gains.kp),
                scheduled_kd_tilt=float(scheduled.tilt_gains.kd),
                scheduled_ki_tilt=float(scheduled.tilt_gains.ki),
                scheduled_ff_pan=float(scheduled.ff_rate_scale_pan),
                scheduled_ff_tilt=float(scheduled.ff_rate_scale_tilt),
                scheduled_max_pan_rate_deg_s=float(scheduled.pan_trajectory_limits.max_rate_deg_s),
                scheduled_max_pan_accel_deg_s2=float(scheduled.pan_trajectory_limits.max_accel_deg_s2),
                scheduled_max_pan_jerk_deg_s3=float(scheduled.pan_trajectory_limits.max_jerk_deg_s3),
                scheduled_max_tilt_rate_deg_s=float(scheduled.tilt_trajectory_limits.max_rate_deg_s),
                scheduled_max_tilt_accel_deg_s2=float(scheduled.tilt_trajectory_limits.max_accel_deg_s2),
                scheduled_max_tilt_jerk_deg_s3=float(scheduled.tilt_trajectory_limits.max_jerk_deg_s3),
                center_hold_allowed=bool(scheduled.center_hold_allowed),
                center_hold_active=bool(center_hold_active),
                synchronized_dispatch=bool(scheduled.synchronized_dispatch),
                high_speed_enabled=bool(scheduled.high_speed_enabled),
                safety_limited_reason=scheduled.reason if scheduled.mode == TrackingMode.SAFE_LIMITED_TRACK else "",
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
            scheduled=AxisScheduledRuntime(
                gains_kp=float(scheduled_gains.kp),
                gains_kd=float(scheduled_gains.kd),
                gains_ki=float(scheduled_gains.ki),
                ff_rate_scale=float(feedforward_scale),
                max_rate_deg_s=float(scheduled_limits.max_rate_deg_s),
                max_accel_deg_s2=float(scheduled_limits.max_accel_deg_s2),
                max_jerk_deg_s3=float(scheduled_limits.max_jerk_deg_s3),
            ),
        )

    def _vector_scaled_limits(
        self,
        *,
        axis: str,
        camera_error_deg: float,
        limits: AxisTrajectoryLimits,
        scheduled: ScheduledTrackingState,
    ) -> AxisTrajectoryLimits:
        if scheduled.mode != TrackingMode.STATIC_ACQUIRE:
            return limits
        if not bool(scheduled.vector_coordination_enabled):
            return limits
        pan_error = float(camera_error_deg if axis == "PAN" else 0.0)
        tilt_error = float(camera_error_deg if axis == "TILT" else 0.0)
        scale = float(scheduled.pan_vector_scale if axis == "PAN" else scheduled.tilt_vector_scale)
        participates = bool(scheduled.pan_participates if axis == "PAN" else scheduled.tilt_participates)
        if not participates:
            axis_limit = 0.0
        else:
            axis_limit = scale
        return AxisTrajectoryLimits(
            max_rate_deg_s=min(float(scheduled.max_vector_rate_deg_s) * axis_limit, float(limits.max_rate_deg_s)),
            max_accel_deg_s2=min(float(scheduled.max_vector_accel_deg_s2) * axis_limit, float(limits.max_accel_deg_s2)),
            max_jerk_deg_s3=min(float(scheduled.max_vector_jerk_deg_s3) * axis_limit, float(limits.max_jerk_deg_s3)),
            max_following_error_deg=float(limits.max_following_error_deg),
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
        scale = 1.0 if threshold <= ramp_start else _clamp((rate - ramp_start) / (threshold - ramp_start), 0.0, 1.0)
        return scale * (bias if direction_source > 0.0 else -bias)

    def _apply_center_hold(
        self,
        *,
        axis: str,
        now_sec: float,
        camera_error_deg: float,
        mount: MountAxisFeedback,
        estimated: TargetLOSState,
        control: AxisControlOutput,
        tracker_good: bool,
        center_hold_allowed: bool,
    ) -> AxisControlOutput:
        axis_name = "PAN" if str(axis).upper() == "PAN" else "TILT"
        if (not tracker_good) or (not center_hold_allowed) or (not bool(self._cfg.tracking_center_hold.enabled)):
            self._center_hold_active[axis_name] = False
            self._center_hold_candidate_since[axis_name] = None
            self._center_hold_release_since[axis_name] = None
            self._center_hold_last_reason[axis_name] = "center hold disabled"
            self._center_hold_last_dwell_state[axis_name] = "inactive"
            return control
        center_cfg = self._cfg.tracking_center_hold
        tracker_cfg = self._cfg.tracker_control
        legacy_mode = (not bool(self._cfg.tracking_scheduler.enabled)) and bool(center_cfg.use_legacy_when_scheduler_disabled)
        engage_deadband = float(tracker_cfg.deadband_pan_deg if axis_name == "PAN" else tracker_cfg.deadband_tilt_deg)
        release_deadband = float(tracker_cfg.release_deadband_pan_deg if axis_name == "PAN" else tracker_cfg.release_deadband_tilt_deg)
        error_mag = abs(float(camera_error_deg))
        predicted_error_mag = abs(float(control.predicted_error_deg))
        mount_rate_mag = abs(float(mount.rate_deg_s))
        estimated_rate_mag = abs(float(estimated.rate_deg_s))
        engage_dwell_ms = 0.0 if legacy_mode else float(center_cfg.engage_dwell_ms)
        release_dwell_ms = 0.0 if legacy_mode else float(center_cfg.release_dwell_ms)
        max_mount_rate_deg_s = 0.35 if legacy_mode else float(center_cfg.max_mount_rate_deg_s)
        max_los_rate_deg_s = 1.0e9 if legacy_mode else float(center_cfg.max_los_rate_deg_s)
        engage_error_limit = release_deadband if legacy_mode else engage_deadband

        active = bool(self._center_hold_active[axis_name])
        keep_holding = (
            error_mag <= release_deadband
            and predicted_error_mag <= max(release_deadband, 2.0 * engage_deadband)
            and mount_rate_mag <= max_mount_rate_deg_s
            and estimated_rate_mag <= max_los_rate_deg_s
        )
        should_hold = (
            error_mag <= engage_error_limit
            and predicted_error_mag <= max(release_deadband, 2.0 * engage_deadband)
            and mount_rate_mag <= max_mount_rate_deg_s
            and estimated_rate_mag <= max_los_rate_deg_s
        )
        if active:
            if keep_holding:
                self._center_hold_release_since[axis_name] = None
                self._center_hold_last_reason[axis_name] = "center hold active"
                self._center_hold_last_dwell_state[axis_name] = "holding"
            else:
                if self._center_hold_release_since[axis_name] is None:
                    self._center_hold_release_since[axis_name] = float(now_sec)
                elapsed_ms = (float(now_sec) - float(self._center_hold_release_since[axis_name])) * 1000.0
                if elapsed_ms >= release_dwell_ms:
                    self._center_hold_active[axis_name] = False
                    self._center_hold_release_since[axis_name] = None
                    self._center_hold_last_reason[axis_name] = "center hold release"
                    self._center_hold_last_dwell_state[axis_name] = "released"
                    return control
                self._center_hold_last_reason[axis_name] = "center hold release dwell"
                self._center_hold_last_dwell_state[axis_name] = "release_dwell"
        else:
            if not should_hold:
                self._center_hold_candidate_since[axis_name] = None
                self._center_hold_last_reason[axis_name] = "center hold conditions not met"
                self._center_hold_last_dwell_state[axis_name] = "inactive"
                return control
            if self._center_hold_candidate_since[axis_name] is None:
                self._center_hold_candidate_since[axis_name] = float(now_sec)
            elapsed_ms = (float(now_sec) - float(self._center_hold_candidate_since[axis_name])) * 1000.0
            if elapsed_ms < engage_dwell_ms:
                self._center_hold_last_reason[axis_name] = "center hold engage dwell"
                self._center_hold_last_dwell_state[axis_name] = "engage_dwell"
                return control
            self._center_hold_active[axis_name] = True
            self._center_hold_release_since[axis_name] = None
            self._center_hold_last_reason[axis_name] = "center hold active"
            self._center_hold_last_dwell_state[axis_name] = "holding"

        return AxisControlOutput(
            commanded_rate_deg_s=0.0,
            commanded_accel_deg_s2=0.0,
            predicted_error_deg=0.0,
            rate_error_deg_s=0.0,
            integral_deg=0.0,
            saturated=False,
            friction_bias_applied=0.0,
            reanchor_to_mount=True,
            feedforward_rate_deg_s=0.0,
        )

    def _lead_scale(self, *, camera_error_deg: float, estimated: TargetLOSState, tracker_good: bool, scheduled: ScheduledTrackingState) -> float:
        if not tracker_good:
            return 1.0
        full_error_deg = max(0.1, float(scheduled.full_lead_error_deg))
        min_scale = _clamp(float(scheduled.min_lead_scale), 0.0, 1.0)
        closing_scale = _clamp(float(scheduled.closing_lead_scale), min_scale, 1.0)
        error_mag = abs(float(camera_error_deg))
        scale = _clamp(error_mag / full_error_deg, min_scale, 1.0)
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
        scheduled: ScheduledTrackingState,
    ) -> float:
        if not tracker_good:
            return 1.0
        base_scale = float(scheduled.ff_rate_scale_pan if axis == "PAN" else scheduled.ff_rate_scale_tilt)
        full_error_deg = max(0.1, float(scheduled.full_lead_error_deg))
        error_mag = abs(float(camera_error_deg))
        scale = _clamp(base_scale, 0.0, 1.0)
        closing_on_target = float(camera_error_deg) * float(estimated.rate_deg_s) < 0.0
        reversal_hint = float(estimated.rate_deg_s) * float(estimated.accel_deg_s2) < 0.0
        if closing_on_target and error_mag < (2.0 * full_error_deg):
            scale *= _clamp(float(scheduled.closing_ff_rate_scale), 0.0, 1.0)
        if reversal_hint and error_mag < (3.0 * full_error_deg):
            scale *= _clamp(float(scheduled.reversal_ff_rate_scale), 0.0, 1.0)
        return _clamp(scale, 0.0, 1.0)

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
        rate_limit: float,
        following_error_limit: float,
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

        mount_progress_deg = self._angle_delta(axis, float(mount.angle_deg), float(state.baseline_mount_angle_deg))
        moved_in_error_direction = mount_progress_deg * float(camera_error_deg) > 0.0
        progress_threshold = max(2.0, float(following_error_limit) * 2.0)
        error_growing_from_baseline = abs(float(camera_error_deg)) >= (abs(float(state.baseline_camera_error_deg)) + growth_threshold)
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

    def _log_scheduler_startup_warnings(self) -> None:
        for level, message in build_tracking_startup_messages(self._cfg):
            if level == "INFO":
                log.info(message)
            else:
                log.warning(message)
