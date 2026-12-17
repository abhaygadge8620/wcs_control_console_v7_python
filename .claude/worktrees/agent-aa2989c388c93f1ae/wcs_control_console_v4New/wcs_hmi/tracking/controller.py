from __future__ import annotations

from dataclasses import dataclass
import logging
import math
from typing import Optional

from wcs_hmi.axis_calibration import wrap_m180_180
from wcs_hmi.tracking.diagnostics import TrackingDiagnosticsLogger
from wcs_hmi.tracking.estimator import TargetLOSEstimator
from wcs_hmi.tracking.latency import LatencyPredictor, LiveLatencyDetails
from wcs_hmi.tracking.outer_loop import VisualServoOuterLoop
from wcs_hmi.tracking.profiles import (
    AxisEstimatorParams,
    AxisOuterLoopGains,
    AxisTrajectoryLimits,
    ScheduledTrackingState,
    TrackingMode,
)
from wcs_hmi.tracking.production_check import build_tracking_startup_messages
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
    low_f = float(low)
    high_f = float(high)
    try:
        value_f = float(value)
    except Exception:
        value_f = 0.0
    if not math.isfinite(value_f):
        value_f = 0.0
    return max(low_f, min(high_f, value_f))


def _is_finite(value: object) -> bool:
    try:
        return math.isfinite(float(value))
    except Exception:
        return False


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
    mode: TrackingMode = TrackingMode.HOLD
    profile_name: str = "visual_rate_trajectory"
    scheduler_reason: str = ""
    vector_error_deg: float = 0.0
    vector_rate_deg_s: float = 0.0
    vector_accel_deg_s2: float = 0.0
    pan_vector_scale: float = 1.0
    tilt_vector_scale: float = 1.0
    pan_participates: bool = True
    tilt_participates: bool = True
    center_hold_allowed: bool = False
    synchronized_dispatch: bool = False
    high_speed_enabled: bool = False
    requires_synchronised_dispatch: bool = False
    safety_limited_reason: str = ""
    scheduler: Optional[TrackingSchedulerDiagnostics] = None


@dataclass
class _ControllerCounters:
    hold_entry_count: int = 0
    tracker_jump_reject_count: int = 0
    stale_tracker_count: int = 0
    safety_clamp_count: int = 0
    reversal_events: list[float] = None  # type: ignore[assignment]

    def __post_init__(self) -> None:
        if self.reversal_events is None:
            self.reversal_events = []


@dataclass
class _AxisSafetyState:
    previous_abs_error_deg: Optional[float] = None
    divergence_cycles: int = 0
    wrong_direction_cycles: int = 0


class TrackingController:
    """Single-path visual-rate controller feeding a jerk-limited trajectory generator."""

    def __init__(self, cfg: object) -> None:
        self._cfg = cfg
        self._latency_predictor = LatencyPredictor(cfg)
        self._resolved_latency_lead_sec = float(self._latency_predictor.lead_time_sec())
        setattr(self._cfg.tracker_control, "resolved_latency_comp_sec", float(self._resolved_latency_lead_sec))
        self._estimator = TargetLOSEstimator(cfg)
        self._outer_loop = VisualServoOuterLoop(cfg)
        self._trajectory = SmoothTrajectoryGenerator(cfg)
        self._diag = TrackingDiagnosticsLogger()
        self._last_update_sec: Optional[float] = None
        self._last_tracker_valid = False
        self._authority_alpha = 0.0
        self._reacquire_since_sec: Optional[float] = None
        self._last_camera_id: Optional[int] = None
        self._last_hfov_deg: Optional[float] = None
        self._last_vfov_deg: Optional[float] = None
        self._last_pan_measurement_deg: Optional[float] = None
        self._last_tilt_measurement_deg: Optional[float] = None
        self._last_pan_rate_sign = 0
        self._last_tilt_rate_sign = 0
        self._last_hold_pan = False
        self._last_hold_tilt = False
        self._pan_safety = _AxisSafetyState()
        self._tilt_safety = _AxisSafetyState()
        self._last_latency_signature: Optional[tuple[str, str, bool]] = None
        self._last_latency_lead_sec: Optional[float] = None
        self._last_safety_interlock_reason: str = ""
        self._counters = _ControllerCounters()
        self._log_latency_budget()
        self._log_required_config_warnings()
        self._log_scheduler_startup_warnings()

    def reset(self) -> None:
        self._estimator.reset()
        self._outer_loop.reset()
        self._trajectory.reset()
        self._diag.reset()
        self._last_update_sec = None
        self._last_tracker_valid = False
        self._authority_alpha = 0.0
        self._reacquire_since_sec = None
        self._last_camera_id = None
        self._last_hfov_deg = None
        self._last_vfov_deg = None
        self._last_pan_measurement_deg = None
        self._last_tilt_measurement_deg = None
        self._last_pan_rate_sign = 0
        self._last_tilt_rate_sign = 0
        self._last_hold_pan = False
        self._last_hold_tilt = False
        self._pan_safety = _AxisSafetyState()
        self._tilt_safety = _AxisSafetyState()
        self._last_latency_signature = None
        self._last_latency_lead_sec = None
        self._last_safety_interlock_reason = ""
        self._counters = _ControllerCounters()

    def update(
        self,
        *,
        now_sec: float,
        sample: TrackingInputSample,
        pan_mount: MountAxisFeedback,
        tilt_mount: MountAxisFeedback,
    ) -> TrackingUpdateResult:
        self._last_update_sec = float(now_sec)
        latency_details = self._latency_predictor.live_lead_details(
            sample,
            now_sec=float(now_sec),
            pan_mount=pan_mount,
            tilt_mount=tilt_mount,
        )
        self._resolved_latency_lead_sec = float(latency_details.resolved_lead_sec)
        self._log_live_latency_state(latency_details)
        setattr(self._cfg.tracker_control, "resolved_latency_comp_sec", float(self._resolved_latency_lead_sec))

        feedback_valid = not (bool(pan_mount.stale) or bool(tilt_mount.stale) or self._is_stale_feedback(pan_mount, now_sec) or self._is_stale_feedback(tilt_mount, now_sec))
        stale_mount = not feedback_valid
        stale_tracker = self._is_stale_tracker(sample, now_sec)
        nonfinite_tracker_input = not self._sample_input_finite(sample)
        nonfinite_mount_feedback = not (self._mount_feedback_finite("PAN", pan_mount) and self._mount_feedback_finite("TILT", tilt_mount))
        if stale_tracker:
            self._counters.stale_tracker_count += 1

        camera_changed = self._camera_changed(sample)
        if camera_changed:
            self._estimator.reset()
            self._trajectory.reset()
            self._authority_alpha = 0.0
            self._reacquire_since_sec = None

        tracker_confidence = _clamp(float(sample.tracker_confidence if sample.tracker_confidence is not None else 0.0), 0.0, 1.0)
        bbox_valid = self._bbox_valid(sample)
        jump_pan = self._reject_jump("PAN", float(sample.pan_camera_error_deg))
        jump_tilt = self._reject_jump("TILT", float(sample.tilt_camera_error_deg))
        tracker_measurement_valid = bool(sample.target_valid) and (not stale_tracker) and (not nonfinite_tracker_input) and bbox_valid and (not jump_pan) and (not jump_tilt)

        if tracker_measurement_valid and not self._last_tracker_valid:
            self._reacquire_since_sec = float(now_sec)
            self._authority_alpha = 0.0
        self._authority_alpha = self._advance_authority(now_sec, tracker_measurement_valid)
        self._last_tracker_valid = bool(tracker_measurement_valid)

        pan_estimated = self._estimate_axis(
            "PAN",
            measurement_deg=float(sample.pan_camera_error_deg),
            timestamp_sec=float(sample.timestamp_sec),
            tracker_valid=tracker_measurement_valid,
            confidence=tracker_confidence,
        )
        tilt_estimated = self._estimate_axis(
            "TILT",
            measurement_deg=float(sample.tilt_camera_error_deg),
            timestamp_sec=float(sample.timestamp_sec),
            tracker_valid=tracker_measurement_valid,
            confidence=tracker_confidence,
        )

        pan_control = self._outer_loop.update_axis(
            "PAN",
            estimated_error=pan_estimated,
            mount_rate_deg_s=float(pan_mount.rate_deg_s),
            tracker_valid=tracker_measurement_valid and feedback_valid,
            tracker_confidence=tracker_confidence,
            authority_alpha=self._authority_alpha,
        )
        tilt_control = self._outer_loop.update_axis(
            "TILT",
            estimated_error=tilt_estimated,
            mount_rate_deg_s=float(tilt_mount.rate_deg_s),
            tracker_valid=tracker_measurement_valid and feedback_valid,
            tracker_confidence=tracker_confidence,
            authority_alpha=self._authority_alpha,
        )

        if bool(pan_control.hold_active) and not self._last_hold_pan:
            self._counters.hold_entry_count += 1
        if bool(tilt_control.hold_active) and not self._last_hold_tilt:
            self._counters.hold_entry_count += 1
        self._last_hold_pan = bool(pan_control.hold_active)
        self._last_hold_tilt = bool(tilt_control.hold_active)

        pan_scale, tilt_scale = self._vector_rate_scale(
            float(pan_control.commanded_rate_deg_s),
            float(tilt_control.commanded_rate_deg_s),
        )
        pan_control.commanded_rate_deg_s *= pan_scale
        pan_control.desired_rate_deg_s *= pan_scale
        tilt_control.commanded_rate_deg_s *= tilt_scale
        tilt_control.desired_rate_deg_s *= tilt_scale
        if pan_scale < 0.999 or tilt_scale < 0.999:
            self._counters.safety_clamp_count += 1
            pan_control.saturated = True
            tilt_control.saturated = True

        tracker_error_exceeded = self._tracker_error_exceeded(sample)
        divergence_reason = ""
        pan_diverging = False
        tilt_diverging = False
        safety_monitor_enabled = bool(tracker_measurement_valid and feedback_valid and self._authority_alpha > 0.0)
        if safety_monitor_enabled:
            pan_diverging, pan_reason = self._evaluate_axis_safety(
                axis="PAN",
                measurement_deg=float(sample.pan_camera_error_deg),
                commanded_rate_deg_s=float(pan_control.commanded_rate_deg_s),
            )
            tilt_diverging, tilt_reason = self._evaluate_axis_safety(
                axis="TILT",
                measurement_deg=float(sample.tilt_camera_error_deg),
                commanded_rate_deg_s=float(tilt_control.commanded_rate_deg_s),
            )
            if pan_diverging or tilt_diverging:
                reasons = [reason for reason in (pan_reason, tilt_reason) if reason]
                divergence_reason = reasons[0] if reasons else "divergence_guard"
                pan_control.commanded_rate_deg_s = 0.0
                pan_control.desired_rate_deg_s = 0.0
                tilt_control.commanded_rate_deg_s = 0.0
                tilt_control.desired_rate_deg_s = 0.0
                pan_control.saturated = True
                tilt_control.saturated = True
        else:
            self._reset_axis_safety("PAN")
            self._reset_axis_safety("TILT")

        self._log_safety_interlock_state(divergence_reason)
        hold_only = (not tracker_measurement_valid) or (not feedback_valid) or nonfinite_mount_feedback or tracker_error_exceeded or bool(divergence_reason)
        pan_traj = self._trajectory.update_axis(
            "PAN",
            mount=pan_mount,
            control=pan_control,
            timestamp_sec=float(now_sec),
            hold_only=hold_only,
            feedback_valid=feedback_valid,
            limits=self._axis_limits("PAN"),
        )
        tilt_traj = self._trajectory.update_axis(
            "TILT",
            mount=tilt_mount,
            control=tilt_control,
            timestamp_sec=float(now_sec),
            hold_only=hold_only,
            feedback_valid=feedback_valid,
            limits=self._axis_limits("TILT"),
        )

        self._track_reversal("PAN", pan_traj.command_velocity_deg_s, now_sec)
        self._track_reversal("TILT", tilt_traj.command_velocity_deg_s, now_sec)

        pan_follow = wrap_m180_180(float(pan_traj.command_position_deg) - float(pan_mount.angle_deg))
        tilt_follow = float(tilt_traj.command_position_deg) - float(tilt_mount.angle_deg)
        track_valid = bool(tracker_measurement_valid and feedback_valid and self._authority_alpha > 0.0 and not hold_only)

        if nonfinite_mount_feedback:
            mode = TrackingMode.FAULT
            reason = "FEEDBACK INVALID"
            target_loss_state = "FEEDBACK_NONFINITE"
        elif stale_mount:
            mode = TrackingMode.FAULT
            reason = "FEEDBACK STALE"
            target_loss_state = "FEEDBACK_INVALID"
        elif nonfinite_tracker_input:
            mode = TrackingMode.HOLD
            reason = "TRACK DATA INVALID"
            target_loss_state = "TRACKER_NONFINITE"
        elif tracker_error_exceeded:
            mode = TrackingMode.HOLD
            reason = "TRACK ERROR TOO LARGE"
            target_loss_state = "TRACKER_ERROR_LIMIT"
        elif divergence_reason:
            mode = TrackingMode.HOLD
            reason = "TRACKING DIVERGING"
            target_loss_state = "DIVERGENCE_GUARD"
        elif not tracker_measurement_valid:
            mode = TrackingMode.LOST
            reason = "TRACK LOST"
            target_loss_state = "TRACKER_LOST"
        elif hold_only:
            mode = TrackingMode.HOLD
            reason = "TRACK HOLD"
            target_loss_state = "HOLD"
        else:
            mode = TrackingMode.TRACK
            reason = "TRACKING"
            target_loss_state = "TRACKING"

        scheduler_state = self._compat_scheduler_state(mode=mode, reason=reason, pan_scale=pan_scale, tilt_scale=tilt_scale)
        scheduler = TrackingSchedulerDiagnostics(
            scheduler_state=scheduler_state,
            active_mode=mode.value,
            active_profile_name="visual_rate_trajectory",
            center_hold_reason="visual_rate_trajectory",
            center_hold_dwell_state="holding" if hold_only else "tracking",
        )

        pan_result = TrackingAxisResult(
            trajectory=pan_traj,
            control=pan_control,
            estimated=pan_estimated,
            predicted_angle_deg=float(pan_mount.angle_deg)
            + float(pan_control.commanded_rate_deg_s) * float(self._cfg.tracker_control.lookahead_sec),
            los_measured_deg=float(sample.pan_camera_error_deg),
            following_error_deg=float(pan_follow),
            stale_tracker_input=bool(stale_tracker),
            stale_mount_feedback=bool(stale_mount),
            target_loss_state=target_loss_state,
            target_valid=bool(sample.target_valid),
            tracker_confidence=sample.tracker_confidence,
            diverging=bool(pan_diverging),
            scheduled=AxisScheduledRuntime(
                gains_kp=float(self._cfg.tracker_control.pan_kp_max),
                gains_kd=float(self._cfg.tracker_control.pan_kd),
                gains_ki=0.0,
                ff_rate_scale=float(self._cfg.tracker_control.pan_ff_gain),
                max_rate_deg_s=float(self._cfg.tracking_trajectory.max_pan_rate_deg_s),
                max_accel_deg_s2=float(self._cfg.tracking_trajectory.max_pan_accel_deg_s2),
                max_jerk_deg_s3=float(self._cfg.tracking_trajectory.max_pan_jerk_deg_s3),
            ),
        )
        tilt_result = TrackingAxisResult(
            trajectory=tilt_traj,
            control=tilt_control,
            estimated=tilt_estimated,
            predicted_angle_deg=float(tilt_mount.angle_deg)
            + float(tilt_control.commanded_rate_deg_s) * float(self._cfg.tracker_control.lookahead_sec),
            los_measured_deg=float(sample.tilt_camera_error_deg),
            following_error_deg=float(tilt_follow),
            stale_tracker_input=bool(stale_tracker),
            stale_mount_feedback=bool(stale_mount),
            target_loss_state=target_loss_state,
            target_valid=bool(sample.target_valid),
            tracker_confidence=sample.tracker_confidence,
            diverging=bool(tilt_diverging),
            scheduled=AxisScheduledRuntime(
                gains_kp=float(self._cfg.tracker_control.tilt_kp_max),
                gains_kd=float(self._cfg.tracker_control.tilt_kd),
                gains_ki=0.0,
                ff_rate_scale=float(self._cfg.tracker_control.tilt_ff_gain),
                max_rate_deg_s=float(self._cfg.tracking_trajectory.max_tilt_rate_deg_s),
                max_accel_deg_s2=float(self._cfg.tracking_trajectory.max_tilt_accel_deg_s2),
                max_jerk_deg_s3=float(self._cfg.tracking_trajectory.max_tilt_jerk_deg_s3),
            ),
        )

        vector_rate = math.hypot(float(pan_traj.command_velocity_deg_s), float(tilt_traj.command_velocity_deg_s))
        vector_accel = math.hypot(float(pan_traj.command_accel_deg_s2), float(tilt_traj.command_accel_deg_s2))
        vector_jerk = math.hypot(float(pan_traj.command_jerk_deg_s3), float(tilt_traj.command_jerk_deg_s3))
        self._diag.log_update(
            TrackingAxisDiagnostics(
                timestamp_sec=float(now_sec),
                tracker_valid=bool(track_valid),
                confidence=float(tracker_confidence),
                authority_alpha=float(self._authority_alpha),
                measured_error_pan_deg=float(sample.pan_camera_error_deg),
                measured_error_tilt_deg=float(sample.tilt_camera_error_deg),
                estimated_error_pan_deg=float(pan_estimated.angle_deg),
                estimated_error_tilt_deg=float(tilt_estimated.angle_deg),
                estimated_error_rate_pan_deg_s=float(pan_estimated.rate_deg_s),
                estimated_error_rate_tilt_deg_s=float(tilt_estimated.rate_deg_s),
                desired_rate_pan_deg_s=float(pan_control.desired_rate_deg_s),
                desired_rate_tilt_deg_s=float(tilt_control.desired_rate_deg_s),
                shaped_rate_pan_deg_s=float(pan_traj.command_velocity_deg_s),
                shaped_rate_tilt_deg_s=float(tilt_traj.command_velocity_deg_s),
                shaped_accel_pan_deg_s2=float(pan_traj.command_accel_deg_s2),
                shaped_accel_tilt_deg_s2=float(tilt_traj.command_accel_deg_s2),
                shaped_jerk_pan_deg_s3=float(pan_traj.command_jerk_deg_s3),
                shaped_jerk_tilt_deg_s3=float(tilt_traj.command_jerk_deg_s3),
                command_position_pan_deg=float(pan_traj.command_position_deg),
                command_position_tilt_deg=float(tilt_traj.command_position_deg),
                actual_pan_deg=float(pan_mount.angle_deg),
                actual_tilt_deg=float(tilt_mount.angle_deg),
                position_lead_pan_deg=float(pan_follow),
                position_lead_tilt_deg=float(tilt_follow),
                hold_state_pan=bool(pan_control.hold_active or hold_only),
                hold_state_tilt=bool(tilt_control.hold_active or hold_only),
                vector_rate=float(vector_rate),
                vector_accel=float(vector_accel),
                vector_jerk=float(vector_jerk),
                target_loss_state=target_loss_state,
                stale_tracker_input=bool(stale_tracker),
                stale_mount_feedback=bool(stale_mount),
                tracker_jump_reject_count=int(self._counters.tracker_jump_reject_count),
                stale_tracker_count=int(self._counters.stale_tracker_count),
                safety_clamp_count=int(self._counters.safety_clamp_count),
                hold_entry_count=int(self._counters.hold_entry_count),
                command_reversal_count_per_sec=float(self._command_reversal_rate(now_sec)),
            )
        )

        return TrackingUpdateResult(
            pan=pan_result,
            tilt=tilt_result,
            track_valid=bool(track_valid),
            hold_only=bool(hold_only),
            reason=reason,
            tracker_error_exceeded=bool(tracker_error_exceeded),
            mode=mode,
            profile_name="visual_rate_trajectory",
            scheduler_reason=reason,
            vector_error_deg=float(math.hypot(sample.pan_camera_error_deg, sample.tilt_camera_error_deg)),
            vector_rate_deg_s=float(vector_rate),
            vector_accel_deg_s2=float(vector_accel),
            pan_vector_scale=float(pan_scale),
            tilt_vector_scale=float(tilt_scale),
            pan_participates=True,
            tilt_participates=True,
            center_hold_allowed=False,
            synchronized_dispatch=False,
            high_speed_enabled=False,
            requires_synchronised_dispatch=False,
            safety_limited_reason=self._compose_safety_limited_reason(
                vector_limited=bool(pan_scale < 0.999 or tilt_scale < 0.999),
                latency_fallback=latency_details.fallback_reason,
                divergence_reason=divergence_reason,
            ),
            scheduler=scheduler,
        )

    def _estimate_axis(
        self,
        axis: str,
        *,
        measurement_deg: float,
        timestamp_sec: float,
        tracker_valid: bool,
        confidence: float,
    ) -> TargetLOSState:
        if tracker_valid:
            return self._estimator.update_axis(
                axis,
                measurement_deg=float(measurement_deg),
                timestamp_sec=float(timestamp_sec),
                confidence=float(confidence),
                allow_measurement=True,
                measured_rate_deg_s=0.0,
                params=self._axis_estimator_params(axis),
            )
        return self._estimator.predict_axis(
            axis,
            timestamp_sec=float(timestamp_sec),
            confidence=0.0,
            decay_tau_sec=max(0.05, float(getattr(self._cfg.tracking_loss, "lost_rate_decay_time_sec", 0.60))),
        )

    def _axis_estimator_params(self, axis: str) -> AxisEstimatorParams:
        est = self._cfg.tracking_estimator
        axis_name = "PAN" if str(axis).upper() == "PAN" else "TILT"
        return AxisEstimatorParams(
            alpha=float(est.alpha_pan if axis_name == "PAN" else est.alpha_tilt),
            beta=float(est.beta_pan if axis_name == "PAN" else est.beta_tilt),
            gamma=float(est.gamma_pan if axis_name == "PAN" else est.gamma_tilt),
            measurement_jump_reject_deg=max(
                float(est.measurement_jump_reject_deg),
                float(getattr(self._cfg.tracker_control, "tracker_jump_reject_deg", 1.0)),
            ),
            min_dt_sec=float(est.min_dt_sec),
            max_dt_sec=float(est.max_dt_sec),
        )

    def _axis_limits(self, axis: str) -> AxisTrajectoryLimits:
        traj = self._cfg.tracking_trajectory
        axis_name = "PAN" if str(axis).upper() == "PAN" else "TILT"
        return AxisTrajectoryLimits(
            max_rate_deg_s=float(getattr(traj, f"max_{axis_name.lower()}_rate_deg_s")),
            max_accel_deg_s2=float(getattr(traj, f"max_{axis_name.lower()}_accel_deg_s2")),
            max_jerk_deg_s3=float(getattr(traj, f"max_{axis_name.lower()}_jerk_deg_s3")),
            max_following_error_deg=max(0.01, float(getattr(traj, "max_following_error_deg", 1.0))),
        )

    def _vector_rate_scale(self, pan_rate_deg_s: float, tilt_rate_deg_s: float) -> tuple[float, float]:
        max_vector = max(
            1e-6,
            float(
                getattr(
                    self._cfg.tracking_trajectory,
                    "max_vector_rate_deg_s",
                    max(
                        float(self._cfg.tracking_trajectory.max_pan_rate_deg_s),
                        float(self._cfg.tracking_trajectory.max_tilt_rate_deg_s),
                    ),
                )
            ),
        )
        vector_rate = math.hypot(float(pan_rate_deg_s), float(tilt_rate_deg_s))
        if vector_rate <= max_vector:
            return 1.0, 1.0
        scale = max_vector / vector_rate
        return float(scale), float(scale)

    def _tracker_error_exceeded(self, sample: TrackingInputSample) -> bool:
        if not self._sample_input_finite(sample):
            return True
        usable_error_limit_deg = max(0.0, float(getattr(self._cfg.tracking_input, "max_usable_camera_error_deg", 0.0)))
        if usable_error_limit_deg <= 0.0:
            return False
        return (
            abs(float(sample.pan_camera_error_deg)) > usable_error_limit_deg
            or abs(float(sample.tilt_camera_error_deg)) > usable_error_limit_deg
        )

    def _axis_safety_state(self, axis: str) -> _AxisSafetyState:
        return self._pan_safety if str(axis).upper() == "PAN" else self._tilt_safety

    def _reset_axis_safety(self, axis: str) -> None:
        state = self._axis_safety_state(axis)
        state.previous_abs_error_deg = None
        state.divergence_cycles = 0
        state.wrong_direction_cycles = 0

    def _evaluate_axis_safety(
        self,
        *,
        axis: str,
        measurement_deg: float,
        commanded_rate_deg_s: float,
    ) -> tuple[bool, str]:
        if not (_is_finite(measurement_deg) and _is_finite(commanded_rate_deg_s)):
            return True, f"{str(axis).upper()}_nonfinite_input"
        state = self._axis_safety_state(axis)
        loss_cfg = self._cfg.tracking_loss
        abs_error_deg = abs(float(measurement_deg))
        error_gate_deg = max(0.0, float(getattr(loss_cfg, "divergence_error_deg", 0.0)))
        growth_gate_deg = max(0.0, float(getattr(loss_cfg, "divergence_growth_deg", 0.0)))
        cycle_gate = max(1, int(getattr(loss_cfg, "divergence_cycles", 3)))
        rate_gate_deg_s = max(0.05, float(getattr(self._cfg.tracker_control, "exit_hold_rate_deg_s", 0.1)))
        active_error_gate_deg = max(
            error_gate_deg,
            float(getattr(self._cfg.tracker_control, "exit_hold_error_deg", 0.0)),
            0.05,
        )

        previous_abs_error_deg = state.previous_abs_error_deg
        worsening = bool(
            previous_abs_error_deg is not None
            and abs_error_deg >= active_error_gate_deg
            and abs_error_deg > (float(previous_abs_error_deg) + growth_gate_deg)
        )
        wrong_direction = bool(
            abs_error_deg >= active_error_gate_deg
            and abs(float(commanded_rate_deg_s)) >= rate_gate_deg_s
            and (float(measurement_deg) * float(commanded_rate_deg_s)) < 0.0
        )

        state.divergence_cycles = (state.divergence_cycles + 1) if worsening else 0
        state.wrong_direction_cycles = (state.wrong_direction_cycles + 1) if wrong_direction else 0
        state.previous_abs_error_deg = float(abs_error_deg)

        if state.wrong_direction_cycles >= cycle_gate:
            return True, f"{str(axis).upper()}_wrong_direction"
        if state.divergence_cycles >= cycle_gate:
            return True, f"{str(axis).upper()}_divergence_growth"
        return False, ""

    def _sample_input_finite(self, sample: TrackingInputSample) -> bool:
        finite = (
            _is_finite(sample.pan_camera_error_deg)
            and _is_finite(sample.tilt_camera_error_deg)
            and (sample.tracker_confidence is None or _is_finite(sample.tracker_confidence))
            and _is_finite(sample.timestamp_sec)
        )
        if not finite:
            log.warning(
                "Rejecting non-finite tracker sample: pan=%r tilt=%r confidence=%r timestamp=%r",
                sample.pan_camera_error_deg,
                sample.tilt_camera_error_deg,
                sample.tracker_confidence,
                sample.timestamp_sec,
            )
        return finite

    def _mount_feedback_finite(self, axis: str, mount: MountAxisFeedback) -> bool:
        finite = _is_finite(mount.angle_deg) and _is_finite(mount.rate_deg_s) and _is_finite(mount.timestamp_sec)
        if not finite:
            log.warning(
                "Rejecting non-finite %s mount feedback: angle=%r rate=%r timestamp=%r",
                str(axis).upper(),
                mount.angle_deg,
                mount.rate_deg_s,
                mount.timestamp_sec,
            )
        return finite

    def _bbox_valid(self, sample: TrackingInputSample) -> bool:
        width = sample.bb_width_px
        height = sample.bb_height_px
        if width is None or height is None:
            return True
        return int(width) > 0 and int(height) > 0

    def _reject_jump(self, axis: str, measurement_deg: float) -> bool:
        jump_limit = max(0.0, float(getattr(self._cfg.tracker_control, "tracker_jump_reject_deg", 1.0)))
        key = "_last_pan_measurement_deg" if str(axis).upper() == "PAN" else "_last_tilt_measurement_deg"
        previous = getattr(self, key)
        setattr(self, key, float(measurement_deg))
        if previous is None:
            return False
        delta = float(measurement_deg) - float(previous)
        if str(axis).upper() == "PAN":
            delta = wrap_m180_180(delta)
        rejected = abs(float(delta)) > jump_limit
        if rejected:
            self._counters.tracker_jump_reject_count += 1
        return rejected

    def _advance_authority(self, now_sec: float, tracker_valid: bool) -> float:
        if not tracker_valid:
            return 0.0
        dwell_sec = max(0.0, float(getattr(self._cfg.tracker_control, "reacquire_dwell_ms", 200)) / 1000.0)
        ramp_sec = max(0.01, float(getattr(self._cfg.tracker_control, "authority_ramp_sec", 0.5)))
        since = self._reacquire_since_sec if self._reacquire_since_sec is not None else float(now_sec)
        valid_elapsed = max(0.0, float(now_sec) - float(since))
        if valid_elapsed < dwell_sec:
            return 0.0
        return _clamp((valid_elapsed - dwell_sec) / ramp_sec, 0.0, 1.0)

    def _camera_changed(self, sample: TrackingInputSample) -> bool:
        changed = False
        camera_id = sample.camera_id
        if self._last_camera_id is not None and camera_id is not None and int(camera_id) != int(self._last_camera_id):
            changed = True
        if self._last_hfov_deg is not None and sample.hfov_deg is not None and abs(float(sample.hfov_deg) - float(self._last_hfov_deg)) > 1e-6:
            changed = True
        if self._last_vfov_deg is not None and sample.vfov_deg is not None and abs(float(sample.vfov_deg) - float(self._last_vfov_deg)) > 1e-6:
            changed = True
        self._last_camera_id = camera_id
        self._last_hfov_deg = sample.hfov_deg
        self._last_vfov_deg = sample.vfov_deg
        return changed

    def _compat_scheduler_state(self, *, mode: TrackingMode, reason: str, pan_scale: float, tilt_scale: float) -> ScheduledTrackingState:
        pan_gains = AxisOuterLoopGains(
            kp=float(self._cfg.tracker_control.pan_kp_max),
            kd=float(self._cfg.tracker_control.pan_kd),
            ki=0.0,
            integral_limit_deg=0.0,
            disable_integral_on_saturation=True,
        )
        tilt_gains = AxisOuterLoopGains(
            kp=float(self._cfg.tracker_control.tilt_kp_max),
            kd=float(self._cfg.tracker_control.tilt_kd),
            ki=0.0,
            integral_limit_deg=0.0,
            disable_integral_on_saturation=True,
        )
        pan_est = self._axis_estimator_params("PAN")
        tilt_est = self._axis_estimator_params("TILT")
        return ScheduledTrackingState(
            mode=mode,
            active_profile_name="visual_rate_trajectory",
            target_profile_name="visual_rate_trajectory",
            reason=str(reason),
            vector_error_deg=0.0,
            vector_rate_deg_s=0.0,
            vector_accel_deg_s2=0.0,
            vector_coordination_enabled=True,
            max_vector_rate_deg_s=float(getattr(self._cfg.tracking_trajectory, "max_vector_rate_deg_s", 3.0)),
            max_vector_accel_deg_s2=float(getattr(self._cfg.tracking_trajectory, "max_vector_accel_deg_s2", 4.0)),
            max_vector_jerk_deg_s3=float(getattr(self._cfg.tracking_trajectory, "max_vector_jerk_deg_s3", 12.0)),
            pan_vector_scale=float(pan_scale),
            tilt_vector_scale=float(tilt_scale),
            pan_participates=True,
            tilt_participates=True,
            pan_gains=pan_gains,
            tilt_gains=tilt_gains,
            pan_estimator_params=pan_est,
            tilt_estimator_params=tilt_est,
            pan_trajectory_limits=self._axis_limits("PAN"),
            tilt_trajectory_limits=self._axis_limits("TILT"),
            ff_rate_scale_pan=float(self._cfg.tracker_control.pan_ff_gain),
            ff_rate_scale_tilt=float(self._cfg.tracker_control.tilt_ff_gain),
            closing_ff_rate_scale=1.0,
            reversal_ff_rate_scale=1.0,
            min_lead_scale=1.0,
            full_lead_error_deg=float(self._cfg.tracker_control.full_gain_error_deg),
            closing_lead_scale=1.0,
            center_hold_allowed=False,
            synchronized_dispatch=False,
            scheduler_enabled=False,
            high_speed_enabled=False,
        )

    def _track_reversal(self, axis: str, velocity_deg_s: float, now_sec: float) -> None:
        sign = 0 if abs(float(velocity_deg_s)) < 1e-4 else (1 if float(velocity_deg_s) > 0.0 else -1)
        if str(axis).upper() == "PAN":
            previous = self._last_pan_rate_sign
            self._last_pan_rate_sign = sign
        else:
            previous = self._last_tilt_rate_sign
            self._last_tilt_rate_sign = sign
        if previous != 0 and sign != 0 and sign != previous:
            self._counters.reversal_events.append(float(now_sec))
        self._counters.reversal_events = [t for t in self._counters.reversal_events if (float(now_sec) - float(t)) <= 1.0]

    def _command_reversal_rate(self, now_sec: float) -> float:
        self._counters.reversal_events = [t for t in self._counters.reversal_events if (float(now_sec) - float(t)) <= 1.0]
        return float(len(self._counters.reversal_events))

    def _is_stale_tracker(self, sample: TrackingInputSample, now_sec: float) -> bool:
        max_age_ms = max(
            1,
            int(
                getattr(
                    self._cfg.tracker_control,
                    "tracker_max_age_ms",
                    max(1.0, float(self._cfg.tracking_input.stale_tracker_timeout_sec) * 1000.0),
                )
            ),
        )
        if sample.tracker_age_ms is not None:
            return int(sample.tracker_age_ms) > max_age_ms
        return (float(now_sec) - float(sample.timestamp_sec)) > (float(max_age_ms) / 1000.0)

    def _is_stale_feedback(self, mount: MountAxisFeedback, now_sec: float) -> bool:
        return (float(now_sec) - float(mount.timestamp_sec)) > float(self._cfg.tracking_input.stale_feedback_timeout_sec)

    def _log_scheduler_startup_warnings(self) -> None:
        for level, message in build_tracking_startup_messages(self._cfg):
            if level == "INFO":
                log.info(message)
            else:
                log.warning(message)

    def _log_latency_budget(self) -> None:
        log.info("Tracking latency lead resolved: total=%.1fms", float(self._resolved_latency_lead_sec) * 1000.0)

    def _log_live_latency_state(self, details: LiveLatencyDetails) -> None:
        signature = (
            str(details.fallback_reason or ""),
            str(details.feedback_timestamp_source or "unknown"),
            bool(details.feedback_timestamp_valid_for_latency),
        )
        lead_changed = self._last_latency_lead_sec is None or abs(float(details.resolved_lead_sec) - float(self._last_latency_lead_sec)) > 0.02
        signature_changed = signature != self._last_latency_signature
        if details.fallback_reason:
            if signature_changed or lead_changed:
                log.warning(
                    "Tracking live latency fallback: reason=%s resolved=%.1fms configured=%.1fms sample_age=%.1fms "
                    "proc=%.1fms txq=%.1fms feedback_age=%.1fms source=%s valid=%s",
                    details.fallback_reason,
                    float(details.resolved_lead_sec) * 1000.0,
                    float(details.configured_lead_sec) * 1000.0,
                    float(details.sample_age_sec) * 1000.0,
                    float(details.wcs_processing_latency_sec) * 1000.0,
                    float(details.wcs_tx_queue_latency_sec) * 1000.0,
                    float(details.feedback_age_sec) * 1000.0,
                    details.feedback_timestamp_source,
                    details.feedback_timestamp_valid_for_latency,
                )
        elif self._last_latency_signature is not None and self._last_latency_signature[0]:
            log.info(
                "Tracking live latency restored: resolved=%.1fms sample_age=%.1fms feedback_age=%.1fms source=%s",
                float(details.resolved_lead_sec) * 1000.0,
                float(details.sample_age_sec) * 1000.0,
                float(details.feedback_age_sec) * 1000.0,
                details.feedback_timestamp_source,
            )
        self._last_latency_signature = signature
        self._last_latency_lead_sec = float(details.resolved_lead_sec)

    def _compose_safety_limited_reason(
        self,
        *,
        vector_limited: bool,
        latency_fallback: str,
        divergence_reason: str,
    ) -> str:
        reasons: list[str] = []
        if vector_limited:
            reasons.append("vector_rate_limit")
        if latency_fallback:
            reasons.append(f"latency:{latency_fallback}")
        if divergence_reason:
            reasons.append(divergence_reason)
        return ",".join(reasons)

    def _log_safety_interlock_state(self, divergence_reason: str) -> None:
        current_reason = str(divergence_reason or "")
        if current_reason and current_reason != self._last_safety_interlock_reason:
            log.warning("Tracking safety interlock tripped: %s", current_reason)
        elif (not current_reason) and self._last_safety_interlock_reason:
            log.info("Tracking safety interlock cleared: %s", self._last_safety_interlock_reason)
        self._last_safety_interlock_reason = current_reason

    def _log_required_config_warnings(self) -> None:
        required_tracker_control_keys = (
            "update_period_ms",
            "lookahead_sec",
            "enter_hold_error_deg",
            "exit_hold_error_deg",
            "enter_hold_rate_deg_s",
            "exit_hold_rate_deg_s",
            "full_gain_error_deg",
            "pan_kp_min",
            "pan_kp_max",
            "tilt_kp_min",
            "tilt_kp_max",
            "pan_kd",
            "tilt_kd",
            "pan_ff_gain",
            "tilt_ff_gain",
            "ff_min_rate_deg_s",
            "ff_full_rate_deg_s",
            "ff_rate_filter_tau_sec",
            "ff_stability_rate_deg_s",
            "ff_confidence_ramp_sec",
            "motion_lead_static_deg",
            "integer_velocity_burst_min_deg_s",
            "vector_dispatch_window_ms",
            "vector_priority_rate_deg_s",
            "vector_rebalance_streak_threshold",
            "vector_rebalance_score_margin",
            "vector_max_wait_cycles",
            "vector_plan_hold_cycles",
            "vector_plan_hold_min_error_deg",
            "vector_command_delta_scale",
            "vector_command_delta_recent_ms",
            "vector_max_target_offset_deg",
        )
        required_latency_keys = (
            "upstream_tracker_latency_sec",
            "processing_latency_sec",
            "tracker_filter_latency_sec",
            "command_transport_latency_sec",
            "drive_response_latency_sec",
        )
        if hasattr(self._cfg, "has_loaded_section") and not self._cfg.has_loaded_section("tracking_latency"):
            log.warning("Missing [tracking_latency] section in config; using built-in defaults for latency budget.")
        if hasattr(self._cfg, "has_loaded_key"):
            for key in required_tracker_control_keys:
                if not self._cfg.has_loaded_key("tracker_control", key):
                    log.warning("Missing tracker_control.%s in config; using loaded compatibility default.", key)
            for key in required_latency_keys:
                if not self._cfg.has_loaded_key("tracking_latency", key):
                    log.warning("Missing tracking_latency.%s in config; using loaded compatibility default.", key)
        try:
            configured_period_ms = max(1.0, float(getattr(self._cfg.tracker_control, "update_period_ms", 50.0)))
            trajectory_period_ms = max(
                1.0,
                float(getattr(self._cfg.tracking_trajectory, "command_period_sec", configured_period_ms / 1000.0)) * 1000.0,
            )
            if abs(configured_period_ms - trajectory_period_ms) > 5.0:
                log.warning(
                    "tracking_trajectory.command_period_sec=%.1fms does not match tracker_control.update_period_ms=%.1fms; "
                    "live control tick follows update_period_ms.",
                    trajectory_period_ms,
                    configured_period_ms,
                )
        except Exception:
            pass
