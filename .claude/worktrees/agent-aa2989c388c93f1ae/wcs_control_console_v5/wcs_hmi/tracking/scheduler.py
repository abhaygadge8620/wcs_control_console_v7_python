from __future__ import annotations

from dataclasses import replace
import logging
import math
from typing import Dict, Optional

from wcs_hmi.tracking.profiles import (
    AxisEstimatorParams,
    AxisOuterLoopGains,
    AxisTrajectoryLimits,
    ScheduledTrackingState,
    TrackingMode,
    TrackingProfile,
    blend_profiles,
)
from wcs_hmi.tracking.types import MountAxisFeedback, TargetLOSState, TrackingInputSample

log = logging.getLogger("wcs_hmi.tracking")


def _clamp(value: float, low: float, high: float) -> float:
    return max(float(low), min(float(high), float(value)))


class TrackingScheduler:
    def __init__(self, cfg: object) -> None:
        self._cfg = cfg
        self._profiles: Dict[TrackingMode, TrackingProfile] = cfg.scheduled_tracking_profiles()
        self._active_mode = TrackingMode.LEGACY_SINGLE_PROFILE
        self._target_mode = TrackingMode.LEGACY_SINGLE_PROFILE
        self._active_mode_since_sec: Optional[float] = None
        self._target_mode_since_sec: Optional[float] = None
        self._active_profile: Optional[TrackingProfile] = None
        self._target_profile: Optional[TrackingProfile] = None
        self._hold_candidate_since_sec: Optional[float] = None
        self._hold_release_since_sec: Optional[float] = None

    def reset(self) -> None:
        self._active_mode = TrackingMode.LEGACY_SINGLE_PROFILE
        self._target_mode = TrackingMode.LEGACY_SINGLE_PROFILE
        self._active_mode_since_sec = None
        self._target_mode_since_sec = None
        self._active_profile = None
        self._target_profile = None
        self._hold_candidate_since_sec = None
        self._hold_release_since_sec = None

    def update(
        self,
        *,
        now_sec: float,
        sample: TrackingInputSample,
        pan_state: TargetLOSState,
        tilt_state: TargetLOSState,
        pan_mount: MountAxisFeedback,
        tilt_mount: MountAxisFeedback,
        tracking_valid: bool,
        tracker_hold: bool,
        diverging: bool,
        manual_override: bool,
    ) -> ScheduledTrackingState:
        scheduler_cfg = self._cfg.tracking_scheduler
        enabled = bool(scheduler_cfg.enabled)
        high_speed_enabled = bool(scheduler_cfg.high_speed_enabled)
        vector_error = math.hypot(float(sample.pan_camera_error_deg), float(sample.tilt_camera_error_deg))
        raw_vector_rate = math.hypot(float(pan_state.rate_deg_s), float(tilt_state.rate_deg_s))
        mount_rate_mag = math.hypot(float(pan_mount.rate_deg_s), float(tilt_mount.rate_deg_s))
        vector_rate = raw_vector_rate
        estimator_spike_limited = False
        if (
            vector_error <= float(scheduler_cfg.static_acquire_error_deg)
            and mount_rate_mag > 0.0
            and raw_vector_rate > (2.0 * mount_rate_mag)
        ):
            # When the target error is already small, prefer live mount motion over
            # estimator spikes for mode scheduling.
            vector_rate = mount_rate_mag
            estimator_spike_limited = True
        vector_accel = math.hypot(float(pan_state.accel_deg_s2), float(tilt_state.accel_deg_s2))
        pan_scale, tilt_scale, pan_participates, tilt_participates = self._vector_scales(
            float(sample.pan_camera_error_deg),
            float(sample.tilt_camera_error_deg),
            vector_error,
        )
        reversal = (not estimator_spike_limited) and (
            self._is_reversal(
                rate_deg_s=float(pan_state.rate_deg_s),
                accel_deg_s2=float(pan_state.accel_deg_s2),
            )
            or self._is_reversal(
                rate_deg_s=float(tilt_state.rate_deg_s),
                accel_deg_s2=float(tilt_state.accel_deg_s2),
            )
        )
        curvature_high = (not estimator_spike_limited) and (
            vector_rate >= float(scheduler_cfg.curvature_min_rate_deg_s)
            and vector_accel >= float(scheduler_cfg.accel_threshold_deg_s2)
        )
        mode, reason = self._classify_mode(
            now_sec=now_sec,
            enabled=enabled,
            tracking_valid=tracking_valid,
            tracker_hold=tracker_hold,
            diverging=diverging,
            manual_override=manual_override,
            vector_error=vector_error,
            vector_rate=vector_rate,
            vector_accel=vector_accel,
            reversal=reversal,
            curvature_high=curvature_high,
            pan_mount=pan_mount,
            tilt_mount=tilt_mount,
        )
        target_profile = self._profile_for_mode(mode, high_speed_enabled=high_speed_enabled)
        active_profile = self._update_active_profile(now_sec=now_sec, mode=mode, profile=target_profile, enabled=enabled)
        log.info(
            "tracking_schedule mode=%s target=%s reason=%s E=%.6f R=%.6f A=%.6f pan_scale=%.6f tilt_scale=%.6f enabled=%s high_speed=%s",
            mode.value,
            target_profile.name,
            reason,
            vector_error,
            vector_rate,
            vector_accel,
            pan_scale,
            tilt_scale,
            enabled,
            high_speed_enabled,
        )
        return ScheduledTrackingState(
            mode=mode,
            active_profile_name=active_profile.name,
            target_profile_name=target_profile.name,
            reason=reason,
            vector_error_deg=float(vector_error),
            vector_rate_deg_s=float(vector_rate),
            vector_accel_deg_s2=float(vector_accel),
            vector_coordination_enabled=bool(active_profile.vector_coordination_enabled),
            max_vector_rate_deg_s=float(active_profile.max_vector_rate_deg_s),
            max_vector_accel_deg_s2=float(active_profile.max_vector_accel_deg_s2),
            max_vector_jerk_deg_s3=float(active_profile.max_vector_jerk_deg_s3),
            pan_vector_scale=float(pan_scale),
            tilt_vector_scale=float(tilt_scale),
            pan_participates=bool(pan_participates),
            tilt_participates=bool(tilt_participates),
            pan_gains=active_profile.axis_gains("PAN"),
            tilt_gains=active_profile.axis_gains("TILT"),
            pan_estimator_params=active_profile.axis_estimator_params(
                "PAN", self._cfg.tracking_estimator.min_dt_sec, self._cfg.tracking_estimator.max_dt_sec
            ),
            tilt_estimator_params=active_profile.axis_estimator_params(
                "TILT", self._cfg.tracking_estimator.min_dt_sec, self._cfg.tracking_estimator.max_dt_sec
            ),
            pan_trajectory_limits=active_profile.axis_trajectory_limits("PAN"),
            tilt_trajectory_limits=active_profile.axis_trajectory_limits("TILT"),
            ff_rate_scale_pan=float(active_profile.ff_rate_scale_pan),
            ff_rate_scale_tilt=float(active_profile.ff_rate_scale_tilt),
            closing_ff_rate_scale=float(active_profile.closing_ff_rate_scale),
            reversal_ff_rate_scale=float(active_profile.reversal_ff_rate_scale),
            min_lead_scale=float(active_profile.min_lead_scale),
            full_lead_error_deg=float(active_profile.full_lead_error_deg),
            closing_lead_scale=float(active_profile.closing_lead_scale),
            center_hold_allowed=bool(active_profile.center_hold_allowed),
            synchronized_dispatch=bool(active_profile.synchronized_dispatch),
            scheduler_enabled=bool(enabled),
            high_speed_enabled=bool(high_speed_enabled),
        )

    def _classify_mode(
        self,
        *,
        now_sec: float,
        enabled: bool,
        tracking_valid: bool,
        tracker_hold: bool,
        diverging: bool,
        manual_override: bool,
        vector_error: float,
        vector_rate: float,
        vector_accel: float,
        reversal: bool,
        curvature_high: bool,
        pan_mount: MountAxisFeedback,
        tilt_mount: MountAxisFeedback,
    ) -> tuple[TrackingMode, str]:
        cfg = self._cfg.tracking_scheduler
        center_hold = self._cfg.tracking_center_hold
        if not enabled:
            return TrackingMode.LEGACY_SINGLE_PROFILE, "scheduler disabled"
        if manual_override:
            return TrackingMode.MANUAL_OVERRIDE, "manual override"
        if diverging:
            return TrackingMode.DIVERGING, "divergence detected"
        if not tracking_valid:
            if tracker_hold:
                return TrackingMode.PREDICT_HOLD, "predict hold"
            return TrackingMode.LOST, "tracking invalid"

        mount_rate_mag = math.hypot(float(pan_mount.rate_deg_s), float(tilt_mount.rate_deg_s))
        static_rate = float(cfg.static_rate_threshold_deg_s)
        deadband = float(cfg.deadband_vector_deg)
        if vector_rate < static_rate and vector_error > float(cfg.static_acquire_error_deg):
            return TrackingMode.STATIC_ACQUIRE, "static acquire"
        if vector_rate < static_rate and vector_error > deadband:
            return TrackingMode.STATIC_SETTLE, "static settle"
        hold_ready = (
            vector_rate < static_rate
            and vector_error <= deadband
            and mount_rate_mag <= float(center_hold.max_mount_rate_deg_s)
        )
        if self._active_mode == TrackingMode.STATIC_HOLD:
            if hold_ready:
                self._hold_release_since_sec = None
                return TrackingMode.STATIC_HOLD, "static hold"
            if self._hold_release_since_sec is None:
                self._hold_release_since_sec = float(now_sec)
            elapsed_ms = (float(now_sec) - float(self._hold_release_since_sec)) * 1000.0
            if elapsed_ms < float(cfg.static_hold_release_dwell_ms):
                return TrackingMode.STATIC_HOLD, "static hold release dwell"
        if hold_ready:
            if self._hold_candidate_since_sec is None:
                self._hold_candidate_since_sec = float(now_sec)
            elapsed_ms = (float(now_sec) - float(self._hold_candidate_since_sec)) * 1000.0
            if elapsed_ms >= float(cfg.static_hold_engage_dwell_ms):
                self._hold_release_since_sec = None
                return TrackingMode.STATIC_HOLD, "static hold engage"
        else:
            self._hold_candidate_since_sec = None
        if vector_rate < static_rate and vector_error > float(cfg.static_acquire_error_deg):
            return TrackingMode.STATIC_ACQUIRE, "static acquire"
        if reversal or curvature_high:
            if self._active_mode == TrackingMode.REVERSAL_CURVED:
                return TrackingMode.REVERSAL_CURVED, "reversal dwell"
            return TrackingMode.REVERSAL_CURVED, "reversal or curvature"
        if self._active_mode == TrackingMode.REVERSAL_CURVED and self._active_mode_since_sec is not None:
            elapsed_ms = (float(now_sec) - float(self._active_mode_since_sec)) * 1000.0
            if elapsed_ms < float(cfg.reversal_dwell_ms):
                return TrackingMode.REVERSAL_CURVED, "reversal min dwell"
        if vector_rate <= 7.0:
            return TrackingMode.DYNAMIC_0_7, "dynamic 0-7"
        if vector_rate <= 15.0:
            return TrackingMode.DYNAMIC_7_15, "dynamic 7-15"
        if vector_rate <= 40.0 and bool(cfg.high_speed_enabled):
            return TrackingMode.DYNAMIC_15_40, "dynamic 15-40"
        if vector_rate > 15.0 and (not bool(cfg.high_speed_enabled)):
            return TrackingMode.SAFE_LIMITED_TRACK, "high speed requested but disabled"
        if vector_rate > 40.0:
            return TrackingMode.SAFE_LIMITED_TRACK, "target rate beyond qualified envelope"
        return TrackingMode.DYNAMIC_7_15, "dynamic fallback"

    def _profile_for_mode(self, mode: TrackingMode, *, high_speed_enabled: bool) -> TrackingProfile:
        if mode == TrackingMode.LEGACY_SINGLE_PROFILE:
            return self._legacy_profile()
        if mode == TrackingMode.PREDICT_HOLD:
            profile = self._profiles[TrackingMode.STATIC_SETTLE]
            return replace(profile, name="predict_hold", mode=TrackingMode.PREDICT_HOLD, center_hold_allowed=False)
        if mode == TrackingMode.LOST:
            profile = self._profiles[TrackingMode.STATIC_HOLD]
            return replace(profile, name="lost", mode=TrackingMode.LOST, center_hold_allowed=False)
        if mode == TrackingMode.DIVERGING:
            profile = self._profiles[TrackingMode.STATIC_HOLD]
            return replace(profile, name="diverging", mode=TrackingMode.DIVERGING, center_hold_allowed=False)
        if mode == TrackingMode.MANUAL_OVERRIDE:
            profile = self._profiles[TrackingMode.STATIC_HOLD]
            return replace(profile, name="manual_override", mode=TrackingMode.MANUAL_OVERRIDE, center_hold_allowed=False)
        if mode == TrackingMode.SAFE_LIMITED_TRACK:
            base = self._profiles[TrackingMode.DYNAMIC_7_15]
            limited_rate = min(float(base.max_pan_rate_deg_s), float(self._cfg.tracking_scheduler.safe_limited_track_rate_deg_s))
            limited_tilt = min(float(base.max_tilt_rate_deg_s), float(self._cfg.tracking_scheduler.safe_limited_track_rate_deg_s))
            return replace(
                base,
                name="safe_limited_track",
                mode=TrackingMode.SAFE_LIMITED_TRACK,
                max_pan_rate_deg_s=limited_rate,
                max_tilt_rate_deg_s=limited_tilt,
                synchronized_dispatch=False,
                center_hold_allowed=False,
            )
        profile = self._profiles.get(mode) or self._legacy_profile()
        if not bool(profile.enabled):
            return replace(
                self._profiles[TrackingMode.DYNAMIC_7_15],
                name="safe_limited_track",
                mode=TrackingMode.SAFE_LIMITED_TRACK,
                center_hold_allowed=False,
                synchronized_dispatch=False,
            )
        if profile.high_speed_requires_enable and not high_speed_enabled:
            return replace(self._profiles[TrackingMode.DYNAMIC_7_15], name="safe_limited_track", mode=TrackingMode.SAFE_LIMITED_TRACK)
        return profile

    def _legacy_profile(self) -> TrackingProfile:
        est = self._cfg.tracking_estimator
        outer = self._cfg.tracking_outer_loop
        traj = self._cfg.tracking_trajectory
        lat = self._cfg.tracking_latency
        return TrackingProfile(
            name="legacy_single_profile",
            mode=TrackingMode.LEGACY_SINGLE_PROFILE,
            enabled=True,
            alpha_pan=float(est.alpha_pan),
            beta_pan=float(est.beta_pan),
            gamma_pan=float(est.gamma_pan),
            alpha_tilt=float(est.alpha_tilt),
            beta_tilt=float(est.beta_tilt),
            gamma_tilt=float(est.gamma_tilt),
            measurement_jump_reject_deg=float(est.measurement_jump_reject_deg),
            kp_pan=float(outer.kp_pan),
            kd_pan=float(outer.kd_pan),
            ki_pan=float(outer.ki_pan),
            kp_tilt=float(outer.kp_tilt),
            kd_tilt=float(outer.kd_tilt),
            ki_tilt=float(outer.ki_tilt),
            integral_limit_deg=float(outer.integral_limit_deg),
            disable_integral_on_saturation=bool(outer.disable_integral_on_saturation),
            ff_rate_scale_pan=float(outer.ff_rate_scale_pan),
            ff_rate_scale_tilt=float(outer.ff_rate_scale_tilt),
            closing_ff_rate_scale=float(outer.closing_ff_rate_scale),
            reversal_ff_rate_scale=float(outer.reversal_ff_rate_scale),
            max_pan_rate_deg_s=float(traj.max_pan_rate_deg_s),
            max_pan_accel_deg_s2=float(traj.max_pan_accel_deg_s2),
            max_pan_jerk_deg_s3=float(traj.max_pan_jerk_deg_s3),
            max_tilt_rate_deg_s=float(traj.max_tilt_rate_deg_s),
            max_tilt_accel_deg_s2=float(traj.max_tilt_accel_deg_s2),
            max_tilt_jerk_deg_s3=float(traj.max_tilt_jerk_deg_s3),
            max_following_error_deg=float(traj.max_following_error_deg),
            vector_coordination_enabled=False,
            max_vector_rate_deg_s=float(traj.max_pan_rate_deg_s),
            max_vector_accel_deg_s2=float(traj.max_pan_accel_deg_s2),
            max_vector_jerk_deg_s3=float(traj.max_pan_jerk_deg_s3),
            synchronized_dispatch=False,
            min_lead_scale=float(lat.min_lead_scale),
            full_lead_error_deg=float(lat.full_lead_error_deg),
            closing_lead_scale=float(lat.closing_lead_scale),
            center_hold_allowed=True,
            profile_scale=1.0,
            jerk_scale=1.0,
        )

    def _update_active_profile(
        self,
        *,
        now_sec: float,
        mode: TrackingMode,
        profile: TrackingProfile,
        enabled: bool,
    ) -> TrackingProfile:
        blend_time = max(0.0, float(self._cfg.tracking_scheduler.blend_time_sec))
        if self._active_profile is None:
            self._active_mode = mode
            self._target_mode = mode
            self._active_mode_since_sec = float(now_sec)
            self._target_mode_since_sec = float(now_sec)
            self._active_profile = profile
            self._target_profile = profile
            return profile
        if mode != self._target_mode:
            self._target_mode = mode
            self._target_profile = profile
            self._target_mode_since_sec = float(now_sec)
        elif self._target_profile is not profile:
            self._target_profile = profile
        immediate_mode = mode in {
            TrackingMode.LOST,
            TrackingMode.PREDICT_HOLD,
            TrackingMode.DIVERGING,
            TrackingMode.MANUAL_OVERRIDE,
            TrackingMode.SAFE_LIMITED_TRACK,
        }
        if (not enabled) or blend_time <= 1e-6 or immediate_mode:
            self._active_mode = mode
            self._active_mode_since_sec = float(now_sec)
            self._active_profile = profile
            return profile
        dwell_elapsed = max(0.0, float(now_sec) - float(self._target_mode_since_sec or now_sec))
        dwell_latched_mode = mode in {TrackingMode.STATIC_SETTLE, TrackingMode.STATIC_HOLD}
        if dwell_latched_mode and self._active_mode != mode and dwell_elapsed < blend_time:
            alpha = _clamp(dwell_elapsed / blend_time, 0.0, 1.0)
            blended = blend_profiles(self._active_profile, profile, alpha)
            return replace(
                blended,
                enabled=profile.enabled,
                vector_coordination_enabled=self._active_profile.vector_coordination_enabled,
                synchronized_dispatch=self._active_profile.synchronized_dispatch,
                center_hold_allowed=self._active_profile.center_hold_allowed,
                disable_integral_on_saturation=self._active_profile.disable_integral_on_saturation,
                high_speed_requires_enable=profile.high_speed_requires_enable,
                name=profile.name,
                mode=mode,
            )
        if self._active_mode != mode:
            self._active_mode = mode
            self._active_mode_since_sec = float(now_sec)
        blend_elapsed = max(0.0, float(now_sec) - float(self._active_mode_since_sec or now_sec))
        alpha = _clamp(blend_elapsed / blend_time, 0.0, 1.0)
        blended = blend_profiles(self._active_profile, profile, alpha)
        if alpha >= 1.0:
            self._active_profile = profile
            return profile
        self._active_profile = replace(
            blended,
            enabled=profile.enabled,
            vector_coordination_enabled=profile.vector_coordination_enabled,
            synchronized_dispatch=profile.synchronized_dispatch,
            center_hold_allowed=profile.center_hold_allowed,
            disable_integral_on_saturation=profile.disable_integral_on_saturation,
            high_speed_requires_enable=profile.high_speed_requires_enable,
            name=profile.name,
            mode=mode,
        )
        return self._active_profile

    def _is_reversal(self, *, rate_deg_s: float, accel_deg_s2: float) -> bool:
        scheduler_cfg = self._cfg.tracking_scheduler
        rate = float(rate_deg_s)
        accel = float(accel_deg_s2)
        return (
            abs(rate) >= float(scheduler_cfg.reversal_min_rate_deg_s)
            and abs(accel) >= float(scheduler_cfg.reversal_min_accel_deg_s2)
            and (rate * accel) < 0.0
        )

    def _vector_scales(
        self, pan_error_deg: float, tilt_error_deg: float, vector_error_deg: float
    ) -> tuple[float, float, bool, bool]:
        scheduler_cfg = self._cfg.tracking_scheduler
        min_axis_error = max(0.0, float(scheduler_cfg.min_vector_axis_error_deg))
        pan_participates = abs(float(pan_error_deg)) > min_axis_error
        tilt_participates = abs(float(tilt_error_deg)) > min_axis_error
        if vector_error_deg <= 1e-9 or (not pan_participates and not tilt_participates):
            return 0.0, 0.0, pan_participates, tilt_participates
        pan_scale = abs(float(pan_error_deg)) / float(vector_error_deg) if pan_participates else 0.0
        tilt_scale = abs(float(tilt_error_deg)) / float(vector_error_deg) if tilt_participates else 0.0
        min_axis_scale = max(0.0, float(scheduler_cfg.min_vector_axis_scale))
        if pan_participates:
            pan_scale = max(pan_scale, min_axis_scale)
        if tilt_participates:
            tilt_scale = max(tilt_scale, min_axis_scale)
        return pan_scale, tilt_scale, pan_participates, tilt_participates
