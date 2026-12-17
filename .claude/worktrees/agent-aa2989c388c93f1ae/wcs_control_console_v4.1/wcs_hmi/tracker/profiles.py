from __future__ import annotations

"""Legacy adaptive tracker profiles.

This module is intentionally bypassed by the automatic tracking runtime. The new
tracking architecture estimates inertial LOS from mount feedback plus camera
angular error and does not switch feed-forward profiles by target speed.
"""

from collections import deque
from dataclasses import dataclass, field
from types import SimpleNamespace
from typing import Deque, Optional

from wcs_hmi.config import (
    AppConfig,
    DriveSection,
    TrackerAdaptiveDriveSection,
    TrackerControlSection,
    TrackerMotionProfileSection,
    TrackerProfileSelectionSection,
)


PROFILE_NAMES = ("crawl", "creep", "static", "wobble", "medium", "medium_fast", "fast", "very_fast")
PURSUIT_MODE_TRACK_ONLY = "TRACK_ONLY"
PURSUIT_MODE_TRACK_AND_SLEW = "TRACK_AND_SLEW"


@dataclass
class PursuitAxisSnapshot:
    error_deg: float = 0.0
    error_rate_deg_s: float = 0.0
    own_velocity_deg_s: float = 0.0
    closing_rate_deg_s: float = 0.0
    target_motion_deg_s: float = 0.0
    stop_angle_deg: float = 0.0
    sign_flips: int = 0
    regime: str = "UNKNOWN"
    reason: str = ""


@dataclass
class PursuitSnapshot:
    mode: str = PURSUIT_MODE_TRACK_ONLY
    pan: PursuitAxisSnapshot = field(default_factory=PursuitAxisSnapshot)
    tilt: PursuitAxisSnapshot = field(default_factory=PursuitAxisSnapshot)
    reason: str = ""


@dataclass
class EffectiveTrackerProfile:
    name: str
    drive_pan: DriveSection
    drive_tilt: DriveSection
    tracker_control: TrackerControlSection
    tracker_adaptive_drive: TrackerAdaptiveDriveSection

    def tracker_config_view(self, tracker_telemetry: object) -> object:
        return SimpleNamespace(
            tracker_control=self.tracker_control,
            tracker_telemetry=tracker_telemetry,
        )


class TrackerProfileController:
    def __init__(self, cfg: AppConfig) -> None:
        self._flip_history: dict[str, Deque[tuple[int, int]]] = {"PAN": deque(), "TILT": deque()}
        self._last_pan_error: Optional[float] = None
        self._last_tilt_error: Optional[float] = None
        self._last_error_ms: Optional[int] = None
        self._last_sample_token: object = None
        self._static_candidate_since_ms: int = 0
        self._static_candidate_count: int = 0
        self._last_classified_profile = "medium"
        self._last_snapshot = PursuitSnapshot()
        self._current_profile = "medium"
        self._target_profile = "medium"
        self._pending_profile = "medium"
        self._blend_from_profile = "medium"
        self._blend_start_ms = 0
        self._target_since_ms = 0
        self._profile_initialized = False
        self.reload_config(cfg)

    def reload_config(self, cfg: AppConfig) -> None:
        self._cfg = cfg
        self._selection: TrackerProfileSelectionSection = cfg.tracker_profile_selection
        manual = self._normalize_name(self._selection.manual_profile)
        if self._selection.mode == "manual":
            self._current_profile = manual
            self._target_profile = manual
            self._pending_profile = manual
            self._blend_from_profile = manual
            self._profile_initialized = True
            self._static_candidate_since_ms = 0
            self._static_candidate_count = 0
        elif self._current_profile not in PROFILE_NAMES:
            self._current_profile = "medium"
            self._target_profile = "medium"
            self._pending_profile = "medium"
            self._blend_from_profile = "medium"
            self._profile_initialized = False
            self._static_candidate_since_ms = 0
            self._static_candidate_count = 0

    @property
    def selected_profile(self) -> str:
        return self._target_profile

    @property
    def active_profile(self) -> str:
        return self._current_profile

    @property
    def last_snapshot(self) -> PursuitSnapshot:
        return self._last_snapshot

    def effective_profile(
        self,
        now_ms: int,
        tracker_state: object,
        *,
        pan_state: object | None = None,
        tilt_state: object | None = None,
        tracker_enabled: bool = False,
        tracker_motion_active: bool = False,
    ) -> EffectiveTrackerProfile:
        requested = self._requested_profile(
            now_ms,
            tracker_state,
            pan_state=pan_state,
            tilt_state=tilt_state,
            tracker_enabled=tracker_enabled,
            tracker_motion_active=tracker_motion_active,
        )
        self._advance_target(now_ms, requested)
        blend = self._blend_ratio(now_ms)
        if blend >= 1.0:
            self._current_profile = self._target_profile
        from_profile = self._profile_section(self._blend_from_profile)
        to_profile = self._profile_section(self._target_profile)
        return EffectiveTrackerProfile(
            name=self._target_profile if blend > 0.5 else self._blend_from_profile,
            drive_pan=_blend_drive(self._cfg.drive_pan, from_profile, to_profile, axis="pan", blend=blend),
            drive_tilt=_blend_drive(self._cfg.drive_tilt, from_profile, to_profile, axis="tilt", blend=blend),
            tracker_control=_blend_tracker_control(from_profile.tracker_control, to_profile.tracker_control, blend),
            tracker_adaptive_drive=_blend_tracker_adaptive(
                from_profile.tracker_adaptive_drive,
                to_profile.tracker_adaptive_drive,
                blend,
            ),
        )

    def _requested_profile(
        self,
        now_ms: int,
        tracker_state: object,
        *,
        pan_state: object | None,
        tilt_state: object | None,
        tracker_enabled: bool,
        tracker_motion_active: bool,
    ) -> str:
        mode = str(self._selection.mode or "auto").strip().lower()
        if mode == "manual":
            self._last_snapshot = PursuitSnapshot(
                mode=PURSUIT_MODE_TRACK_AND_SLEW if tracker_motion_active else PURSUIT_MODE_TRACK_ONLY,
                reason="manual profile override",
            )
            return self._normalize_name(self._selection.manual_profile)

        pan_error = _safe_float(getattr(tracker_state, "tracker_pan_offset_deg", None))
        tilt_error = _safe_float(getattr(tracker_state, "tracker_tilt_offset_deg", None))
        if bool(getattr(tracker_state, "stale", False)) or pan_error is None or tilt_error is None:
            self._last_snapshot = PursuitSnapshot(reason="tracker stale or invalid offsets")
            return self._target_profile

        sample_token = self._sample_token(tracker_state)
        if self._last_sample_token is not None and sample_token == self._last_sample_token:
            return self._last_classified_profile

        error_mag = max(abs(pan_error), abs(tilt_error))
        has_velocity_sample = False
        sample_time_ms = self._sample_time_ms(now_ms, tracker_state)
        if self._last_pan_error is not None and self._last_error_ms is not None:
            dt_ms = max(1, int(sample_time_ms) - int(self._last_error_ms))
            pan_error_speed = (pan_error - self._last_pan_error) / (dt_ms / 1000.0)
            tilt_error_speed = 0.0
            if self._last_tilt_error is not None:
                tilt_error_speed = (tilt_error - self._last_tilt_error) / (dt_ms / 1000.0)
            has_velocity_sample = True
            self._note_sign_flip("PAN", int(sample_time_ms), self._last_pan_error, pan_error)
            if self._last_tilt_error is not None:
                self._note_sign_flip("TILT", int(sample_time_ms), self._last_tilt_error, tilt_error)
        self._last_pan_error = pan_error
        self._last_tilt_error = tilt_error
        self._last_error_ms = int(sample_time_ms)
        self._last_sample_token = sample_token

        window_ms = max(250, int(self._selection.wobble_sign_flip_window_ms))
        pan_sign_flips = self._prune_and_count_flips("PAN", int(sample_time_ms), window_ms)
        tilt_sign_flips = self._prune_and_count_flips("TILT", int(sample_time_ms), window_ms)

        static_speed = max(0.01, float(self._selection.static_speed_deg_s))
        static_hold_speed = max(0.01, static_speed * 0.35)
        crawl_speed = max(static_hold_speed, float(self._selection.crawl_speed_deg_s))
        creep_speed = max(crawl_speed, float(self._selection.creep_speed_deg_s))
        wobble_speed = max(creep_speed, float(self._selection.wobble_speed_deg_s))
        medium_speed = max(wobble_speed, float(self._selection.medium_speed_deg_s))
        medium_fast_speed = max(medium_speed, float(self._selection.medium_fast_speed_deg_s))
        fast_speed = max(medium_fast_speed, float(self._selection.fast_speed_deg_s))
        very_fast_speed = max(fast_speed, float(self._selection.very_fast_speed_deg_s))
        static_error = max(0.01, float(self._selection.static_error_deg))
        medium_error = max(static_error, float(self._selection.medium_error_deg))
        medium_fast_error = max(medium_error, float(self._selection.medium_fast_error_deg))
        fast_error = max(medium_fast_error, float(self._selection.fast_error_deg))
        very_fast_error = max(fast_error, float(self._selection.very_fast_error_deg))
        wobble_flip_count = max(1, int(self._selection.wobble_sign_flip_count))
        static_stability_ms = max(200, int(self._selection.static_stability_ms))

        if not has_velocity_sample:
            self._static_candidate_since_ms = int(sample_time_ms) if error_mag <= static_error else 0
            self._static_candidate_count = 1 if error_mag <= static_error else 0
            # The first valid sample has no rate-of-change context yet. Be
            # conservative here so a static but off-center target does not
            # start in an aggressive chase profile.
            if error_mag >= medium_error:
                self._static_candidate_since_ms = 0
                self._static_candidate_count = 0
                self._last_classified_profile = "medium"
                self._last_snapshot = PursuitSnapshot(
                    mode=PURSUIT_MODE_TRACK_ONLY,
                    pan=PursuitAxisSnapshot(error_deg=float(pan_error)),
                    tilt=PursuitAxisSnapshot(error_deg=float(tilt_error)),
                    reason="first sample conservative medium",
                )
                return "medium"
            self._last_classified_profile = "static"
            self._last_snapshot = PursuitSnapshot(
                mode=PURSUIT_MODE_TRACK_ONLY,
                pan=PursuitAxisSnapshot(error_deg=float(pan_error)),
                tilt=PursuitAxisSnapshot(error_deg=float(tilt_error)),
                reason="first sample static",
            )
            return "static"
        pursuit_mode = (
            PURSUIT_MODE_TRACK_AND_SLEW
            if bool(tracker_enabled) and bool(tracker_motion_active)
            else PURSUIT_MODE_TRACK_ONLY
        )
        pan_snapshot = self._evaluate_axis(
            axis_name="PAN",
            error_deg=float(pan_error),
            error_rate_deg_s=float(pan_error_speed),
            own_velocity_deg_s=_safe_float(getattr(pan_state, "feedback_velocity_deg_s", None)) or 0.0,
            sign_flips=pan_sign_flips,
            pursuit_mode=pursuit_mode,
            static_speed=static_speed,
            static_hold_speed=static_hold_speed,
            crawl_speed=crawl_speed,
            creep_speed=creep_speed,
            medium_speed=medium_speed,
            medium_fast_speed=medium_fast_speed,
            fast_speed=fast_speed,
            very_fast_speed=very_fast_speed,
            static_error=static_error,
            medium_error=medium_error,
            medium_fast_error=medium_fast_error,
            fast_error=fast_error,
            very_fast_error=very_fast_error,
            wobble_flip_count=wobble_flip_count,
        )
        tilt_snapshot = self._evaluate_axis(
            axis_name="TILT",
            error_deg=float(tilt_error),
            error_rate_deg_s=float(tilt_error_speed),
            own_velocity_deg_s=_safe_float(getattr(tilt_state, "feedback_velocity_deg_s", None)) or 0.0,
            sign_flips=tilt_sign_flips,
            pursuit_mode=pursuit_mode,
            static_speed=static_speed,
            static_hold_speed=static_hold_speed,
            crawl_speed=crawl_speed,
            creep_speed=creep_speed,
            medium_speed=medium_speed,
            medium_fast_speed=medium_fast_speed,
            fast_speed=fast_speed,
            very_fast_speed=very_fast_speed,
            static_error=static_error,
            medium_error=medium_error,
            medium_fast_error=medium_fast_error,
            fast_error=fast_error,
            very_fast_error=very_fast_error,
            wobble_flip_count=wobble_flip_count,
        )
        requested = self._select_profile_from_pursuit(
            pursuit_mode,
            pan_snapshot,
            tilt_snapshot,
            sample_time_ms=int(sample_time_ms),
            static_error=static_error,
            static_stability_ms=static_stability_ms,
            medium_fast_speed=medium_fast_speed,
            fast_speed=fast_speed,
        )
        self._last_snapshot = PursuitSnapshot(
            mode=pursuit_mode,
            pan=pan_snapshot,
            tilt=tilt_snapshot,
            reason=f"{pan_snapshot.regime}/{tilt_snapshot.regime} -> {requested}",
        )
        self._last_classified_profile = requested
        return requested

    def _evaluate_axis(
        self,
        *,
        axis_name: str,
        error_deg: float,
        error_rate_deg_s: float,
        own_velocity_deg_s: float,
        sign_flips: int,
        pursuit_mode: str,
        static_speed: float,
        static_hold_speed: float,
        crawl_speed: float,
        creep_speed: float,
        medium_speed: float,
        medium_fast_speed: float,
        fast_speed: float,
        very_fast_speed: float,
        static_error: float,
        medium_error: float,
        medium_fast_error: float,
        fast_error: float,
        very_fast_error: float,
        wobble_flip_count: int,
    ) -> PursuitAxisSnapshot:
        error_mag = abs(float(error_deg))
        own_mag = abs(float(own_velocity_deg_s))
        relative_speed = abs(float(error_rate_deg_s))
        closing_rate = -(_sign_nonzero(error_deg) * float(error_rate_deg_s))
        target_motion = abs(float(error_rate_deg_s) + float(own_velocity_deg_s))
        stop_angle = 0.0
        if own_mag > 0.0:
            stop_angle = (own_mag * own_mag) / max(0.1, fast_speed * 2.0)
        near_center = error_mag <= max(static_error * 1.5, 0.10)
        static_target_hint = target_motion <= max(static_speed * 1.5, 0.20)
        overshoot_risk = near_center and own_mag > max(creep_speed, (error_mag * 4.0)) and closing_rate > 0.0
        lagging = closing_rate <= 0.0 or (error_mag > medium_error and closing_rate < max(0.10, target_motion * 0.25))

        if sign_flips >= wobble_flip_count and near_center and static_target_hint and own_mag >= max(crawl_speed, 0.15):
            return PursuitAxisSnapshot(
                error_deg=error_deg,
                error_rate_deg_s=error_rate_deg_s,
                own_velocity_deg_s=own_velocity_deg_s,
                closing_rate_deg_s=closing_rate,
                target_motion_deg_s=target_motion,
                stop_angle_deg=stop_angle,
                sign_flips=sign_flips,
                regime="WOBBLE_CONTROL",
                reason=f"{axis_name} static-target loop oscillation",
            )
        if sign_flips >= wobble_flip_count and target_motion > wobble_flip_count * static_speed:
            return PursuitAxisSnapshot(
                error_deg=error_deg,
                error_rate_deg_s=error_rate_deg_s,
                own_velocity_deg_s=own_velocity_deg_s,
                closing_rate_deg_s=closing_rate,
                target_motion_deg_s=target_motion,
                stop_angle_deg=stop_angle,
                sign_flips=sign_flips,
                regime="WOBBLE_INPUT",
                reason=f"{axis_name} oscillatory tracker input",
            )
        if pursuit_mode == PURSUIT_MODE_TRACK_AND_SLEW and overshoot_risk:
            return PursuitAxisSnapshot(
                error_deg=error_deg,
                error_rate_deg_s=error_rate_deg_s,
                own_velocity_deg_s=own_velocity_deg_s,
                closing_rate_deg_s=closing_rate,
                target_motion_deg_s=target_motion,
                stop_angle_deg=stop_angle,
                sign_flips=sign_flips,
                regime="BRAKE",
                reason=f"{axis_name} overshoot risk",
            )
        if error_mag <= static_error and relative_speed <= static_hold_speed and target_motion <= max(static_speed, 0.20):
            return PursuitAxisSnapshot(
                error_deg=error_deg,
                error_rate_deg_s=error_rate_deg_s,
                own_velocity_deg_s=own_velocity_deg_s,
                closing_rate_deg_s=closing_rate,
                target_motion_deg_s=target_motion,
                stop_angle_deg=stop_angle,
                sign_flips=sign_flips,
                regime="HOLD",
                reason=f"{axis_name} stable inside hold band",
            )
        if pursuit_mode == PURSUIT_MODE_TRACK_ONLY and target_motion <= max(static_speed * 2.0, 0.30):
            if error_mag >= fast_error:
                return PursuitAxisSnapshot(
                    error_deg=error_deg,
                    error_rate_deg_s=error_rate_deg_s,
                    own_velocity_deg_s=own_velocity_deg_s,
                    closing_rate_deg_s=closing_rate,
                    target_motion_deg_s=target_motion,
                    stop_angle_deg=stop_angle,
                    sign_flips=sign_flips,
                    regime="OBSERVE_LARGE",
                    reason=f"{axis_name} large static offset while not slewing",
                )
            if error_mag >= medium_fast_error:
                return PursuitAxisSnapshot(
                    error_deg=error_deg,
                    error_rate_deg_s=error_rate_deg_s,
                    own_velocity_deg_s=own_velocity_deg_s,
                    closing_rate_deg_s=closing_rate,
                    target_motion_deg_s=target_motion,
                    stop_angle_deg=stop_angle,
                    sign_flips=sign_flips,
                    regime="OBSERVE",
                    reason=f"{axis_name} moderate static offset while not slewing",
                )
        if pursuit_mode == PURSUIT_MODE_TRACK_AND_SLEW:
            if error_mag >= fast_error and (lagging or own_mag < max(0.10, target_motion * 0.60)):
                regime = "CATCH_UP_SEVERE" if error_mag >= very_fast_error or relative_speed >= very_fast_speed else "CATCH_UP"
                return PursuitAxisSnapshot(
                    error_deg=error_deg,
                    error_rate_deg_s=error_rate_deg_s,
                    own_velocity_deg_s=own_velocity_deg_s,
                    closing_rate_deg_s=closing_rate,
                    target_motion_deg_s=target_motion,
                    stop_angle_deg=stop_angle,
                    sign_flips=sign_flips,
                    regime=regime,
                    reason=f"{axis_name} slewing but falling behind",
                )
            if error_mag >= medium_fast_error and lagging:
                return PursuitAxisSnapshot(
                    error_deg=error_deg,
                    error_rate_deg_s=error_rate_deg_s,
                    own_velocity_deg_s=own_velocity_deg_s,
                    closing_rate_deg_s=closing_rate,
                    target_motion_deg_s=target_motion,
                    stop_angle_deg=stop_angle,
                    sign_flips=sign_flips,
                    regime="ACQUIRE",
                    reason=f"{axis_name} acquiring stronger closure",
                )
            if closing_rate > 0.0:
                return PursuitAxisSnapshot(
                    error_deg=error_deg,
                    error_rate_deg_s=error_rate_deg_s,
                    own_velocity_deg_s=own_velocity_deg_s,
                    closing_rate_deg_s=closing_rate,
                    target_motion_deg_s=target_motion,
                    stop_angle_deg=stop_angle,
                    sign_flips=sign_flips,
                    regime="MATCH",
                    reason=f"{axis_name} healthy pursuit closure",
                )
        if error_mag >= very_fast_error or relative_speed >= very_fast_speed:
            regime = "CATCH_UP_SEVERE" if pursuit_mode == PURSUIT_MODE_TRACK_AND_SLEW else "ACQUIRE_SEVERE"
        elif error_mag >= fast_error or relative_speed >= fast_speed:
            regime = "CATCH_UP" if pursuit_mode == PURSUIT_MODE_TRACK_AND_SLEW else "ACQUIRE_FAST"
        elif error_mag >= medium_fast_error or relative_speed >= medium_fast_speed:
            regime = "ACQUIRE"
        elif error_mag >= medium_error or relative_speed >= medium_speed:
            regime = "MATCH"
        elif relative_speed <= crawl_speed:
            regime = "SETTLE"
        else:
            regime = "OBSERVE"
        return PursuitAxisSnapshot(
            error_deg=error_deg,
            error_rate_deg_s=error_rate_deg_s,
            own_velocity_deg_s=own_velocity_deg_s,
            closing_rate_deg_s=closing_rate,
            target_motion_deg_s=target_motion,
            stop_angle_deg=stop_angle,
            sign_flips=sign_flips,
            regime=regime,
            reason=f"{axis_name} regime by pursuit demand",
        )

    def _select_profile_from_pursuit(
        self,
        pursuit_mode: str,
        pan: PursuitAxisSnapshot,
        tilt: PursuitAxisSnapshot,
        *,
        sample_time_ms: int,
        static_error: float,
        static_stability_ms: int,
        medium_fast_speed: float,
        fast_speed: float,
    ) -> str:
        regimes = {pan.regime, tilt.regime}
        error_mag = max(abs(pan.error_deg), abs(tilt.error_deg))
        target_motion_peak = max(
            abs(pan.target_motion_deg_s),
            abs(tilt.target_motion_deg_s),
            abs(pan.error_rate_deg_s),
            abs(tilt.error_rate_deg_s),
        )
        if "WOBBLE_CONTROL" in regimes:
            self._static_candidate_since_ms = 0
            self._static_candidate_count = 0
            return "wobble"
        if "WOBBLE_INPUT" in regimes:
            self._static_candidate_since_ms = 0
            self._static_candidate_count = 0
            return "creep"
        if "BRAKE" in regimes:
            self._static_candidate_since_ms = 0
            self._static_candidate_count = 0
            return "crawl" if error_mag <= static_error * 1.5 else "creep"
        if "CATCH_UP_SEVERE" in regimes or "ACQUIRE_SEVERE" in regimes:
            self._static_candidate_since_ms = 0
            self._static_candidate_count = 0
            return "very_fast"
        if "CATCH_UP" in regimes or "ACQUIRE_FAST" in regimes:
            self._static_candidate_since_ms = 0
            self._static_candidate_count = 0
            return "fast"
        if "OBSERVE_LARGE" in regimes:
            self._static_candidate_since_ms = 0
            self._static_candidate_count = 0
            return "medium"
        if "ACQUIRE" in regimes:
            self._static_candidate_since_ms = 0
            self._static_candidate_count = 0
            if pursuit_mode == PURSUIT_MODE_TRACK_ONLY:
                return "fast" if target_motion_peak >= fast_speed else "medium_fast"
            return "medium_fast" if pursuit_mode == PURSUIT_MODE_TRACK_AND_SLEW else "medium"
        if regimes <= {"MATCH"}:
            self._static_candidate_since_ms = 0
            self._static_candidate_count = 0
            return "medium"
        if regimes <= {"HOLD"}:
            if self._static_candidate_since_ms <= 0:
                self._static_candidate_since_ms = int(sample_time_ms)
                self._static_candidate_count = 1
            else:
                self._static_candidate_count += 1
            if self._static_candidate_count >= 3 and (int(sample_time_ms) - int(self._static_candidate_since_ms)) >= static_stability_ms:
                return "static"
            return "crawl"
        if regimes <= {"HOLD", "SETTLE", "OBSERVE"}:
            if error_mag <= static_error:
                if self._static_candidate_since_ms <= 0:
                    self._static_candidate_since_ms = int(sample_time_ms)
                    self._static_candidate_count = 1
                else:
                    self._static_candidate_count += 1
                if self._static_candidate_count >= 3 and (int(sample_time_ms) - int(self._static_candidate_since_ms)) >= static_stability_ms:
                    return "static"
            else:
                self._static_candidate_since_ms = 0
                self._static_candidate_count = 0
            return "crawl" if "SETTLE" in regimes else "creep"
        self._static_candidate_since_ms = 0
        self._static_candidate_count = 0
        return "medium"

    def _note_sign_flip(self, axis_name: str, now_ms: int, prev_error: float, cur_error: float) -> None:
        prev_sign = _sign_with_deadband(prev_error, 0.05)
        cur_sign = _sign_with_deadband(cur_error, 0.05)
        if prev_sign != 0 and cur_sign != 0 and prev_sign != cur_sign:
            self._flip_history[str(axis_name)].append((int(now_ms), cur_sign))

    def _prune_and_count_flips(self, axis_name: str, now_ms: int, window_ms: int) -> int:
        history = self._flip_history[str(axis_name)]
        while history and (int(now_ms) - int(history[0][0])) > window_ms:
            history.popleft()
        return len(history)

    def _advance_target(self, now_ms: int, requested: str) -> None:
        requested = self._normalize_name(requested)
        dwell_ms = max(0, int(self._selection.dwell_ms))
        if not self._profile_initialized:
            self._current_profile = requested
            self._target_profile = requested
            self._pending_profile = requested
            self._blend_from_profile = requested
            self._blend_start_ms = int(now_ms)
            self._target_since_ms = int(now_ms)
            self._profile_initialized = True
            return
        if requested == self._target_profile:
            self._pending_profile = requested
            self._target_since_ms = int(now_ms)
            if self._blend_ratio(now_ms) >= 1.0:
                self._current_profile = self._target_profile
            return

        if dwell_ms <= 0:
            self._blend_from_profile = self._current_profile
            self._target_profile = requested
            self._pending_profile = requested
            self._blend_start_ms = int(now_ms)
            self._target_since_ms = int(now_ms)
            return

        if requested != self._pending_profile or self._target_since_ms <= 0:
            self._pending_profile = requested
            self._target_since_ms = int(now_ms)
            return

        if (int(now_ms) - int(self._target_since_ms)) >= dwell_ms:
            stepped_requested = self._step_profile_toward(self._current_profile, requested)
            self._blend_from_profile = self._current_profile
            self._target_profile = stepped_requested
            self._pending_profile = requested
            self._blend_start_ms = int(now_ms)
            self._target_since_ms = int(now_ms)

    def _blend_ratio(self, now_ms: int) -> float:
        blend_ms = max(0, int(self._selection.blend_ms))
        if self._blend_from_profile == self._target_profile or blend_ms <= 0:
            return 1.0
        return _clamp01((int(now_ms) - int(self._blend_start_ms)) / float(blend_ms))

    def _profile_section(self, name: str) -> TrackerMotionProfileSection:
        return getattr(self._cfg.tracker_profiles, self._normalize_name(name))

    @staticmethod
    def _step_profile_toward(current: str, requested: str) -> str:
        current_name = TrackerProfileController._normalize_name(current)
        requested_name = TrackerProfileController._normalize_name(requested)
        if current_name == requested_name:
            return requested_name
        current_idx = PROFILE_NAMES.index(current_name)
        requested_idx = PROFILE_NAMES.index(requested_name)
        if requested_idx > current_idx:
            return PROFILE_NAMES[current_idx + 1]
        return PROFILE_NAMES[current_idx - 1]

    @staticmethod
    def _normalize_name(name: str) -> str:
        raw = str(name or "").strip().lower()
        return raw if raw in PROFILE_NAMES else "medium"

    @staticmethod
    def _sample_token(tracker_state: object) -> object:
        frame_id = getattr(tracker_state, "tracker_frame_id", None)
        if frame_id is not None:
            return ("frame", int(frame_id))
        seq = getattr(tracker_state, "seq", None)
        if seq is not None:
            return ("seq", int(seq))
        last_rx = getattr(tracker_state, "last_rx_time_ms", None)
        if last_rx is not None:
            return (
                "rx",
                int(last_rx),
                _safe_float(getattr(tracker_state, "tracker_pan_offset_deg", None)),
                _safe_float(getattr(tracker_state, "tracker_tilt_offset_deg", None)),
            )
        return (
            "offsets",
            _safe_float(getattr(tracker_state, "tracker_pan_offset_deg", None)),
            _safe_float(getattr(tracker_state, "tracker_tilt_offset_deg", None)),
        )

    @staticmethod
    def _sample_time_ms(now_ms: int, tracker_state: object) -> int:
        last_rx = getattr(tracker_state, "last_rx_time_ms", None)
        if last_rx is not None:
            last_rx_ms = int(last_rx)
            return max(int(now_ms), last_rx_ms)
        return int(now_ms)


def _blend_drive(base: DriveSection, start: TrackerMotionProfileSection, end: TrackerMotionProfileSection, *, axis: str, blend: float) -> DriveSection:
    prefix = f"drive_{axis}_"
    return DriveSection(
        min_deg=float(base.min_deg),
        max_deg=float(base.max_deg),
        step_deg=float(base.step_deg),
        zero_offset_deg=float(base.zero_offset_deg),
        velocity=_lerp(float(getattr(start, prefix + "velocity")), float(getattr(end, prefix + "velocity")), blend),
        accel=_lerp(float(getattr(start, prefix + "accel")), float(getattr(end, prefix + "accel")), blend),
        decel=_lerp(float(getattr(start, prefix + "decel")), float(getattr(end, prefix + "decel")), blend),
    )


def _blend_tracker_control(start: TrackerControlSection, end: TrackerControlSection, blend: float) -> TrackerControlSection:
    return TrackerControlSection(
        deadband_pan_deg=_lerp(start.deadband_pan_deg, end.deadband_pan_deg, blend),
        deadband_tilt_deg=_lerp(start.deadband_tilt_deg, end.deadband_tilt_deg, blend),
        release_deadband_pan_deg=_lerp(start.release_deadband_pan_deg, end.release_deadband_pan_deg, blend),
        release_deadband_tilt_deg=_lerp(start.release_deadband_tilt_deg, end.release_deadband_tilt_deg, blend),
        min_command_delta_deg=_lerp(start.min_command_delta_deg, end.min_command_delta_deg, blend),
        min_feedback_delta_deg=_lerp(start.min_feedback_delta_deg, end.min_feedback_delta_deg, blend),
        feedback_timeout_ms=int(round(_lerp(start.feedback_timeout_ms, end.feedback_timeout_ms, blend))),
        max_step_pan_deg=_lerp(start.max_step_pan_deg, end.max_step_pan_deg, blend),
        max_step_tilt_deg=_lerp(start.max_step_tilt_deg, end.max_step_tilt_deg, blend),
        max_rate_pan_deg_s=_lerp(start.max_rate_pan_deg_s, end.max_rate_pan_deg_s, blend),
        max_rate_tilt_deg_s=_lerp(start.max_rate_tilt_deg_s, end.max_rate_tilt_deg_s, blend),
        ff_gain_pan=_lerp(start.ff_gain_pan, end.ff_gain_pan, blend),
        ff_gain_tilt=_lerp(start.ff_gain_tilt, end.ff_gain_tilt, blend),
        velocity_filter_alpha=_lerp(start.velocity_filter_alpha, end.velocity_filter_alpha, blend),
        error_filter_alpha=_lerp(start.error_filter_alpha, end.error_filter_alpha, blend),
        prediction_lookahead_ms=int(round(_lerp(start.prediction_lookahead_ms, end.prediction_lookahead_ms, blend))),
        require_feedback_advance=end.require_feedback_advance if blend >= 0.5 else start.require_feedback_advance,
    )


def _blend_tracker_adaptive(
    start: TrackerAdaptiveDriveSection,
    end: TrackerAdaptiveDriveSection,
    blend: float,
) -> TrackerAdaptiveDriveSection:
    return TrackerAdaptiveDriveSection(
        enabled=end.enabled if blend >= 0.5 else start.enabled,
        velocity_min_scale=_lerp(start.velocity_min_scale, end.velocity_min_scale, blend),
        velocity_max_scale=_lerp(start.velocity_max_scale, end.velocity_max_scale, blend),
        accel_min_scale=_lerp(start.accel_min_scale, end.accel_min_scale, blend),
        accel_max_scale=_lerp(start.accel_max_scale, end.accel_max_scale, blend),
        error_low_deg=_lerp(start.error_low_deg, end.error_low_deg, blend),
        error_high_deg=_lerp(start.error_high_deg, end.error_high_deg, blend),
        catchup_error_deg=_lerp(start.catchup_error_deg, end.catchup_error_deg, blend),
        velocity_catchup_frac=_lerp(start.velocity_catchup_frac, end.velocity_catchup_frac, blend),
    )


def _lerp(a: float, b: float, blend: float) -> float:
    return float(a) + ((float(b) - float(a)) * _clamp01(blend))


def _clamp01(value: float) -> float:
    return max(0.0, min(1.0, float(value)))


def _sign_with_deadband(value: float, deadband: float) -> int:
    if value > deadband:
        return 1
    if value < -deadband:
        return -1
    return 0


def _sign_nonzero(value: float) -> float:
    if value > 0.0:
        return 1.0
    if value < 0.0:
        return -1.0
    return 0.0


def _safe_float(value: object) -> Optional[float]:
    try:
        if value is None:
            return None
        return float(value)
    except (TypeError, ValueError):
        return None
