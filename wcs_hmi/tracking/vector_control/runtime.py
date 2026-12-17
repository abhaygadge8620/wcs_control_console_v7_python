from __future__ import annotations

from dataclasses import dataclass
import math
import time
from typing import Optional

from wcs_hmi.axis_calibration import angle_diff_signed, wrap_m180_180
from wcs_hmi.config import AppConfig
from wcs_hmi.tracking.types import MountAxisFeedback, TrackingInputSample

from .quantization import ResidualQuantizer
from .state_buffer import TrackerStateBuffer


def _smoothstep(t: float) -> float:
    t = max(0.0, min(1.0, t))
    return t * t * (3.0 - 2.0 * t)


@dataclass
class VectorCommandPlan:
    axis: str
    target_deg: float
    velocity_deg_s: float
    accel_deg_s2: float


@dataclass
class VectorRuntimeStatus:
    mode: str
    reason: str
    sample: Optional[TrackingInputSample] = None
    vector_error_deg: float = 0.0
    vector_rate_deg_s: float = 0.0
    desired_rate_deg_s: float = 0.0
    correction_rate_deg_s: float = 0.0
    holding: bool = False
    pan_error_deg: float = 0.0
    tilt_error_deg: float = 0.0
    raw_pan_error_deg: float = 0.0
    raw_tilt_error_deg: float = 0.0
    pan_error_rate_deg_s: float = 0.0
    tilt_error_rate_deg_s: float = 0.0
    opening_rate_deg_s: float = 0.0
    compensation_delay_sec: float = 0.0
    target_vec_rate_deg_s: float = 0.0
    pan_residual_deg: float = 0.0
    tilt_residual_deg: float = 0.0
    should_emit: bool = False
    emit_reason: str = ""
    pan_quantized_step_deg: float = 0.0
    tilt_quantized_step_deg: float = 0.0
    no_emit_reason: str = ""


@dataclass
class SampleGuardDecision:
    accepted: bool
    reason: str
    rate_scale: float = 1.0
    accel_scale: float = 1.0


class VectorControlRuntime:
    def __init__(self, cfg: AppConfig) -> None:
        self._cfg = cfg
        self._buffer = TrackerStateBuffer()
        self._quantizer = ResidualQuantizer(cfg.quantization, cfg.command_output)
        self._last_tick_sec: Optional[float] = None
        self._last_emit_sec: Optional[float] = None
        self._last_vector_rate_deg_s: float = 0.0
        self._last_vector_accel_deg_s2: float = 0.0
        # Joint alpha-beta position+velocity estimate of the target's
        # absolute (pan, tilt) angle -- see _estimate_target_state. None
        # until the first sample seeds it.
        self._target_pan_pos_est: Optional[float] = None
        self._target_tilt_pos_est: Optional[float] = None
        self._target_pan_rate_est: float = 0.0
        self._target_tilt_rate_est: float = 0.0
        self._trajectory_target_deg = {"PAN": None, "TILT": None}
        self._dispatch_target_deg = {"PAN": None, "TILT": None}
        self._last_direction = (1.0, 0.0)
        self._last_accepted_sample: Optional[TrackingInputSample] = None
        self._valid_sample_streak: int = 0
        self._reacquire_active: bool = True
        self._reacquire_ramp_until_sec: float = 0.0
        self._holding: bool = False

    def update_config(self, cfg: AppConfig) -> None:
        self._cfg = cfg
        self._quantizer.update_config(cfg.quantization, cfg.command_output)

    def reset(self) -> None:
        self._buffer.reset()
        self._quantizer.reset()
        self._last_tick_sec = None
        self._last_emit_sec = None
        self._last_vector_rate_deg_s = 0.0
        self._last_vector_accel_deg_s2 = 0.0
        self._target_pan_pos_est = None
        self._target_tilt_pos_est = None
        self._target_pan_rate_est = 0.0
        self._target_tilt_rate_est = 0.0
        self._trajectory_target_deg = {"PAN": None, "TILT": None}
        self._dispatch_target_deg = {"PAN": None, "TILT": None}
        self._last_direction = (1.0, 0.0)
        self._last_accepted_sample = None
        self._valid_sample_streak = 0
        self._reacquire_active = True
        self._reacquire_ramp_until_sec = 0.0
        self._holding = False

    def tick(
        self,
        *,
        sample: Optional[TrackingInputSample],
        pan_mount: MountAxisFeedback,
        tilt_mount: MountAxisFeedback,
    ) -> tuple[VectorRuntimeStatus, list[VectorCommandPlan]]:
        now_sec = time.monotonic()
        dt = 1.0 / max(1.0, float(self._cfg.tracking.control_loop_hz))
        if self._last_tick_sec is not None:
            dt = max(1e-3, now_sec - float(self._last_tick_sec))
        self._last_tick_sec = now_sec

        guard = self._guard_sample(sample, now_sec=now_sec)
        if not guard.accepted:
            return VectorRuntimeStatus(mode="WAITING", reason=guard.reason, sample=sample), []
        if pan_mount.stale or tilt_mount.stale:
            return VectorRuntimeStatus(mode="WAITING", reason="Mount feedback is stale.", sample=sample), []

        assert sample is not None
        estimate = self._buffer.push(sample)  # relative-rate estimate, kept only for diagnostics now
        pan_error = float(sample.pan_camera_error_deg)
        tilt_error = float(sample.tilt_camera_error_deg)
        compensation_delay_sec = self._effective_compensation_delay_sec(sample)
        # Absolute target position measurement: mount's own (accurate,
        # unlagged) angle plus the tracker's relative offset. Feeding this
        # through a joint position+velocity estimator -- rather than
        # differentiating the relative error directly -- avoids amplifying
        # measurement noise at velocity zero-crossings (see
        # _estimate_target_state for the full reasoning; this replaced a
        # three-stage rate-domain filter stack that existed only to route
        # around that same underlying problem).
        measured_target_pan = wrap_m180_180(float(pan_mount.angle_deg) + pan_error)
        measured_target_tilt = float(tilt_mount.angle_deg) + tilt_error
        target_pan_pos_est, target_tilt_pos_est, target_pan_rate, target_tilt_rate = self._estimate_target_state(
            measured_target_pan, measured_target_tilt, dt
        )
        predicted_pan_error = angle_diff_signed(target_pan_pos_est, float(pan_mount.angle_deg)) + (
            float(target_pan_rate) * compensation_delay_sec
        )
        predicted_tilt_error = (target_tilt_pos_est - float(tilt_mount.angle_deg)) + (
            float(target_tilt_rate) * compensation_delay_sec
        )
        pan_target_abs = self._clamp_axis_target("PAN", float(pan_mount.angle_deg) + predicted_pan_error)
        tilt_target_abs = self._clamp_axis_target("TILT", float(tilt_mount.angle_deg) + predicted_tilt_error)
        # Command shaping must stay anchored to the last dispatchable target, not
        # an internal free-running trajectory target. Otherwise the planner can
        # "arrive" internally while the mount is still offset because nothing
        # quantised enough to send downstream.
        current_pan_target = self._dispatch_target("PAN", pan_mount.angle_deg)
        current_tilt_target = self._dispatch_target("TILT", tilt_mount.angle_deg)
        # D-08: pan travel wraps through +/-180 deg. Without wrapping, a
        # target/mount pair straddling the boundary produces a ~360 deg error
        # spike instead of the true short-path delta.
        pan_target_delta = wrap_m180_180(pan_target_abs - current_pan_target)
        tilt_target_delta = tilt_target_abs - current_tilt_target
        vector_error = math.hypot(predicted_pan_error, predicted_tilt_error)
        target_delta_mag = math.hypot(pan_target_delta, tilt_target_delta)

        target_vec_rate = math.hypot(target_pan_rate, target_tilt_rate)
        # Direction floor: below this error magnitude, normalizing the raw
        # (predicted_pan_error, predicted_tilt_error) vector is numerically
        # unstable -- a target crossing through the mount's center passes
        # through this band, and pointing-noise on a shrinking denominator
        # can flip the unit vector independent of where the target is
        # actually going (this was the source of intermittent "confusion"
        # when a target crossed from port to starboard). Below the floor,
        # steer by the estimator's own (already-filtered) velocity
        # direction instead, blending smoothly across the band so there is
        # no hard discontinuity at the boundary.
        settle = self._cfg.vector_settle
        direction_floor_deg = max(1e-6, float(settle.hold_enter_error_deg))
        if vector_error > 1e-6:
            e_pan_err = predicted_pan_error / vector_error
            e_tilt_err = predicted_tilt_error / vector_error
        else:
            e_pan_err, e_tilt_err = 0.0, 0.0
        if target_vec_rate > 1e-6:
            e_pan_rate = float(target_pan_rate) / target_vec_rate
            e_tilt_rate = float(target_tilt_rate) / target_vec_rate
        else:
            e_pan_rate, e_tilt_rate = e_pan_err, e_tilt_err
        blend = _smoothstep(vector_error / direction_floor_deg)
        e_pan = blend * e_pan_err + (1.0 - blend) * e_pan_rate
        e_tilt = blend * e_tilt_err + (1.0 - blend) * e_tilt_rate
        dir_norm = math.hypot(e_pan, e_tilt)
        if dir_norm > 1e-6:
            e_pan /= dir_norm
            e_tilt /= dir_norm

        # e_dot is the closing/opening rate of the error vector: relative
        # LOS motion = target_rate - mount_rate, projected onto the error
        # direction. target_pan/tilt_rate is now the estimator's own
        # velocity state (already noise-filtered); mount rate is clean,
        # instantaneous feedback, so no separate smoothing is needed here.
        e_dot = 0.0
        if vector_error > 1e-6:
            relative_pan_rate = float(target_pan_rate) - float(pan_mount.rate_deg_s)
            relative_tilt_rate = float(target_tilt_rate) - float(tilt_mount.rate_deg_s)
            e_dot = (
                (predicted_pan_error * relative_pan_rate)
                + (predicted_tilt_error * relative_tilt_rate)
            ) / vector_error

        vc = self._cfg.vector_control
        cadence = self._cadence_adaptation(sample)
        quant = self._cfg.quantization
        # Anti-stall floor: only enough to keep the quantizer from rounding a
        # genuine nonzero command down to zero, so it must match the
        # quantizer's own min-effective thresholds. The previous formula
        # derived this from command_emit_max_period_sec (a dispatch cadence,
        # not a physical response time) squared/cubed for accel/jerk, which
        # produced floors (e.g. ~1760 deg/s^2) far above vector_max_accel_deg_s2
        # and overrode the settle/hold rate shaping entirely.
        min_realizable_rate = max(1e-6, float(quant.min_effective_velocity_deg_s))
        min_realizable_accel = max(1e-6, float(quant.min_effective_accel_deg_s2))
        # Correction (error-driven) and feedforward (target-motion-driven) are
        # composed as separate VECTORS, not scalars reprojected onto a
        # position-derived direction. Reprojecting a scalar feedforward
        # magnitude onto the lead-compensated position-error direction only
        # matches the target's true velocity direction for purely radial
        # motion; for any curved or tangential path the two directions
        # diverge, and since feedforward magnitude scales with target speed,
        # the resulting cross-track error grew with speed regardless of any
        # rate/accel/jerk tuning. Composing as vectors fixes this at the
        # source. Settle/hold shaping -- meant to gentle the final approach
        # to a *static* point -- is applied only to the correction magnitude,
        # never to the feedforward baseline needed to keep pace with real
        # target motion.
        correction_rate = (
            (float(vc.vector_kp) * cadence["gain_scale"]) * vector_error
            + (float(vc.vector_kd_opening) * cadence["gain_scale"]) * max(e_dot, 0.0)
        )
        ff_scale = float(vc.vector_ff) * cadence["ff_scale"]
        ff_pan_rate = ff_scale * float(target_pan_rate)
        ff_tilt_rate = ff_scale * float(target_tilt_rate)
        hold_enter = float(settle.hold_enter_error_deg)
        hold_exit = max(hold_enter, float(settle.fine_settle_error_deg))
        if self._holding:
            self._holding = vector_error <= hold_exit
        else:
            self._holding = vector_error <= hold_enter

        if self._holding:
            # Holding means "stop correcting", not "stop moving": forcing a
            # dead-stop here regardless of feedforward is what caused the
            # mount to brake to zero every time it momentarily caught up to
            # a moving target, immediately falling behind again. For a truly
            # static target feedforward is already ~0, so this still gives
            # the same anti-dither dead-stop the hold state exists for.
            desired_pan_rate = ff_pan_rate
            desired_tilt_rate = ff_tilt_rate
        else:
            capped_correction = min(correction_rate, self._settle_rate_cap(vector_error))
            desired_pan_rate = (capped_correction * e_pan) + ff_pan_rate
            desired_tilt_rate = (capped_correction * e_tilt) + ff_tilt_rate

        desired_rate = math.hypot(desired_pan_rate, desired_tilt_rate)
        if desired_rate > 1e-6:
            u_pan = desired_pan_rate / desired_rate
            u_tilt = desired_tilt_rate / desired_rate
            self._last_direction = (u_pan, u_tilt)
        else:
            u_pan, u_tilt = self._last_direction

        max_rate_deg_s = max(0.0, float(vc.vector_max_rate_deg_s) * cadence["rate_scale"] * float(guard.rate_scale))
        desired_rate = max(0.0, min(max_rate_deg_s, desired_rate))
        if not self._holding:
            desired_rate = max(desired_rate, min(min_realizable_rate, max_rate_deg_s))
        accel_limit = (
            float(vc.vector_max_accel_deg_s2) if desired_rate >= self._last_vector_rate_deg_s else float(vc.vector_max_decel_deg_s2)
        ) * cadence["accel_scale"] * float(guard.accel_scale)
        accel_limit = max(1e-6, accel_limit)
        if not self._holding:
            accel_limit = max(accel_limit, min(min_realizable_accel, accel_limit))
        max_rate_delta = accel_limit * dt
        rate_delta = max(-max_rate_delta, min(max_rate_delta, desired_rate - self._last_vector_rate_deg_s))
        accel = rate_delta / dt
        jerk_limit = max(1e-6, float(vc.vector_max_jerk_deg_s3) * cadence["accel_scale"])
        # Braking-distance cap: without this, the jerk ramp chases whatever
        # accel_limit allows on every tick with no regard for whether there's
        # still room to jerk-limit back down to zero before desired_rate is
        # reached. Against a MOVING setpoint (desired_rate recomputed fresh
        # each tick) that greedy ramp runs the applied rate straight through
        # the target, then takes ~accel/jerk seconds to unwind (observed as a
        # multi-hundred-ms stall after every overshoot). Capping the accel
        # target by the rate room still available under a jerk-limited stop
        # (v = a^2 / 2*jerk) makes the ramp start braking in time instead.
        if accel >= 0.0:
            rate_room = max(0.0, desired_rate - self._last_vector_rate_deg_s)
            accel = min(accel, math.sqrt(2.0 * jerk_limit * rate_room))
        else:
            rate_room = max(0.0, self._last_vector_rate_deg_s - desired_rate)
            accel = max(accel, -math.sqrt(2.0 * jerk_limit * rate_room))
        max_accel_delta = jerk_limit * dt
        accel_delta = max(-max_accel_delta, min(max_accel_delta, accel - self._last_vector_accel_deg_s2))
        shaped_accel = self._last_vector_accel_deg_s2 + accel_delta
        shaped_rate = max(0.0, min(max_rate_deg_s, self._last_vector_rate_deg_s + shaped_accel * dt))
        self._last_vector_rate_deg_s = shaped_rate
        self._last_vector_accel_deg_s2 = shaped_accel

        step_limit = shaped_rate * dt
        if target_delta_mag <= max(step_limit, 1e-9):
            pan_step = pan_target_delta
            tilt_step = tilt_target_delta
        else:
            pan_step = step_limit * u_pan
            tilt_step = step_limit * u_tilt
        pan_step, tilt_step = self._scale_step_to_limits(
            current_pan_target=current_pan_target,
            current_tilt_target=current_tilt_target,
            pan_step=pan_step,
            tilt_step=tilt_step,
        )
        pan_q = self._quantizer.quantize_step("PAN", pan_step)
        tilt_q = self._quantizer.quantize_step("TILT", tilt_step)
        should_emit, emit_reason = self._emit_decision(
            now_sec=now_sec,
            pan_q=pan_q,
            tilt_q=tilt_q,
        )
        plans: list[VectorCommandPlan] = []
        if should_emit:
            pan_cmd_target = self._quantizer.normalize_target_deg(self._dispatch_target("PAN", pan_mount.angle_deg) + pan_q.emitted_deg)
            tilt_cmd_target = self._quantizer.normalize_target_deg(self._dispatch_target("TILT", tilt_mount.angle_deg) + tilt_q.emitted_deg)
            self._dispatch_target_deg["PAN"] = pan_cmd_target
            self._dispatch_target_deg["TILT"] = tilt_cmd_target
            self._trajectory_target_deg["PAN"] = pan_cmd_target
            self._trajectory_target_deg["TILT"] = tilt_cmd_target
            self._last_emit_sec = now_sec
            pan_motion = self._tracking_motion_for_axis(
                axis_fraction=abs(u_pan),
                shaped_rate_deg_s=shaped_rate,
                accel_limit_deg_s2=accel_limit,
                min_realizable_accel_deg_s2=min_realizable_accel,
            )
            tilt_motion = self._tracking_motion_for_axis(
                axis_fraction=abs(u_tilt),
                shaped_rate_deg_s=shaped_rate,
                accel_limit_deg_s2=accel_limit,
                min_realizable_accel_deg_s2=min_realizable_accel,
            )
            pan_plan = VectorCommandPlan(
                axis="PAN",
                target_deg=pan_cmd_target,
                velocity_deg_s=pan_motion.velocity_deg_s,
                accel_deg_s2=pan_motion.accel_deg_s2,
            )
            tilt_plan = VectorCommandPlan(
                axis="TILT",
                target_deg=tilt_cmd_target,
                velocity_deg_s=tilt_motion.velocity_deg_s,
                accel_deg_s2=tilt_motion.accel_deg_s2,
            )
            # Never emit zero-velocity TRACK plans downstream. A horizontal or
            # vertical track must be allowed to command only the moving axis.
            if abs(pan_q.emitted_deg) > 0.0 and float(pan_plan.velocity_deg_s) > 0.0:
                plans.append(pan_plan)
            if abs(tilt_q.emitted_deg) > 0.0 and float(tilt_plan.velocity_deg_s) > 0.0:
                plans.append(tilt_plan)

        status = VectorRuntimeStatus(
            mode="TRACKING" if should_emit or vector_error > 0.0 else "HOLDING",
            reason=emit_reason or guard.reason or "Vector tracking active.",
            sample=sample,
            vector_error_deg=vector_error,
            vector_rate_deg_s=shaped_rate,
            desired_rate_deg_s=desired_rate,
            correction_rate_deg_s=correction_rate,
            holding=self._holding,
            pan_error_deg=predicted_pan_error,
            tilt_error_deg=predicted_tilt_error,
            raw_pan_error_deg=pan_error,
            raw_tilt_error_deg=tilt_error,
            pan_error_rate_deg_s=float(estimate.pan_rate_deg_s),
            tilt_error_rate_deg_s=float(estimate.tilt_rate_deg_s),
            opening_rate_deg_s=e_dot,
            compensation_delay_sec=compensation_delay_sec,
            target_vec_rate_deg_s=target_vec_rate,
            pan_residual_deg=pan_q.residual_deg,
            tilt_residual_deg=tilt_q.residual_deg,
            should_emit=should_emit,
            emit_reason=emit_reason,
            pan_quantized_step_deg=pan_q.emitted_deg,
            tilt_quantized_step_deg=tilt_q.emitted_deg,
            no_emit_reason="" if should_emit else emit_reason,
        )
        return status, plans

    def _guard_sample(self, sample: Optional[TrackingInputSample], *, now_sec: float) -> SampleGuardDecision:
        guard_cfg = self._cfg.tracking_guard
        if sample is None or not self._sample_target_valid(sample):
            self._enter_tracker_hold()
            return SampleGuardDecision(accepted=False, reason="Tracker sample unavailable, invalid, or lost.")

        self._valid_sample_streak += 1
        required_frames = max(1, int(guard_cfg.reacquire_valid_frames))
        if self._reacquire_active and self._valid_sample_streak < required_frames:
            self._enter_tracker_hold(keep_streak=True)
            return SampleGuardDecision(
                accepted=False,
                reason=f"Tracker reacquire dwell: waiting for {required_frames - self._valid_sample_streak} more valid frame(s).",
            )

        if self._last_accepted_sample is not None and bool(guard_cfg.enabled):
            # Wrap-aware diff: pan_camera_error_deg is normally a small FOV
            # offset, but a reacquire/lost-track edge case can hand back a
            # value near +/-180 deg. A naive subtraction there would produce
            # a spurious ~360 deg jump and get this sample wrongly rejected
            # by the divergence guard below.
            last_pan_err = float(self._last_accepted_sample.pan_camera_error_deg)
            dpan = angle_diff_signed(float(sample.pan_camera_error_deg), last_pan_err)
            dtilt = float(sample.tilt_camera_error_deg) - float(self._last_accepted_sample.tilt_camera_error_deg)
            jump_mag = math.hypot(dpan, dtilt)
            dt = max(1e-3, float(sample.timestamp_sec) - float(self._last_accepted_sample.timestamp_sec))
            jump_rate = jump_mag / dt
            if (
                jump_mag > float(guard_cfg.max_divergence_deg)
                or abs(dpan) > float(guard_cfg.max_axis_divergence_deg)
                or abs(dtilt) > float(guard_cfg.max_axis_divergence_deg)
                or jump_rate > float(guard_cfg.max_divergence_rate_deg_s)
            ):
                self._enter_tracker_hold()
                return SampleGuardDecision(
                    accepted=False,
                    reason=(
                        "Tracker divergence hold: jump rejected "
                        f"(vec={jump_mag:.3f} deg, pan={dpan:.3f} deg, tilt={dtilt:.3f} deg, rate={jump_rate:.3f} deg/s)."
                    ),
                )

        if self._reacquire_active:
            self._reacquire_active = False
            self._reacquire_ramp_until_sec = now_sec + max(0.0, float(guard_cfg.reacquire_ramp_sec))

        self._last_accepted_sample = sample
        if now_sec < float(self._reacquire_ramp_until_sec):
            return SampleGuardDecision(
                accepted=True,
                reason="Tracker reacquired: ramping limited authority.",
                rate_scale=min(1.0, max(0.0, float(guard_cfg.reacquire_rate_scale))),
                accel_scale=min(1.0, max(0.0, float(guard_cfg.reacquire_accel_scale))),
            )
        return SampleGuardDecision(accepted=True, reason="Tracker sample accepted.")

    def _sample_target_valid(self, sample: TrackingInputSample) -> bool:
        if not bool(sample.target_valid):
            return False
        tracker_state = str(getattr(sample, "tracker_state", "") or "").upper().strip()
        return tracker_state not in {"TRACK LOST", "LOST_TRACK", "LOST", "INVALID", "DISABLED", "OFF"}

    def _enter_tracker_hold(self, *, keep_streak: bool = False) -> None:
        self._buffer.reset()
        self._quantizer.reset()
        self._last_vector_rate_deg_s = 0.0
        self._last_vector_accel_deg_s2 = 0.0
        self._target_pan_pos_est = None
        self._target_tilt_pos_est = None
        self._target_pan_rate_est = 0.0
        self._target_tilt_rate_est = 0.0
        if not keep_streak:
            self._valid_sample_streak = 0
        self._reacquire_active = True
        self._reacquire_ramp_until_sec = 0.0

    def _validated_tracking_motion(self, motion) -> object:
        velocity = abs(float(getattr(motion, "velocity_deg_s", 0.0) or 0.0))
        accel = abs(float(getattr(motion, "accel_deg_s2", 0.0) or 0.0))
        if velocity <= 0.0:
            return motion
        if accel > 0.0:
            return motion
        min_accel = max(
            float(self._cfg.quantization.accel_quantum_deg_s2),
            float(self._cfg.quantization.min_effective_accel_deg_s2),
            0.01,
        )
        motion.accel_deg_s2 = float(min_accel)
        return motion

    def _tracking_motion_for_axis(
        self,
        *,
        axis_fraction: float,
        shaped_rate_deg_s: float,
        accel_limit_deg_s2: float,
        min_realizable_accel_deg_s2: float,
    ):
        axis_fraction = max(0.0, float(axis_fraction))
        velocity_deg_s = abs(float(shaped_rate_deg_s) * axis_fraction)
        if velocity_deg_s <= 0.0:
            return self._quantizer.quantize_motion(0.0, 0.0)
        # Each TRACK retarget is a fresh downstream move. Using the planner's
        # instantaneous accel here collapses to near-zero during steady motion,
        # which makes the drive creep behind a moving target. Send a realizable
        # per-axis accel capability instead.
        accel_deg_s2 = max(
            abs(float(accel_limit_deg_s2) * axis_fraction),
            abs(float(min_realizable_accel_deg_s2) * axis_fraction),
        )
        return self._validated_tracking_motion(self._quantizer.quantize_motion(velocity_deg_s, accel_deg_s2))

    def _settle_rate_cap(self, vector_error: float) -> float:
        """Continuous rate-cap envelope over [hold_enter, settle_enter].

        Replaces the old discrete hold/fine-settle/settle ladder, whose hard
        thresholds let a target dwelling near a boundary chatter the command
        between regimes. This blends the cap smoothly across the same
        breakpoints so a noisy vector_error crossing a boundary only nudges
        the cap, never jumps it.
        """
        settle = self._cfg.vector_settle
        hold_enter = float(settle.hold_enter_error_deg)
        fine_e = max(hold_enter, float(settle.fine_settle_error_deg))
        settle_e = max(fine_e, float(settle.settle_enter_error_deg))
        fine_rate = float(settle.fine_settle_rate_deg_s)
        settle_rate = max(fine_rate, float(settle.settle_rate_deg_s))

        if vector_error <= hold_enter:
            return 0.0
        if vector_error >= settle_e:
            # Beyond the settle band the controller is in full tracking mode:
            # no cap here (bounded only by vector_max_rate_deg_s downstream),
            # matching the original ladder's uncapped elif fallthrough.
            return math.inf
        if vector_error <= fine_e:
            span = max(1e-9, fine_e - hold_enter)
            t = _smoothstep((vector_error - hold_enter) / span)
            return fine_rate * t
        span = max(1e-9, settle_e - fine_e)
        t = _smoothstep((vector_error - fine_e) / span)
        return fine_rate + (settle_rate - fine_rate) * t

    def _estimate_target_state(
        self, measured_target_pan_deg: float, measured_target_tilt_deg: float, dt_sec: float
    ) -> tuple[float, float, float, float]:
        """Joint alpha-beta position+velocity estimator for the target's
        absolute (pan, tilt) angle.

        Replaces the previous pipeline, which reconstructed target rate by
        (a) differencing the tracker's raw relative-error samples, (b)
        smoothing that derivative, (c) separately smoothing mount-rate
        feedback to phase-match it, then (d) summing the two and running
        the sum through an outer rate-domain alpha-beta filter. That whole
        stack existed to route around one root problem: differentiating a
        noisy signal amplifies noise, and that noise is worst exactly when
        the true rate is near zero on an axis (a fixed measurement-noise
        floor dominates a near-zero true signal). For a circling target
        that happens at four points per revolution -- the two pan extrema
        and two tilt extrema, where the target is instantaneously moving
        along one axis only -- producing the axis-aligned periodic spikes
        ("flower petals") seen in practice, no matter how much the
        downstream rate signal is smoothed afterward.

        The textbook fix is to not differentiate at all: filter the noisy
        *position* measurement (mount angle + tracker relative error, i.e.
        an absolute target-angle sample) directly, and let velocity be an
        internal state of the same estimator, nudged by each position
        innovation rather than computed as a raw per-tick difference. This
        is standard alpha-beta/Kalman tracking and is inherently more
        robust at velocity zero-crossings because the velocity update is
        proportional to a *bounded* position innovation (beta/dt * error),
        not to a difference of two individually noisy samples.

        Unlike the old rate-domain filter, beta=0 is not a valid "disable"
        option here: with beta=0 the velocity state never updates at all
        (feedforward would be permanently zero), so vector_ff_beta must be
        nonzero for this estimator to function.
        """
        vc = self._cfg.vector_control
        alpha = max(0.0, min(1.0, float(vc.vector_ff_alpha)))
        beta = max(0.0, min(1.0, float(vc.vector_ff_beta)))
        dt_sec = max(1e-6, float(dt_sec))

        if self._target_pan_pos_est is None or self._target_tilt_pos_est is None:
            self._target_pan_pos_est = wrap_m180_180(float(measured_target_pan_deg))
            self._target_tilt_pos_est = float(measured_target_tilt_deg)
            self._target_pan_rate_est = 0.0
            self._target_tilt_rate_est = 0.0
            return (
                self._target_pan_pos_est,
                self._target_tilt_pos_est,
                self._target_pan_rate_est,
                self._target_tilt_rate_est,
            )

        predicted_pan = self._target_pan_pos_est + self._target_pan_rate_est * dt_sec
        predicted_tilt = self._target_tilt_pos_est + self._target_tilt_rate_est * dt_sec

        innovation_pan = angle_diff_signed(float(measured_target_pan_deg), predicted_pan)
        innovation_tilt = float(measured_target_tilt_deg) - predicted_tilt

        self._target_pan_pos_est = wrap_m180_180(predicted_pan + alpha * innovation_pan)
        self._target_tilt_pos_est = predicted_tilt + alpha * innovation_tilt
        self._target_pan_rate_est += (beta / dt_sec) * innovation_pan
        self._target_tilt_rate_est += (beta / dt_sec) * innovation_tilt

        return (
            self._target_pan_pos_est,
            self._target_tilt_pos_est,
            self._target_pan_rate_est,
            self._target_tilt_rate_est,
        )

    def _cadence_adaptation(self, sample: TrackingInputSample) -> dict[str, float]:
        rx_interval_ms = getattr(sample, "tracker_rx_interval_ms", None)
        tracker_fps = getattr(sample, "tracker_rx_fps", None)
        quality = 1.0
        if rx_interval_ms is not None:
            try:
                interval_ms = max(1.0, float(rx_interval_ms))
                # Treat ~8 Hz as healthy and ~4 Hz as degraded. Below that,
                # favor smooth bounded motion over aggressive chase behavior.
                quality = min(1.0, max(0.35, (250.0 - interval_ms) / 125.0))
            except Exception:
                quality = 1.0
        if tracker_fps is not None:
            try:
                fps = max(0.1, float(tracker_fps))
                fps_quality = min(1.0, max(0.35, (fps - 4.0) / 4.0))
                quality = min(quality, fps_quality)
            except Exception:
                pass
        return {
            "gain_scale": 0.80 + (0.20 * quality),
            "ff_scale": 0.35 + (0.65 * quality),
            "rate_scale": 0.60 + (0.40 * quality),
            "accel_scale": 0.50 + (0.50 * quality),
        }

    def _effective_compensation_delay_sec(self, sample: TrackingInputSample) -> float:
        delay_sec = 0.0
        if getattr(sample, "sample_age_sec", None) is not None:
            delay_sec += max(0.0, float(sample.sample_age_sec))
        if getattr(sample, "tracker_processing_latency_sec", None) is not None:
            delay_sec += max(0.0, float(sample.tracker_processing_latency_sec))
        if getattr(sample, "wcs_processing_latency_sec", None) is not None:
            delay_sec += max(0.0, float(sample.wcs_processing_latency_sec))
        if getattr(sample, "wcs_tx_queue_latency_sec", None) is not None:
            delay_sec += max(0.0, float(sample.wcs_tx_queue_latency_sec))
        if getattr(sample, "downstream_latency_sec", None) is not None:
            delay_sec += max(0.0, float(sample.downstream_latency_sec))
        delay_sec += max(0.0, float(getattr(self._cfg.vector_control, "feedback_latency_ms", 0.0)) / 1000.0)
        return delay_sec

    def _trajectory_target(self, axis: str, fallback_actual_deg: float) -> float:
        current = self._trajectory_target_deg.get(axis.upper().strip())
        return float(fallback_actual_deg if current is None else current)

    def _dispatch_target(self, axis: str, fallback_actual_deg: float) -> float:
        current = self._dispatch_target_deg.get(axis.upper().strip())
        return float(fallback_actual_deg if current is None else current)

    def _clamp_axis_target(self, axis: str, target_deg: float) -> float:
        axis_name = axis.upper().strip()
        drive = self._cfg.drive_pan if axis_name == "PAN" else self._cfg.drive_tilt
        return max(float(drive.min_deg), min(float(drive.max_deg), float(target_deg)))

    def _scale_step_to_limits(
        self,
        *,
        current_pan_target: float,
        current_tilt_target: float,
        pan_step: float,
        tilt_step: float,
    ) -> tuple[float, float]:
        pan_goal = self._clamp_axis_target("PAN", current_pan_target + pan_step)
        tilt_goal = self._clamp_axis_target("TILT", current_tilt_target + tilt_step)
        pan_allowed = pan_goal - current_pan_target
        tilt_allowed = tilt_goal - current_tilt_target
        scale = 1.0
        if abs(pan_step) > 1e-9:
            scale = min(scale, abs(pan_allowed / pan_step))
        if abs(tilt_step) > 1e-9:
            scale = min(scale, abs(tilt_allowed / tilt_step))
        scale = max(0.0, min(1.0, scale))
        return pan_step * scale, tilt_step * scale

    def _emit_decision(self, *, now_sec: float, pan_q, tilt_q) -> tuple[bool, str]:
        min_period = max(0.0, float(self._cfg.command_output.command_emit_min_period_sec))
        max_period = max(min_period, float(self._cfg.command_output.command_emit_max_period_sec))
        since_emit = None if self._last_emit_sec is None else now_sec - float(self._last_emit_sec)
        due_quantum = abs(pan_q.emitted_deg) > 0.0 or abs(tilt_q.emitted_deg) > 0.0
        pending_residual = abs(pan_q.residual_deg) > 0.0 or abs(tilt_q.residual_deg) > 0.0
        if since_emit is not None and since_emit < min_period:
            return False, "min emit period not reached"
        if due_quantum:
            return True, "quantised vector step ready"
        if pending_residual and (since_emit is None or since_emit >= max_period):
            return False, "max emit period reached but residual still sub-quantum"
        if pan_q.suppressed_reason or tilt_q.suppressed_reason:
            reason = pan_q.suppressed_reason or tilt_q.suppressed_reason
            return False, reason
        return False, "sub-quantum residual accumulating"
