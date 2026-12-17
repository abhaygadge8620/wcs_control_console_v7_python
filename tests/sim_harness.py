"""Small synthetic closed-loop harness for exercising VectorControlRuntime.

Not a physics engine: a first-order velocity integrator with quantized
position feedback and a fixed actuation delay, sufficient to exercise the
control law (rate/accel/jerk shaping, quantized dispatch, guard logic)
end-to-end without a live mount or Qt event loop.
"""

from __future__ import annotations

from dataclasses import dataclass

from wcs_hmi.axis_calibration import wrap_m180_180
from wcs_hmi.config import AppConfig
from wcs_hmi.tracking.types import MountAxisFeedback, TrackingInputSample
from wcs_hmi.tracking.vector_control import runtime as _runtime_mod
from wcs_hmi.tracking.vector_control.runtime import VectorControlRuntime


@dataclass
class SimAxis:
    angle_deg: float = 0.0  # true, continuous physical position
    rate_deg_s: float = 0.0
    cmd_target_deg: float = 0.0
    cmd_velocity_deg_s: float = 0.0

    def step(self, dt_sec: float) -> None:
        # Move toward the commanded target at the commanded (rate-limited) velocity.
        delta = self.cmd_target_deg - self.angle_deg
        max_step = self.cmd_velocity_deg_s * dt_sec
        if max_step <= 0.0:
            step = 0.0
        elif abs(delta) <= max_step:
            step = delta
        else:
            step = max_step if delta > 0 else -max_step
        self.rate_deg_s = step / dt_sec if dt_sec > 0 else 0.0
        self.angle_deg += step

    def feedback_angle_deg(self, quantum_deg: float) -> float:
        """Quantized encoder readout of the true physical position.

        Real hardware quantizes at the sensor, not the physics: the true
        position moves continuously regardless of encoder resolution.
        Rounding the stored position itself every physics tick (the
        previous behavior) discarded genuine sub-quantum motion and could
        freeze the simulated mount outright under a small commanded
        velocity (max_step < half a quantum), which a real continuously-
        moving mount would not do.
        """
        if quantum_deg > 0:
            return round(self.angle_deg / quantum_deg) * quantum_deg
        return self.angle_deg


class TrackingSim:
    """Drives VectorControlRuntime against a moving target for a fixed duration."""

    def __init__(self, cfg: AppConfig) -> None:
        self.cfg = cfg
        self.runtime = VectorControlRuntime(cfg)
        self.pan = SimAxis()
        self.tilt = SimAxis()
        self.t_sec = 0.0

    def _sync_cmd_targets(self) -> None:
        # Avoid a spurious first-tick snap: before any plan has been
        # dispatched, the commanded target should equal the current angle.
        self.pan.cmd_target_deg = self.pan.angle_deg
        self.tilt.cmd_target_deg = self.tilt.angle_deg

    def run(
        self,
        *,
        duration_sec: float,
        pan_target_fn,
        tilt_target_fn,
        dt_sec: float = 0.02,
    ) -> list[dict]:
        """@brief Run the sim for duration_sec, returning a per-tick trace."""
        self._sync_cmd_targets()
        trace = []
        steps = int(round(duration_sec / dt_sec))
        # VectorControlRuntime.tick() reads time.monotonic() internally for
        # its own dt/emit-cadence gating (independent of the sample
        # timestamp). Route it through this sim's virtual clock for the
        # duration of the run so a fast test process still exercises
        # real-time-scaled control behavior, then restore the real clock.
        original_monotonic = _runtime_mod.time.monotonic
        _runtime_mod.time.monotonic = lambda: self.t_sec
        try:
            self._run_steps(steps, dt_sec, pan_target_fn, tilt_target_fn, trace)
        finally:
            _runtime_mod.time.monotonic = original_monotonic
        return trace

    def _run_steps(self, steps, dt_sec, pan_target_fn, tilt_target_fn, trace) -> None:
        for _ in range(steps):
            target_pan = pan_target_fn(self.t_sec)
            target_tilt = tilt_target_fn(self.t_sec)
            quantum_deg = self.cfg.quantization.angle_quantum_deg
            pan_feedback_deg = self.pan.feedback_angle_deg(quantum_deg)
            tilt_feedback_deg = self.tilt.feedback_angle_deg(quantum_deg)
            pan_error = wrap_m180_180(target_pan - pan_feedback_deg)
            tilt_error = target_tilt - tilt_feedback_deg

            sample = TrackingInputSample(
                timestamp_sec=self.t_sec,
                pan_camera_error_deg=pan_error,
                tilt_camera_error_deg=tilt_error,
                target_valid=True,
                tracker_state="TRACK",
            )
            pan_mount = MountAxisFeedback(angle_deg=pan_feedback_deg, rate_deg_s=self.pan.rate_deg_s, timestamp_sec=self.t_sec)
            tilt_mount = MountAxisFeedback(angle_deg=tilt_feedback_deg, rate_deg_s=self.tilt.rate_deg_s, timestamp_sec=self.t_sec)

            status, plans = self.runtime.tick(sample=sample, pan_mount=pan_mount, tilt_mount=tilt_mount)
            for plan in plans:
                if plan.axis == "PAN":
                    self.pan.cmd_target_deg = plan.target_deg
                    self.pan.cmd_velocity_deg_s = plan.velocity_deg_s
                elif plan.axis == "TILT":
                    self.tilt.cmd_target_deg = plan.target_deg
                    self.tilt.cmd_velocity_deg_s = plan.velocity_deg_s

            self.pan.step(dt_sec)
            self.tilt.step(dt_sec)

            trace.append(
                {
                    "t": self.t_sec,
                    "target_pan": target_pan,
                    "target_tilt": target_tilt,
                    "pan": self.pan.angle_deg,
                    "tilt": self.tilt.angle_deg,
                    "vector_error": status.vector_error_deg,
                    "dispatched_pan": any(p.axis == "PAN" for p in plans),
                    "dispatched_tilt": any(p.axis == "TILT" for p in plans),
                }
            )
            self.t_sec += dt_sec
        return trace
