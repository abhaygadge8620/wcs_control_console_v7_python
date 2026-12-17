from __future__ import annotations

from collections import Counter, deque
from dataclasses import dataclass, field
import statistics
from typing import Optional

from wcs_hmi.axis_calibration import wrap_m180_180


def _round_step(value: float) -> float:
    return round(float(value), 4)


def _safe_median(values: deque[float] | list[float]) -> Optional[float]:
    if not values:
        return None
    return float(statistics.median(values))


def _safe_min(values: deque[float] | list[float]) -> Optional[float]:
    if not values:
        return None
    return float(min(values))


def _fmt_ms(value: Optional[float]) -> str:
    if value is None:
        return "-"
    return f"{float(value):.1f}ms"


def _fmt_deg(value: Optional[float]) -> str:
    if value is None:
        return "-"
    return f"{float(value):.4f}deg"


def _axis_delta(axis: str, current_deg: float, previous_deg: float) -> float:
    delta = float(current_deg) - float(previous_deg)
    if str(axis).upper() == "PAN":
        return wrap_m180_180(delta)
    return delta


@dataclass
class _PendingCommand:
    command_id: str
    tx_ms: int
    target_deg: Optional[float]
    velocity_deg_s: Optional[float]
    baseline_angle_deg: Optional[float]
    baseline_feedback_ms: Optional[int]
    ack_latency_ms: Optional[float] = None
    first_feedback_latency_ms: Optional[float] = None
    motion_latency_ms: Optional[float] = None
    closed: bool = False


@dataclass
class _AxisProfile:
    max_samples: int
    motion_threshold_deg: float
    pending: dict[str, _PendingCommand] = field(default_factory=dict)
    command_intervals_ms: deque[float] = field(init=False)
    command_target_steps_deg: deque[float] = field(init=False)
    command_velocity_deg_s: deque[float] = field(init=False)
    ack_latencies_ms: deque[float] = field(init=False)
    feedback_latencies_ms: deque[float] = field(init=False)
    motion_latencies_ms: deque[float] = field(init=False)
    feedback_intervals_ms: deque[float] = field(init=False)
    feedback_angle_steps_deg: deque[float] = field(init=False)
    first_motion_steps_deg: deque[float] = field(init=False)
    _last_tx_ms: Optional[int] = None
    _last_target_deg: Optional[float] = None
    _last_feedback_ms: Optional[int] = None
    _last_feedback_deg: Optional[float] = None
    _step_histogram: Counter[float] = field(default_factory=Counter)

    def __post_init__(self) -> None:
        self.command_intervals_ms = deque(maxlen=self.max_samples)
        self.command_target_steps_deg = deque(maxlen=self.max_samples)
        self.command_velocity_deg_s = deque(maxlen=self.max_samples)
        self.ack_latencies_ms = deque(maxlen=self.max_samples)
        self.feedback_latencies_ms = deque(maxlen=self.max_samples)
        self.motion_latencies_ms = deque(maxlen=self.max_samples)
        self.feedback_intervals_ms = deque(maxlen=self.max_samples)
        self.feedback_angle_steps_deg = deque(maxlen=self.max_samples)
        self.first_motion_steps_deg = deque(maxlen=self.max_samples)

    def record_command(
        self,
        *,
        command_id: str,
        tx_ms: int,
        target_deg: Optional[float],
        velocity_deg_s: Optional[float],
        baseline_angle_deg: Optional[float],
        baseline_feedback_ms: Optional[int],
    ) -> None:
        if self._last_tx_ms is not None and int(tx_ms) > int(self._last_tx_ms):
            self.command_intervals_ms.append(float(int(tx_ms) - int(self._last_tx_ms)))
        if target_deg is not None and self._last_target_deg is not None:
            self.command_target_steps_deg.append(abs(float(target_deg) - float(self._last_target_deg)))
        if velocity_deg_s is not None:
            self.command_velocity_deg_s.append(abs(float(velocity_deg_s)))
        self._last_tx_ms = int(tx_ms)
        self._last_target_deg = None if target_deg is None else float(target_deg)
        self.pending[str(command_id)] = _PendingCommand(
            command_id=str(command_id),
            tx_ms=int(tx_ms),
            target_deg=None if target_deg is None else float(target_deg),
            velocity_deg_s=None if velocity_deg_s is None else float(velocity_deg_s),
            baseline_angle_deg=None if baseline_angle_deg is None else float(baseline_angle_deg),
            baseline_feedback_ms=None if baseline_feedback_ms is None else int(baseline_feedback_ms),
        )

    def record_ack(self, *, command_id: str, ack_ms: int) -> None:
        pending = self.pending.get(str(command_id))
        if pending is None or pending.ack_latency_ms is not None:
            return
        pending.ack_latency_ms = max(0.0, float(int(ack_ms) - int(pending.tx_ms)))
        self.ack_latencies_ms.append(float(pending.ack_latency_ms))

    def record_feedback(self, *, axis: str, feedback_ms: int, angle_deg: Optional[float]) -> None:
        if self._last_feedback_ms is not None and int(feedback_ms) > int(self._last_feedback_ms):
            self.feedback_intervals_ms.append(float(int(feedback_ms) - int(self._last_feedback_ms)))
        if angle_deg is not None and self._last_feedback_deg is not None:
            step_deg = abs(_axis_delta(axis, float(angle_deg), float(self._last_feedback_deg)))
            if step_deg > 1e-6:
                rounded = _round_step(step_deg)
                self.feedback_angle_steps_deg.append(float(rounded))
                self._step_histogram[rounded] += 1
        self._last_feedback_ms = int(feedback_ms)
        self._last_feedback_deg = None if angle_deg is None else float(angle_deg)

        finished_ids: list[str] = []
        for command_id, pending in self.pending.items():
            if pending.first_feedback_latency_ms is None and int(feedback_ms) > int(pending.tx_ms):
                pending.first_feedback_latency_ms = max(0.0, float(int(feedback_ms) - int(pending.tx_ms)))
                self.feedback_latencies_ms.append(float(pending.first_feedback_latency_ms))
            if (
                pending.motion_latency_ms is None
                and angle_deg is not None
                and pending.baseline_angle_deg is not None
            ):
                moved_deg = abs(_axis_delta(axis, float(angle_deg), float(pending.baseline_angle_deg)))
                if moved_deg >= float(self.motion_threshold_deg):
                    pending.motion_latency_ms = max(0.0, float(int(feedback_ms) - int(pending.tx_ms)))
                    self.motion_latencies_ms.append(float(pending.motion_latency_ms))
                    self.first_motion_steps_deg.append(float(moved_deg))
            if pending.ack_latency_ms is not None and pending.first_feedback_latency_ms is not None and pending.motion_latency_ms is not None:
                finished_ids.append(command_id)

        for command_id in finished_ids:
            self.pending.pop(command_id, None)

        stale_cutoff_ms = int(feedback_ms) - 10000
        stale_ids = [command_id for command_id, pending in self.pending.items() if int(pending.tx_ms) < stale_cutoff_ms]
        for command_id in stale_ids:
            self.pending.pop(command_id, None)

    def build_summary(self, axis: str) -> str:
        resolution_est_deg = _safe_min(self.feedback_angle_steps_deg)
        common_step_deg = None
        if self._step_histogram:
            common_step_deg = self._step_histogram.most_common(1)[0][0]
        return (
            f"{axis} "
            f"cmd_cadence_med={_fmt_ms(_safe_median(self.command_intervals_ms))} "
            f"cmd_step_med={_fmt_deg(_safe_median(self.command_target_steps_deg))} "
            f"cmd_vel_med={_fmt_deg(_safe_median(self.command_velocity_deg_s))}/s "
            f"ack_med={_fmt_ms(_safe_median(self.ack_latencies_ms))} "
            f"fbk_first_med={_fmt_ms(_safe_median(self.feedback_latencies_ms))} "
            f"motion_first_med={_fmt_ms(_safe_median(self.motion_latencies_ms))} "
            f"fbk_cadence_med={_fmt_ms(_safe_median(self.feedback_intervals_ms))} "
            f"fbk_step_min={_fmt_deg(resolution_est_deg)} "
            f"fbk_step_mode={_fmt_deg(common_step_deg)} "
            f"fbk_step_med={_fmt_deg(_safe_median(self.feedback_angle_steps_deg))} "
            f"motion_step_med={_fmt_deg(_safe_median(self.first_motion_steps_deg))}"
        )


class DriveCommandProfiler:
    def __init__(
        self,
        *,
        enabled: bool,
        report_interval_sec: float,
        sample_window: int,
        motion_threshold_deg: float,
    ) -> None:
        self.enabled = bool(enabled)
        self.report_interval_ms = max(1000, int(max(0.5, float(report_interval_sec)) * 1000.0))
        self._last_report_ms: Optional[int] = None
        max_samples = max(50, int(sample_window))
        threshold = max(0.001, float(motion_threshold_deg))
        self._axes = {
            "PAN": _AxisProfile(max_samples=max_samples, motion_threshold_deg=threshold),
            "TILT": _AxisProfile(max_samples=max_samples, motion_threshold_deg=threshold),
        }

    def record_command(
        self,
        *,
        axis: str,
        command_id: str,
        tx_ms: int,
        target_deg: Optional[float],
        velocity_deg_s: Optional[float],
        baseline_angle_deg: Optional[float],
        baseline_feedback_ms: Optional[int],
    ) -> None:
        if not self.enabled:
            return
        axis_name = str(axis or "").upper().strip()
        profile = self._axes.get(axis_name)
        if profile is None:
            return
        profile.record_command(
            command_id=str(command_id),
            tx_ms=int(tx_ms),
            target_deg=target_deg,
            velocity_deg_s=velocity_deg_s,
            baseline_angle_deg=baseline_angle_deg,
            baseline_feedback_ms=baseline_feedback_ms,
        )

    def record_ack(self, *, axis: str, command_id: str, ack_ms: int) -> None:
        if not self.enabled:
            return
        profile = self._axes.get(str(axis or "").upper().strip())
        if profile is None:
            return
        profile.record_ack(command_id=str(command_id), ack_ms=int(ack_ms))

    def record_feedback(self, *, axis: str, feedback_ms: int, angle_deg: Optional[float]) -> None:
        if not self.enabled:
            return
        axis_name = str(axis or "").upper().strip()
        profile = self._axes.get(axis_name)
        if profile is None:
            return
        profile.record_feedback(axis=axis_name, feedback_ms=int(feedback_ms), angle_deg=angle_deg)

    def maybe_build_report(self, now_ms: int) -> Optional[list[str]]:
        if not self.enabled:
            return None
        if self._last_report_ms is not None and (int(now_ms) - int(self._last_report_ms)) < self.report_interval_ms:
            return None
        self._last_report_ms = int(now_ms)
        return [
            "DRIVE PROFILE " + self._axes["PAN"].build_summary("PAN"),
            "DRIVE PROFILE " + self._axes["TILT"].build_summary("TILT"),
        ]
