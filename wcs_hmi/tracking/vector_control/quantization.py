from __future__ import annotations

from dataclasses import dataclass
import math

from wcs_hmi.config import CommandOutputSection, QuantizationSection
from wcs_hmi.units import (
    normalize_command_angle_deg,
    normalize_positive_accel_command_value,
    normalize_positive_velocity_command_value,
)


@dataclass
class QuantizedAxisStep:
    requested_deg: float
    emitted_deg: float
    residual_deg: float
    suppressed_reason: str = ""


@dataclass
class QuantizedAxisMotion:
    velocity_deg_s: float
    accel_deg_s2: float


class ResidualQuantizer:
    def __init__(self, quant_cfg: QuantizationSection, output_cfg: CommandOutputSection) -> None:
        self._quant_cfg = quant_cfg
        self._output_cfg = output_cfg
        self._residual = {"PAN": 0.0, "TILT": 0.0}

    def update_config(self, quant_cfg: QuantizationSection, output_cfg: CommandOutputSection) -> None:
        self._quant_cfg = quant_cfg
        self._output_cfg = output_cfg

    def reset(self) -> None:
        self._residual = {"PAN": 0.0, "TILT": 0.0}

    def residual(self, axis: str) -> float:
        return float(self._residual.get(axis.upper().strip(), 0.0))

    def effective_angle_quantum_deg(self) -> float:
        return max(1e-6, float(self._quant_cfg.angle_quantum_deg))

    def effective_angle_threshold_deg(self) -> float:
        return max(self.effective_angle_quantum_deg(), float(self._quant_cfg.min_effective_angle_deg))

    def normalize_target_deg(self, target_deg: float) -> float:
        return float(normalize_command_angle_deg(target_deg))

    def quantize_step(self, axis: str, desired_step_deg: float) -> QuantizedAxisStep:
        axis_name = axis.upper().strip()
        quantum = self.effective_angle_quantum_deg()
        self._residual[axis_name] = float(self._residual.get(axis_name, 0.0)) + float(desired_step_deg)
        emitted = math.trunc(self._residual[axis_name] / quantum) * quantum
        suppressed_reason = ""
        if abs(emitted) < self.effective_angle_threshold_deg():
            if abs(self._residual[axis_name]) > 0.0:
                suppressed_reason = "below effective angle threshold"
            emitted = 0.0
        self._residual[axis_name] -= emitted
        return QuantizedAxisStep(
            requested_deg=float(desired_step_deg),
            emitted_deg=emitted,
            residual_deg=float(self._residual[axis_name]),
            suppressed_reason=suppressed_reason,
        )

    def quantize_motion(self, velocity_deg_s: float, accel_deg_s2: float) -> QuantizedAxisMotion:
        raw_velocity = abs(float(velocity_deg_s))
        raw_accel = abs(float(accel_deg_s2))
        vel_quantum = max(1e-6, float(self._quant_cfg.velocity_quantum_deg_s))
        acc_quantum = max(1e-6, float(self._quant_cfg.accel_quantum_deg_s2))
        velocity = round(raw_velocity / vel_quantum) * vel_quantum
        accel = round(raw_accel / acc_quantum) * acc_quantum
        velocity = normalize_positive_velocity_command_value(velocity)
        accel = normalize_positive_accel_command_value(accel)
        min_velocity = float(self._quant_cfg.min_effective_velocity_deg_s)
        min_accel = float(self._quant_cfg.min_effective_accel_deg_s2)
        if raw_velocity > 0.0 and velocity < min_velocity:
            velocity = min_velocity
        if raw_accel > 0.0 and accel < min_accel:
            accel = min_accel
        velocity = normalize_positive_velocity_command_value(velocity)
        accel = normalize_positive_accel_command_value(accel)
        if velocity < min_velocity:
            velocity = 0.0
        if accel < min_accel:
            accel = 0.0
        return QuantizedAxisMotion(velocity_deg_s=abs(velocity), accel_deg_s2=abs(accel))
