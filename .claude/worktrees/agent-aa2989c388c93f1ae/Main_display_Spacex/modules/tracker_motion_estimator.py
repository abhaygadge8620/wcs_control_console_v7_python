import math
import statistics
import time
from collections import deque
from dataclasses import replace
from typing import Deque, Optional

from modules.multicast_telemetry import TrackerTelemetrySnapshot


class _AxisAlphaBetaFilter:
    def __init__(self) -> None:
        self.initialized = False
        self.position = 0.0
        self.velocity = 0.0

    def reset(self, position: float) -> None:
        self.initialized = True
        self.position = float(position)
        self.velocity = 0.0

    def predict(self, dt_s: float, velocity_damping: float) -> None:
        if not self.initialized:
            return
        self.velocity *= max(0.0, min(1.0, velocity_damping))
        self.position += self.velocity * dt_s

    def correct(self, measurement: float, dt_s: float, alpha: float, beta: float) -> None:
        if not self.initialized:
            self.reset(measurement)
            return
        innovation = float(measurement) - self.position
        self.position += alpha * innovation
        if dt_s > 1e-6:
            self.velocity += (beta * innovation) / dt_s


class TrackerMotionEstimator:
    def __init__(
        self,
        history_size: int = 5,
        hold_prediction_ms: float = 200.0,
        jump_reinit_factor: float = 2.5,
        steady_gate_px: float = 18.0,
        move_gate_px: float = 36.0,
        size_alpha: float = 0.22,
    ) -> None:
        self._x_filter = _AxisAlphaBetaFilter()
        self._y_filter = _AxisAlphaBetaFilter()
        self._history_x: Deque[float] = deque(maxlen=max(3, int(history_size)))
        self._history_y: Deque[float] = deque(maxlen=max(3, int(history_size)))
        self._hold_prediction_ms = float(hold_prediction_ms)
        self._jump_reinit_factor = float(jump_reinit_factor)
        self._steady_gate_px = float(steady_gate_px)
        self._move_gate_px = float(move_gate_px)
        self._size_alpha = min(max(float(size_alpha), 0.0), 1.0)
        self._current_cam_id: Optional[int] = None
        self._last_filter_ms: Optional[float] = None
        self._last_measurement_ms: Optional[float] = None
        self._last_input_updated_ms: Optional[float] = None
        self._box_w: Optional[float] = None
        self._box_h: Optional[float] = None

    def reset(self) -> None:
        self._x_filter = _AxisAlphaBetaFilter()
        self._y_filter = _AxisAlphaBetaFilter()
        self._history_x.clear()
        self._history_y.clear()
        self._current_cam_id = None
        self._last_filter_ms = None
        self._last_measurement_ms = None
        self._last_input_updated_ms = None
        self._box_w = None
        self._box_h = None

    @staticmethod
    def _has_valid_measurement(snapshot: TrackerTelemetrySnapshot) -> bool:
        return snapshot.tracker_ret_x > 0 and snapshot.tracker_ret_y > 0

    @staticmethod
    def _has_valid_box(snapshot: TrackerTelemetrySnapshot) -> bool:
        return snapshot.tracker_bb_w > 0 and snapshot.tracker_bb_h > 0

    @staticmethod
    def _clamp_dt(dt_s: float) -> float:
        return min(0.15, max(0.01, dt_s))

    def _jump_limit(self, snapshot: TrackerTelemetrySnapshot) -> float:
        if self._has_valid_box(snapshot):
            diagonal = math.hypot(snapshot.tracker_bb_w, snapshot.tracker_bb_h)
            return max(60.0, diagonal * self._jump_reinit_factor)
        return 100.0

    def _smooth_box(self, snapshot: TrackerTelemetrySnapshot) -> tuple[int, int]:
        if not self._has_valid_box(snapshot):
            return snapshot.tracker_bb_w, snapshot.tracker_bb_h
        if self._box_w is None or self._box_h is None:
            self._box_w = float(snapshot.tracker_bb_w)
            self._box_h = float(snapshot.tracker_bb_h)
        else:
            alpha = self._size_alpha
            self._box_w = alpha * float(snapshot.tracker_bb_w) + (1.0 - alpha) * self._box_w
            self._box_h = alpha * float(snapshot.tracker_bb_h) + (1.0 - alpha) * self._box_h
        return int(round(self._box_w)), int(round(self._box_h))

    def _median_measurement(self) -> tuple[float, float]:
        return statistics.median(self._history_x), statistics.median(self._history_y)

    def _spread(self) -> float:
        if len(self._history_x) < 3:
            return 0.0
        spread_x = max(self._history_x) - min(self._history_x)
        spread_y = max(self._history_y) - min(self._history_y)
        return math.hypot(spread_x, spread_y)

    def _reset_from_measurement(self, snapshot: TrackerTelemetrySnapshot, now_ms: float) -> TrackerTelemetrySnapshot:
        self._history_x.clear()
        self._history_y.clear()
        self._history_x.append(float(snapshot.tracker_ret_x))
        self._history_y.append(float(snapshot.tracker_ret_y))
        self._x_filter.reset(snapshot.tracker_ret_x)
        self._y_filter.reset(snapshot.tracker_ret_y)
        self._last_filter_ms = now_ms
        self._last_measurement_ms = now_ms
        self._last_input_updated_ms = snapshot.updated_ms
        output = replace(snapshot)
        output.tracker_bb_w, output.tracker_bb_h = self._smooth_box(snapshot)
        output.updated_ms = now_ms
        return output

    def _predict_only(self, snapshot: TrackerTelemetrySnapshot, now_ms: float) -> TrackerTelemetrySnapshot:
        if not self._x_filter.initialized or not self._y_filter.initialized or self._last_filter_ms is None:
            return snapshot
        if self._last_measurement_ms is None or (now_ms - self._last_measurement_ms) > self._hold_prediction_ms:
            self.reset()
            return snapshot
        dt_s = self._clamp_dt((now_ms - self._last_filter_ms) / 1000.0)
        self._x_filter.predict(dt_s, velocity_damping=0.80)
        self._y_filter.predict(dt_s, velocity_damping=0.80)
        self._last_filter_ms = now_ms

        output = replace(snapshot)
        output.tracker_ret_x = max(0, int(round(self._x_filter.position)))
        output.tracker_ret_y = max(0, int(round(self._y_filter.position)))
        output.tracker_bb_w, output.tracker_bb_h = self._smooth_box(snapshot)
        output.updated_ms = now_ms
        return output

    def update(self, snapshot: TrackerTelemetrySnapshot, now_ms: Optional[float] = None) -> TrackerTelemetrySnapshot:
        if now_ms is None:
            now_ms = time.time() * 1000.0

        if not snapshot.active:
            self.reset()
            return snapshot

        if self._current_cam_id is None:
            self._current_cam_id = snapshot.track_cam_id
        elif snapshot.track_cam_id != self._current_cam_id:
            self.reset()
            self._current_cam_id = snapshot.track_cam_id

        if not self._has_valid_measurement(snapshot):
            return self._predict_only(snapshot, now_ms)

        if not self._x_filter.initialized or not self._y_filter.initialized:
            return self._reset_from_measurement(snapshot, now_ms)

        if self._last_input_updated_ms is not None and snapshot.updated_ms == self._last_input_updated_ms:
            return self._predict_only(snapshot, now_ms)

        dt_s = self._clamp_dt((now_ms - self._last_filter_ms) / 1000.0) if self._last_filter_ms is not None else (1.0 / 30.0)
        self._x_filter.predict(dt_s, velocity_damping=0.86)
        self._y_filter.predict(dt_s, velocity_damping=0.86)

        innovation_mag = math.hypot(
            float(snapshot.tracker_ret_x) - self._x_filter.position,
            float(snapshot.tracker_ret_y) - self._y_filter.position,
        )
        if innovation_mag > self._jump_limit(snapshot):
            return self._reset_from_measurement(snapshot, now_ms)

        self._history_x.append(float(snapshot.tracker_ret_x))
        self._history_y.append(float(snapshot.tracker_ret_y))
        meas_x, meas_y = self._median_measurement()
        spread = self._spread()
        filtered_speed = math.hypot(self._x_filter.velocity, self._y_filter.velocity)

        if spread >= self._move_gate_px or innovation_mag >= self._move_gate_px:
            alpha = 0.34
            beta = 0.055
        elif spread >= self._steady_gate_px or innovation_mag >= self._steady_gate_px or filtered_speed >= 18.0:
            alpha = 0.18
            beta = 0.02
        else:
            alpha = 0.07
            beta = 0.004

        self._x_filter.correct(meas_x, dt_s, alpha, beta)
        self._y_filter.correct(meas_y, dt_s, alpha, beta)

        self._last_filter_ms = now_ms
        self._last_measurement_ms = now_ms
        self._last_input_updated_ms = snapshot.updated_ms

        output = replace(snapshot)
        output.tracker_ret_x = max(0, int(round(self._x_filter.position)))
        output.tracker_ret_y = max(0, int(round(self._y_filter.position)))
        output.tracker_bb_w, output.tracker_bb_h = self._smooth_box(snapshot)
        output.updated_ms = now_ms
        return output
