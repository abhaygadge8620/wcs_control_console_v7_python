"""
@file       selector.py
@brief      Bounded TD target cache (dedup/ordering/staleness) and nearest-target selection.
"""

from __future__ import annotations

import math
from collections import OrderedDict, deque
from typing import Dict, Iterable, List, Optional, Tuple

from wcs_hmi.td.coordinate import (
    ConversionConfig,
    ConversionError,
    PoseUnavailableError,
    check_drive_limits,
    convert,
)
from wcs_hmi.td.models import Candidate, DriveFeedback, TargetRecord

METRIC_ANGULAR = "angular_distance_from_current_pointing"
METRIC_MOUNT_DISTANCE = "distance_from_mount"

# Allow small clock skew for "future" timestamps (seconds).
_FUTURE_TOLERANCE_S = 0.5


class TargetCache:
    """
    Latest record per target_id, bounded to ``max_targets`` (oldest-received evicted).

    Rejections (returned as reason strings): duplicate (same target_id + timestamp),
    out-of-order (older than the newest accepted record for that target), stale on
    arrival (source timestamp older than ``data_timeout_s``), timestamp in the future.
    Staleness compares the source timestamp with the local clock, so the source
    must be time-synchronised (NTP/PTP).
    """

    def __init__(self, max_targets: int, data_timeout_s: float) -> None:
        self._max = max(1, int(max_targets))
        self._timeout_s = max(0.001, float(data_timeout_s))
        self._records: "OrderedDict[str, TargetRecord]" = OrderedDict()
        self._seen_keys: "deque[Tuple[str, float]]" = deque(maxlen=self._max * 8)
        self._seen_set: set = set()

    def __len__(self) -> int:
        return len(self._records)

    def clear(self) -> None:
        self._records.clear()
        self._seen_keys.clear()
        self._seen_set.clear()

    def reconfigure(self, max_targets: int, data_timeout_s: float) -> None:
        self._max = max(1, int(max_targets))
        self._timeout_s = max(0.001, float(data_timeout_s))
        while len(self._records) > self._max:
            self._records.popitem(last=False)
        self._seen_keys = deque(self._seen_keys, maxlen=self._max * 8)

    def _remember(self, key: Tuple[str, float]) -> None:
        if len(self._seen_keys) == self._seen_keys.maxlen:
            old = self._seen_keys[0]
            self._seen_set.discard(old)
        self._seen_keys.append(key)
        self._seen_set.add(key)

    def ingest(self, record: TargetRecord, now: float) -> Tuple[bool, str]:
        key = (record.target_id, float(record.timestamp))
        if key in self._seen_set:
            return False, "duplicate (same target_id and timestamp)"
        age = float(now) - float(record.timestamp)
        if age < -_FUTURE_TOLERANCE_S:
            return False, f"timestamp {-age:.2f}s in the future (clock not synchronised?)"
        if age > self._timeout_s:
            return False, f"stale on arrival (age {age:.2f}s > {self._timeout_s:.2f}s)"
        previous = self._records.get(record.target_id)
        if previous is not None and float(record.timestamp) < float(previous.timestamp):
            return False, "out-of-order timestamp (older than last accepted report)"
        self._remember(key)
        self._records.pop(record.target_id, None)
        self._records[record.target_id] = record
        while len(self._records) > self._max:
            self._records.popitem(last=False)
        return True, ""

    def get(self, target_id: str) -> Optional[TargetRecord]:
        return self._records.get(target_id)

    def is_fresh(self, record: TargetRecord, now: float) -> bool:
        return (float(now) - float(record.timestamp)) <= self._timeout_s

    def fresh_records(self, now: float) -> List[TargetRecord]:
        return [r for r in self._records.values() if self.is_fresh(r, now)]

    def expire(self, now: float) -> int:
        stale_ids = [tid for tid, r in self._records.items() if not self.is_fresh(r, now)]
        for tid in stale_ids:
            self._records.pop(tid, None)
        return len(stale_ids)


def build_candidate(
    record: TargetRecord,
    conv: ConversionConfig,
    pan_limits: Tuple[float, float],
    tilt_limits: Tuple[float, float],
) -> Candidate:
    try:
        solution = convert(record, conv)
    except PoseUnavailableError as exc:
        # Moving ship: heading/position missing, stale or invalid. Never guessed.
        return Candidate(record=record, solution=None, usable=False, reason=str(exc))
    except ConversionError as exc:
        return Candidate(record=record, solution=None, usable=False, reason=f"not convertible: {exc}")
    limit_reason = check_drive_limits(solution.pan_deg, solution.tilt_deg, pan_limits, tilt_limits)
    return Candidate(
        record=record,
        solution=solution,
        usable=not limit_reason,
        reason=limit_reason,
        in_limits=not limit_reason,
    )


def _distance(candidate: Candidate, metric: str, feedback: Optional[DriveFeedback]) -> Tuple[Optional[float], str]:
    sol = candidate.solution
    if sol is None:
        return None, ""
    if metric == METRIC_ANGULAR:
        if feedback is None or not feedback.valid or feedback.pan_deg is None or feedback.tilt_deg is None:
            return None, ""
        d_pan = float(sol.pan_deg) - float(feedback.pan_deg)
        d_tilt = float(sol.tilt_deg) - float(feedback.tilt_deg)
        return math.hypot(d_pan, d_tilt), "drive-axis angular distance from current pointing (deg)"
    if metric == METRIC_MOUNT_DISTANCE:
        if sol.range_m is not None and sol.elevation_deg is not None:
            return float(sol.range_m), "3D slant distance from mount (m)"
        if sol.horizontal_m is not None:
            return float(sol.horizontal_m), "horizontal distance from mount (m)"
        if sol.range_m is not None:
            return float(sol.range_m), "reported range from mount (m, 2D input)"
        return None, ""
    return None, ""


def select_nearest(
    candidates: Iterable[Candidate], metric: str, feedback: Optional[DriveFeedback]
) -> Tuple[Optional[Candidate], str]:
    """
    Pick the nearest usable candidate. Ties break deterministically by target_id,
    then timestamp. Returns (candidate|None, reason-when-none).
    """
    scored: List[Tuple[float, str, float, Candidate]] = []
    any_usable = False
    for cand in candidates:
        if not cand.usable:
            continue
        any_usable = True
        value, label = _distance(cand, metric, feedback)
        if value is None:
            continue
        scored.append(
            (
                round(float(value), 9),
                cand.record.target_id,
                float(cand.record.timestamp),
                Candidate(
                    record=cand.record,
                    solution=cand.solution,
                    usable=cand.usable,
                    reason=cand.reason,
                    in_limits=cand.in_limits,
                    distance_value=float(value),
                    distance_label=label,
                ),
            )
        )
    if not scored:
        if any_usable and metric == METRIC_ANGULAR:
            return None, "drive feedback unavailable for angular selection"
        return None, "no usable target"
    scored.sort(key=lambda item: (item[0], item[1], item[2]))
    return scored[0][3], ""
