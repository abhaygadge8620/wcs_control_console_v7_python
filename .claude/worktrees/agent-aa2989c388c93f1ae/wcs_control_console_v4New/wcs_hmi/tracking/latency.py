from __future__ import annotations

from dataclasses import dataclass

from wcs_hmi.tracking.types import MountAxisFeedback, TrackingInputSample


@dataclass
class LiveLatencyDetails:
    configured_lead_sec: float
    resolved_lead_sec: float
    sample_age_sec: float
    wcs_processing_latency_sec: float
    wcs_tx_queue_latency_sec: float
    feedback_age_sec: float
    feedback_timestamp_source: str
    feedback_timestamp_valid_for_latency: bool
    fallback_reason: str = ""


class LatencyPredictor:
    """Resolve the single active latency budget for visual-rate tracking."""

    def __init__(self, cfg: object) -> None:
        self._cfg = cfg

    def lead_time_sec(self) -> float:
        latency = getattr(self._cfg, "tracking_latency", None)
        if latency is None:
            return 0.0
        return max(
            0.0,
            float(getattr(latency, "upstream_tracker_latency_sec", 0.0))
            + float(getattr(latency, "processing_latency_sec", 0.0))
            + float(getattr(latency, "tracker_filter_latency_sec", 0.0))
            + float(getattr(latency, "command_transport_latency_sec", 0.0))
            + float(getattr(latency, "drive_response_latency_sec", 0.0)),
        )

    def _max_live_lead_sec(self) -> float:
        tracker_control = getattr(self._cfg, "tracker_control", None)
        configured = None
        if tracker_control is not None:
            configured = getattr(tracker_control, "max_live_latency_comp_sec", None)
        try:
            return max(0.05, float(configured)) if configured is not None else 0.30
        except Exception:
            return 0.30

    def live_lead_details(
        self,
        sample: TrackingInputSample | None,
        *,
        now_sec: float,
        pan_mount: MountAxisFeedback | None = None,
        tilt_mount: MountAxisFeedback | None = None,
    ) -> LiveLatencyDetails:
        configured = float(self.lead_time_sec())
        latency = getattr(self._cfg, "tracking_latency", None)
        if latency is None or sample is None:
            return LiveLatencyDetails(
                configured_lead_sec=configured,
                resolved_lead_sec=configured,
                sample_age_sec=0.0,
                wcs_processing_latency_sec=0.0,
                wcs_tx_queue_latency_sec=0.0,
                feedback_age_sec=0.0,
                feedback_timestamp_source="missing",
                feedback_timestamp_valid_for_latency=False,
                fallback_reason="missing_sample_or_latency_cfg",
            )
        sample_age_sec = getattr(sample, "sample_age_sec", None)
        if sample_age_sec is None:
            return LiveLatencyDetails(
                configured_lead_sec=configured,
                resolved_lead_sec=configured,
                sample_age_sec=0.0,
                wcs_processing_latency_sec=float(getattr(sample, "wcs_processing_latency_sec", 0.0) or 0.0),
                wcs_tx_queue_latency_sec=float(getattr(sample, "wcs_tx_queue_latency_sec", 0.0) or 0.0),
                feedback_age_sec=0.0,
                feedback_timestamp_source="missing",
                feedback_timestamp_valid_for_latency=False,
                fallback_reason="missing_sample_age",
            )
        wcs_processing_latency_sec = float(getattr(sample, "wcs_processing_latency_sec", 0.0) or 0.0)
        wcs_tx_queue_latency_sec = float(getattr(sample, "wcs_tx_queue_latency_sec", 0.0) or 0.0)
        feedback_age_sec = 0.0
        feedback_timestamp_source = "missing"
        feedback_timestamp_valid_for_latency = False
        for mount in (pan_mount, tilt_mount):
            if mount is None:
                continue
            if bool(getattr(mount, "timestamp_valid_for_latency", False)):
                try:
                    age = max(0.0, float(now_sec) - float(mount.timestamp_sec))
                except Exception:
                    age = 0.0
                if (not feedback_timestamp_valid_for_latency) or age > feedback_age_sec:
                    feedback_age_sec = float(age)
                    feedback_timestamp_source = str(getattr(mount, "timestamp_source", "unknown") or "unknown")
                    feedback_timestamp_valid_for_latency = True
            elif feedback_timestamp_source == "missing":
                feedback_timestamp_source = str(getattr(mount, "timestamp_source", "unknown") or "unknown")
        raw_lead_sec = max(
            0.0,
            float(sample_age_sec) + wcs_processing_latency_sec + wcs_tx_queue_latency_sec + feedback_age_sec,
        )
        max_live_lead_sec = self._max_live_lead_sec()
        fallback_reason = ""
        resolved = raw_lead_sec
        if not feedback_timestamp_valid_for_latency:
            resolved = configured
            fallback_reason = "invalid_feedback_timestamp"
        elif raw_lead_sec > max_live_lead_sec:
            resolved = configured
            fallback_reason = "lead_exceeds_guard"
        return LiveLatencyDetails(
            configured_lead_sec=configured,
            resolved_lead_sec=float(resolved),
            sample_age_sec=float(sample_age_sec),
            wcs_processing_latency_sec=wcs_processing_latency_sec,
            wcs_tx_queue_latency_sec=wcs_tx_queue_latency_sec,
            feedback_age_sec=feedback_age_sec,
            feedback_timestamp_source=feedback_timestamp_source,
            feedback_timestamp_valid_for_latency=feedback_timestamp_valid_for_latency,
            fallback_reason=fallback_reason,
        )

    def live_lead_time_sec(
        self,
        sample: TrackingInputSample | None,
        *,
        now_sec: float,
        pan_mount: MountAxisFeedback | None = None,
        tilt_mount: MountAxisFeedback | None = None,
    ) -> float:
        return float(
            self.live_lead_details(
                sample,
                now_sec=now_sec,
                pan_mount=pan_mount,
                tilt_mount=tilt_mount,
            ).resolved_lead_sec
        )
