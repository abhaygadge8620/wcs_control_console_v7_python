import json
import time

from modules.multicast_telemetry import TrackerTelemetrySnapshot
from modules.tracker_telemetry_publisher import TrackerTelemetryPublisher


class _FakeSocket:
    def __init__(self) -> None:
        self.sent_packets = []

    def setsockopt(self, *_args, **_kwargs) -> None:
        return None

    def sendto(self, data, addr) -> None:
        self.sent_packets.append((bytes(data), addr))

    def close(self) -> None:
        return None


def _build_snapshot(*, pan_offset_deg: float, tilt_offset_deg: float, frame_id: int, camera_timestamp_us: int):
    return TrackerTelemetrySnapshot(
        active=True,
        track_cam_id=2,
        tracker_ret_x=100,
        tracker_ret_y=120,
        tracker_bb_w=40,
        tracker_bb_h=50,
        pan_deg=12.0,
        tilt_deg=-3.0,
        tracker_pan_offset_deg=float(pan_offset_deg),
        tracker_tilt_offset_deg=float(tilt_offset_deg),
        camera_timestamp_us=int(camera_timestamp_us),
        tracker_valid=True,
        tracker_status="ok",
        tracker_frame_id=int(frame_id),
    )


def test_free_run_publisher_deduplicates_identical_tracker_state(monkeypatch):
    fake_socket = _FakeSocket()
    monkeypatch.setattr("modules.tracker_telemetry_publisher.socket.socket", lambda *_args, **_kwargs: fake_socket)

    publisher = TrackerTelemetryPublisher(group_ip="239.1.1.1", port=50106, publish_mode="free_run")
    try:
        first = _build_snapshot(pan_offset_deg=1.5, tilt_offset_deg=-0.5, frame_id=1, camera_timestamp_us=1_000)
        duplicate = _build_snapshot(pan_offset_deg=1.5, tilt_offset_deg=-0.5, frame_id=1, camera_timestamp_us=1_000)
        updated = _build_snapshot(pan_offset_deg=2.0, tilt_offset_deg=-0.5, frame_id=2, camera_timestamp_us=1_020)

        assert publisher.publish(first) is True
        assert publisher.publish(duplicate) is False
        assert publisher.publish(updated) is True
    finally:
        publisher.close()

    payloads = [json.loads(packet.decode("utf-8")) for packet, _addr in fake_socket.sent_packets]
    assert len(payloads) == 2
    assert payloads[0]["tracker_pan_offset_deg"] == 1.5
    assert payloads[1]["tracker_pan_offset_deg"] == 2.0


def test_cadence_publisher_interpolates_tracker_offsets(monkeypatch):
    fake_socket = _FakeSocket()
    monkeypatch.setattr("modules.tracker_telemetry_publisher.socket.socket", lambda *_args, **_kwargs: fake_socket)

    publisher = TrackerTelemetryPublisher(
        group_ip="239.1.1.1",
        port=50106,
        publish_mode="cadence",
        publish_cadence_hz=50.0,
    )
    try:
        publisher.publish(_build_snapshot(pan_offset_deg=0.0, tilt_offset_deg=0.0, frame_id=1, camera_timestamp_us=1_000))
        time.sleep(0.03)
        publisher.publish(_build_snapshot(pan_offset_deg=10.0, tilt_offset_deg=-4.0, frame_id=2, camera_timestamp_us=1_033))
        time.sleep(0.12)
    finally:
        publisher.close()

    payloads = [json.loads(packet.decode("utf-8")) for packet, _addr in fake_socket.sent_packets]
    pan_offsets = [float(payload["tracker_pan_offset_deg"]) for payload in payloads]
    tilt_offsets = [float(payload["tracker_tilt_offset_deg"]) for payload in payloads]

    assert len(payloads) >= 3
    assert abs(pan_offsets[0] - 0.0) < 1e-6
    assert any(0.0 < value < 10.0 for value in pan_offsets[1:])
    assert abs(pan_offsets[-1] - 10.0) < 1e-3
    assert any(-4.0 < value < 0.0 for value in tilt_offsets[1:])
    assert abs(tilt_offsets[-1] - (-4.0)) < 1e-3
