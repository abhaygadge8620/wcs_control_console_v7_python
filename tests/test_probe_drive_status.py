from __future__ import annotations

from tools.probe_drive_status import extract_axis_status_event


def test_extract_axis_status_event_pan_faults():
    payload = {
        "v": 1,
        "type": "Event",
        "name": "TelemetryPeriodic",
        "body": {
            "axis": 2,
            "fault_raw": 160,
            "fault_bits": {
                "drive_disable": True,
                "motion_complete": False,
            },
        },
    }

    event = extract_axis_status_event(payload, topic_id=45114, seq=123, timestamp_ms=1000, rx_time_ms=1015)

    assert event is not None
    assert event.axis == "PAN"
    assert event.drive_disabled is True
    assert event.motion_complete is False
    assert event.fault_raw == 160


def test_extract_axis_status_event_tilt_motion_complete():
    payload = {
        "v": 1,
        "type": "Event",
        "name": "TelemetryPeriodic",
        "body": {
            "axis": 1,
            "fault_raw": 8192,
            "fault_bits": {
                "drive_disable": 0,
                "motion_complete": 1,
            },
        },
    }

    event = extract_axis_status_event(payload, topic_id=16262, seq=55, timestamp_ms=2000, rx_time_ms=2010)

    assert event is not None
    assert event.axis == "TILT"
    assert event.drive_disabled is False
    assert event.motion_complete is True
    assert event.fault_raw == 8192


def test_extract_axis_status_event_ignores_non_periodic_payloads():
    payload = {
        "type": "continuous",
        "axis": 2,
        "angle_feedback": 123,
    }

    event = extract_axis_status_event(payload, topic_id=25217, seq=9, timestamp_ms=3000, rx_time_ms=3005)

    assert event is None
