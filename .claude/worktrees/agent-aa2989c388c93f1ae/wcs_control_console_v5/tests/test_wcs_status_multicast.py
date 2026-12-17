import unittest

from wcs_hmi.config import AppConfig
from wcs_hmi.model.drive_state import DriveStateModel
from wcs_hmi.telemetry.structs import TelemetryStructs
from wcs_hmi.transport.wcs_status_multicast import WcsStatusMulticastPublisher


class _DummyEventLog:
    def info(self, _msg: str) -> None:
        pass

    def warn(self, _msg: str) -> None:
        pass


def _make_structs() -> TelemetryStructs:
    raw = {
        "_constants": {
            "TRANSPORT_MAGIC": {"value_u32_hex": "0x4C435531"},
            "TRANSPORT_VERSION": {"value_u16": 1},
            "TRANSPORT_HEADER_LEN_BYTES": {"value_u32": 24},
        },
        "FaultStatus_t": {
            "fields": [
                {"name": "system_ok", "type": "uint8_t", "size_in_bytes": 1},
                {"name": "drive_disable", "type": "uint8_t", "size_in_bytes": 1},
                {"name": "motion_error", "type": "uint8_t", "size_in_bytes": 1},
            ]
        },
        "DriveAxisState": {
            "fields": [
                {"name": "velocity", "type": "float", "size_in_bytes": 4},
                {"name": "accel", "type": "float", "size_in_bytes": 4},
                {"name": "decel", "type": "float", "size_in_bytes": 4},
                {"name": "target_deg", "type": "float", "size_in_bytes": 4},
                {"name": "target_pos", "type": "float", "size_in_bytes": 4},
            ]
        },
    }
    return TelemetryStructs(raw)


class WcsStatusMulticastTests(unittest.TestCase):
    def test_build_payload_includes_configured_header_and_axis_state(self) -> None:
        cfg = AppConfig()
        cfg.app.simulated_telemetry = False
        cfg.wcs_status_multicast.port = 50107
        cfg.wcs_status_multicast.topic_id = 6001
        cfg.wcs_status_multicast.source = "test_wcs"
        cfg.wcs_status_multicast.instance = "WCS-TEST"

        model = DriveStateModel(cfg, _make_structs(), _DummyEventLog())
        model.link_state = "OK"
        model.pan.enabled = True
        model.pan.locked = None
        model.pan.lock_state_text = "UNKNOWN"
        model.pan.actual_deg = 12.5
        model.pan.commanded_deg = 13.0
        model.pan.velocity = 1.2
        model.pan.comms.stale = False
        model.pan.comms.last_rx_time_ms = 1000
        model.pan.comms.last_topic_id = 100
        model.pan.comms.last_seq = 10
        model.tilt.enabled = True
        model.tilt.actual_deg = -1.0
        model.tilt.commanded_deg = -1.0
        model.tilt.velocity = 0.0
        model.tilt.comms.stale = False
        model.tilt.comms.last_rx_time_ms = 1050
        model.tilt.comms.last_topic_id = 101
        model.tilt.comms.last_seq = 11
        model.tracker.last_rx_time_ms = 1100
        model.tracker.stale = False
        model.camera.last_rx_time_ms = 1100
        model.camera.stale = False
        model.imu.last_rx_time_ms = 1100
        model.imu.stale = False

        publisher = WcsStatusMulticastPublisher(
            cfg=cfg,
            structs=_make_structs(),
            model=model,
            status_provider=lambda: {
                "panel": {"connected": True, "description": "CONNECTED", "last_rx_time_ms": 1090},
                "joystick": {"connected": True, "description": "CONNECTED", "last_rx_time_ms": None},
                "control": {
                    "slew_source": "TRACKER",
                    "tracker_mode": "TRACKING",
                    "tracker_profile": "STATIC ACQUIRE",
                    "tracker_enabled": True,
                    "tracker_reason": "TRACKING",
                    "motion_permitted": True,
                    "estop_active": False,
                    "push_button_interlock_ok": True,
                },
                "motion": {"PAN": True, "TILT": False},
            },
            event_log=_DummyEventLog(),
        )

        payload = publisher._build_payload(now_ms=1200, seq=7)
        self.assertEqual(payload["header"]["topic"], "WcsStatus")
        self.assertEqual(payload["header"]["topic_id"], 6001)
        self.assertEqual(payload["header"]["seq"], 7)
        self.assertEqual(payload["header"]["source"], "test_wcs")
        self.assertEqual(payload["header"]["instance"], "WCS-TEST")
        self.assertEqual(payload["system"]["condition"], "OK")
        self.assertEqual(payload["control"]["tracker_mode"], "TRACKING")
        self.assertEqual(payload["control"]["tracker_profile"], "STATIC ACQUIRE")
        self.assertEqual(payload["axes"]["pan"]["moving"], True)
        self.assertIsNone(payload["axes"]["pan"]["locked"])
        self.assertEqual(payload["axes"]["pan"]["lock_state"], "UNKNOWN")
        self.assertEqual(payload["axes"]["pan"]["actual_deg"], 12.5)
        self.assertEqual(payload["axes"]["pan"]["last_topic_id"], 100)
        self.assertEqual(payload["axes"]["tilt"]["moving"], False)
        self.assertEqual(payload["links"]["tracker_telemetry"]["state"], "OK")


if __name__ == "__main__":
    unittest.main()
