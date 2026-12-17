import unittest
from pathlib import Path
from types import SimpleNamespace

from wcs_hmi.config import AppConfig
from wcs_hmi.model.drive_state import DriveStateModel
from wcs_hmi.telemetry.structs import TelemetryStructs
from wcs_hmi.wcs_log.event_log import EventLog


def _load_structs() -> TelemetryStructs:
    path = Path(__file__).resolve().parents[1] / "multicast_telemetry_structs.json"
    return TelemetryStructs.load_from_file(str(path))


class DriveStateLcuTelemetryTests(unittest.TestCase):
    def _make_model(self) -> DriveStateModel:
        return DriveStateModel(AppConfig(), _load_structs(), EventLog())

    def test_continuous_angle_feedback_updates_actual_deg_directly(self) -> None:
        model = self._make_model()

        meta = SimpleNamespace(topic_id=100, seq=7, timestamp_ms=11, rx_time_ms=12)
        payload = {
            "type": "continuous",
            "axis": 2,
            "actual_pos_mm": 0.0,
            "angle_feedback": -4500,
            "angle_feedback_register": "ABS_POSITION",
            "pos_mm": 0.0,
            "rpm": 0.0,
            "io_status": 0,
        }

        model.on_telemetry(meta, payload)

        self.assertAlmostEqual(model.pan.actual_deg, -45.0, places=6)
        self.assertAlmostEqual(model.pan.angle_feedback_deg, -45.0, places=6)
        self.assertEqual(model.pan.angle_feedback_register, "ABS_POSITION")
        self.assertEqual(model.pan.comms.last_seq, 7)

    def test_periodic_angle_feedback_decodes_centi_degrees(self) -> None:
        model = self._make_model()

        meta = SimpleNamespace(topic_id=100, seq=3, timestamp_ms=21, rx_time_ms=22)
        payload = {
            "name": "TelemetryPeriodic",
            "body": {
                "axis": 1,
                "angle_feedback": -999,
                "angle_feedback_register": "ABS_POSITION",
            },
        }

        model.on_telemetry(meta, payload)

        self.assertAlmostEqual(model.tilt.actual_deg, -9.99, places=6)
        self.assertAlmostEqual(model.tilt.angle_feedback_deg, -9.99, places=6)
        self.assertEqual(model.tilt.angle_feedback_register, "ABS_POSITION")

    def test_periodic_lock_status_updates_axis_lock_state(self) -> None:
        model = self._make_model()

        meta = SimpleNamespace(topic_id=100, seq=4, timestamp_ms=24, rx_time_ms=25)
        payload = {
            "name": "TelemetryPeriodic",
            "body": {
                "axis": 2,
                "lock_status": {
                    "connected": True,
                    "di_valid": True,
                    "pan": {"state": "LOCKED", "valid": True, "sensor_a": 0, "sensor_b": 0},
                    "tilt": {"state": "UNLOCKED", "valid": True, "sensor_a": 1, "sensor_b": 1},
                },
            },
        }

        model.on_telemetry(meta, payload)

        self.assertTrue(model.pan.locked)
        self.assertEqual(model.pan.lock_state_text, "LOCKED")
        self.assertEqual(model.pan.lock_sensor_a, 0)
        self.assertEqual(model.pan.lock_sensor_b, 0)

    def test_continuous_angle_feedback_decodes_centi_degrees(self) -> None:
        model = self._make_model()

        meta = SimpleNamespace(topic_id=100, seq=9, timestamp_ms=31, rx_time_ms=32)
        payload = {
            "type": "continuous",
            "axis": 2,
            "actual_pos_mm": 44.709999084472656,
            "angle_feedback": 4471,
            "angle_feedback_register": "ABS_POSITION",
            "pos_mm": 44.979999542236328,
            "rpm": 0,
            "io_status": 50176,
        }

        model.on_telemetry(meta, payload)

        self.assertAlmostEqual(model.pan.actual_deg, 44.71, places=6)
        self.assertAlmostEqual(model.pan.angle_feedback_deg, 44.71, places=6)
        self.assertEqual(model.pan.angle_feedback_register, "ABS_POSITION")

    def test_zero_speed_feedback_falls_back_to_angle_delta_rate(self) -> None:
        model = self._make_model()

        first_meta = SimpleNamespace(topic_id=100, seq=20, timestamp_ms=1000, rx_time_ms=1000)
        second_meta = SimpleNamespace(topic_id=100, seq=21, timestamp_ms=1100, rx_time_ms=1100)

        model.on_telemetry(
            first_meta,
            {
                "type": "continuous",
                "axis": 2,
                "angle_feedback": -1000,
                "angle_feedback_register": "POS_DEG",
                "speed_feedback_deg_s": 0.0,
                "io_status": 0,
            },
        )
        model.on_telemetry(
            second_meta,
            {
                "type": "continuous",
                "axis": 2,
                "angle_feedback": -950,
                "angle_feedback_register": "POS_DEG",
                "speed_feedback_deg_s": 0.0,
                "io_status": 0,
            },
        )

        self.assertAlmostEqual(model.pan.actual_deg, -9.5, places=6)
        self.assertAlmostEqual(model.pan.feedback_velocity_deg_s, 5.0, places=6)

    def test_dio_lock_status_updates_both_axes_and_keeps_unknown_unknown(self) -> None:
        model = self._make_model()

        meta = SimpleNamespace(topic_id=100, seq=12, timestamp_ms=51, rx_time_ms=52)
        payload = {
            "name": "TelemetryDioContinuous",
            "body": {
                "dio_connected": True,
                "di_bits": 0,
                "do_bits": 0,
                "lock_status": {
                    "connected": True,
                    "di_valid": True,
                    "pan": {"state": "INTERMEDIATE", "valid": True, "sensor_a": 1, "sensor_b": 0},
                    "tilt": {"state": "UNKNOWN", "valid": False, "sensor_a": 0, "sensor_b": 1},
                },
            },
        }

        model.on_telemetry(meta, payload)

        self.assertIsNone(model.pan.locked)
        self.assertEqual(model.pan.lock_state_text, "INTERMEDIATE")
        self.assertIsNone(model.tilt.locked)
        self.assertEqual(model.tilt.lock_state_text, "UNKNOWN")

    def test_configured_actual_deg_path_decodes_centi_degrees_for_pan(self) -> None:
        model = self._make_model()

        meta = SimpleNamespace(topic_id=101, seq=10, timestamp_ms=41, rx_time_ms=42)
        payload = {
            "axes": {
                "PAN": {
                    "state": {
                        "target_pos": 4471,
                    },
                    "faults": {},
                }
            }
        }

        model.on_telemetry(meta, payload)

        self.assertAlmostEqual(model.pan.actual_deg, 44.71, places=6)

    def test_tracker_metadata_fields_are_stored_when_present(self) -> None:
        model = self._make_model()

        model.on_tracker_telemetry(
            {
                "tracker_valid": False,
                "tracker_status": "LOST",
                "tracker_age_ms": 321,
                "tracker_frame_id": 55,
                "tracker_camera_id": 2,
                "tracker_hfov_deg": 7.5,
                "tracker_vfov_deg": 4.2,
            }
        )

        self.assertFalse(model.tracker.tracker_valid)
        self.assertEqual(model.tracker.tracker_status, "LOST")
        self.assertEqual(model.tracker.tracker_age_ms, 321)
        self.assertEqual(model.tracker.tracker_frame_id, 55)
        self.assertEqual(model.tracker.tracker_camera_id, 2)
        self.assertEqual(model.tracker.tracker_hfov_deg, 7.5)
        self.assertEqual(model.tracker.tracker_vfov_deg, 4.2)


if __name__ == "__main__":
    unittest.main()
