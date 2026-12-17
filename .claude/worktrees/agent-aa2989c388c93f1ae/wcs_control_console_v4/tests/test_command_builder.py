import unittest

from wcs_hmi.config import AppConfig
from wcs_hmi.controller.command_builder import (
    CommandBuilder,
    CommandRequest,
    MOTION_SOURCE_JOYSTICK,
    MOTION_SOURCE_NORMAL,
    MOTION_SOURCE_TRACKING,
)
from wcs_hmi.telemetry.structs import TelemetryStructs


class CommandBuilderTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.structs = TelemetryStructs.load_from_file("multicast_telemetry_structs.json")

    def setUp(self) -> None:
        self.builder = CommandBuilder(AppConfig(), self.structs)

    def test_absolute_degree_move_uses_move_to_position_deg(self) -> None:
        payload = self.builder.build(
            self.builder.cmd_move_to_position_deg(
                "PAN", 10.0, 5.0, 2.0, 2.0, motion_source=MOTION_SOURCE_TRACKING
            )
        )

        self.assertEqual(payload["name"], "MoveToPositionDeg")
        self.assertEqual(
            payload["body"],
            {
                "axis": "PAN",
                "target_deg": 10.0,
                "velocity": 5.0,
                "accel": 2.0,
                "decel": 2.0,
                "motion_source": MOTION_SOURCE_TRACKING,
            },
        )

    def test_builds_per_axis_motion_payload(self) -> None:
        req = self.builder.cmd_motion_per_axis(
            "MoveToPositionDeg",
            pan={"target_deg": 15.0, "velocity": 5.0, "accel": 2.0, "decel": 2.0},
            tilt={"target_deg": -3.0, "velocity": 2.0, "accel": 1.0, "decel": 1.0},
            motion_source=MOTION_SOURCE_JOYSTICK,
        )

        payload = self.builder.build(req)

        self.assertEqual(payload["body"]["axis"], "BOTH")
        self.assertEqual(payload["body"]["motion_source"], MOTION_SOURCE_JOYSTICK)
        self.assertNotIn("target_deg", payload["body"])
        self.assertEqual(payload["body"]["pan"]["target_deg"], 15.0)
        self.assertEqual(payload["body"]["tilt"]["target_deg"], -3.0)

    def test_halt_includes_motion_source(self) -> None:
        payload = self.builder.build(self.builder.cmd_halt("PAN", motion_source=MOTION_SOURCE_NORMAL))

        self.assertEqual(payload["name"], "Halt")
        self.assertEqual(payload["body"], {"axis": "PAN", "motion_source": MOTION_SOURCE_NORMAL})

    def test_builds_pan_only_per_axis_motion_payload(self) -> None:
        req = self.builder.cmd_motion_per_axis(
            "MoveToPositionDeg",
            pan={"target_deg": 12.0, "velocity": 4.0},
        )

        payload = self.builder.build(req)

        self.assertEqual(payload["body"], {"pan": {"target_deg": 12.0, "velocity": 4.0}, "axis": "BOTH"})

    def test_rejects_mixed_shared_and_per_axis_motion_fields(self) -> None:
        with self.assertRaisesRegex(ValueError, "cannot mix shared motion fields"):
            self.builder.build(
                CommandRequest(
                    "MoveToPositionDeg",
                    axis="BOTH",
                    body={"target_deg": 5.0, "pan": {"target_deg": 10.0}},
                )
            )

    def test_rejects_wrong_axis_mode_for_per_axis_motion(self) -> None:
        with self.assertRaisesRegex(ValueError, "require axis=BOTH or axis=3"):
            self.builder.build(
                CommandRequest(
                    name="MoveToPositionDeg",
                    axis="PAN",
                    body={"pan": {"target_deg": 10.0}},
                )
            )


if __name__ == "__main__":
    unittest.main()
