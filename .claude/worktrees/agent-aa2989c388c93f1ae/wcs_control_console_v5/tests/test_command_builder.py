import unittest

from wcs_hmi.config import AppConfig
from wcs_hmi.controller.command_builder import CommandBuilder, MOTION_SOURCE_NORMAL, MOTION_SOURCE_TRACKING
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

    def test_halt_includes_motion_source(self) -> None:
        payload = self.builder.build(self.builder.cmd_halt("PAN", motion_source=MOTION_SOURCE_NORMAL))

        self.assertEqual(payload["name"], "Halt")
        self.assertEqual(payload["body"], {"axis": "PAN", "motion_source": MOTION_SOURCE_NORMAL})


if __name__ == "__main__":
    unittest.main()
