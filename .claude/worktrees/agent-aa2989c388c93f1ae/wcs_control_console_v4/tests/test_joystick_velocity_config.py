import tempfile
import unittest

from wcs_hmi.config import AppConfig


class JoystickVelocityConfigTests(unittest.TestCase):
    def _load_from_ini(self, ini_text: str) -> AppConfig:
        with tempfile.NamedTemporaryFile("w", suffix=".ini", delete=False, encoding="utf-8") as f:
            f.write(ini_text)
            path = f.name
        return AppConfig.load(path)

    def test_drive_velocity_loads_from_single_velocity_key(self) -> None:
        cfg = self._load_from_ini(
            """
[drive_pan]
velocity = 5.0

[drive_tilt]
velocity = 120.0
            """.strip()
        )

        self.assertAlmostEqual(cfg.drive_pan.velocity, 5.0, places=6)
        self.assertAlmostEqual(cfg.drive_tilt.velocity, 120.0, places=6)

    def test_drive_velocity_falls_back_to_legacy_keys(self) -> None:
        cfg = self._load_from_ini(
            """
[drive_pan]
velocity_fwd = 5.0
velocity_rev = 7.5
            """.strip()
        )
        self.assertAlmostEqual(cfg.drive_pan.velocity, 5.0, places=6)

    def test_drive_velocity_round_trips_via_save_without_legacy_keys(self) -> None:
        cfg = self._load_from_ini(
            """
[drive_pan]
velocity = 1.25
            """.strip()
        )
        with tempfile.NamedTemporaryFile("w", suffix=".ini", delete=False, encoding="utf-8") as f:
            path = f.name
        cfg.save(path)
        cfg2 = AppConfig.load(path)
        self.assertAlmostEqual(cfg2.drive_pan.velocity, 1.25, places=6)
        with open(path, "r", encoding="utf-8") as saved:
            saved_text = saved.read()
        self.assertIn("velocity = 1.25", saved_text)
        self.assertNotIn("velocity_fwd", saved_text)
        self.assertNotIn("velocity_rev", saved_text)

    def test_home_motion_defaults_to_drive_limits_when_not_configured(self) -> None:
        cfg = self._load_from_ini(
            """
[drive_pan]
velocity = 5.0
accel = 2.5

[drive_tilt]
velocity = 3.0
accel = 1.5
            """.strip()
        )

        self.assertAlmostEqual(cfg.home_pan.velocity, 5.0, places=6)
        self.assertAlmostEqual(cfg.home_pan.accel, 2.5, places=6)
        self.assertAlmostEqual(cfg.home_tilt.velocity, 3.0, places=6)
        self.assertAlmostEqual(cfg.home_tilt.accel, 1.5, places=6)

    def test_home_motion_round_trips_via_save(self) -> None:
        cfg = self._load_from_ini(
            """
[home_pan]
velocity = 1.75
accel = 4.25

[home_tilt]
velocity = 0.8
accel = 1.2
            """.strip()
        )

        with tempfile.NamedTemporaryFile("w", suffix=".ini", delete=False, encoding="utf-8") as f:
            path = f.name
        cfg.save(path)
        cfg2 = AppConfig.load(path)
        self.assertAlmostEqual(cfg2.home_pan.velocity, 1.75, places=6)
        self.assertAlmostEqual(cfg2.home_pan.accel, 4.25, places=6)
        self.assertAlmostEqual(cfg2.home_tilt.velocity, 0.8, places=6)
        self.assertAlmostEqual(cfg2.home_tilt.accel, 1.2, places=6)
        with open(path, "r", encoding="utf-8") as saved:
            saved_text = saved.read()
        self.assertIn("[home_pan]", saved_text)
        self.assertIn("velocity = 1.75", saved_text)
        self.assertIn("accel = 4.25", saved_text)
        self.assertIn("[home_tilt]", saved_text)
        self.assertIn("velocity = 0.8", saved_text)
        self.assertIn("accel = 1.2", saved_text)

    def test_multicast_joystick_config_loads_and_round_trips(self) -> None:
        cfg = self._load_from_ini(
            """
[joystick]
joystick_type = MULTICAST_UDP
multicast_group_addr = 239.255.2.2
multicast_port = 50101
multicast_iface = 192.168.1.10
multicast_staleness_ms = 2500
            """.strip()
        )
        self.assertEqual(cfg.joystick.joystick_type, "MULTICAST_UDP")
        self.assertEqual(cfg.joystick.multicast_group_addr, "239.255.2.2")
        self.assertEqual(cfg.joystick.multicast_port, 50101)
        self.assertEqual(cfg.joystick.multicast_iface, "192.168.1.10")
        self.assertEqual(cfg.joystick.multicast_staleness_ms, 2500)

        with tempfile.NamedTemporaryFile("w", suffix=".ini", delete=False, encoding="utf-8") as f:
            path = f.name
        cfg.save(path)
        cfg2 = AppConfig.load(path)
        self.assertEqual(cfg2.joystick.joystick_type, "MULTICAST_UDP")
        self.assertEqual(cfg2.joystick.multicast_group_addr, "239.255.2.2")
        self.assertEqual(cfg2.joystick.multicast_port, 50101)
        self.assertEqual(cfg2.joystick.multicast_iface, "192.168.1.10")
        self.assertEqual(cfg2.joystick.multicast_staleness_ms, 2500)

    def test_panel_io_config_loads_and_round_trips(self) -> None:
        cfg = self._load_from_ini(
            """
[panel_io]
enabled = true
group_addr = 239.255.2.3
port = 50100
iface = 192.168.1.10
staleness_ms = 1750
            """.strip()
        )
        self.assertTrue(cfg.panel_io.enabled)
        self.assertEqual(cfg.panel_io.group_addr, "239.255.2.3")
        self.assertEqual(cfg.panel_io.port, 50100)
        self.assertEqual(cfg.panel_io.iface, "192.168.1.10")
        self.assertEqual(cfg.panel_io.staleness_ms, 1750)

        with tempfile.NamedTemporaryFile("w", suffix=".ini", delete=False, encoding="utf-8") as f:
            path = f.name
        cfg.save(path)
        cfg2 = AppConfig.load(path)
        self.assertTrue(cfg2.panel_io.enabled)
        self.assertEqual(cfg2.panel_io.group_addr, "239.255.2.3")
        self.assertEqual(cfg2.panel_io.port, 50100)
        self.assertEqual(cfg2.panel_io.iface, "192.168.1.10")
        self.assertEqual(cfg2.panel_io.staleness_ms, 1750)

    def test_tracker_gate_config_loads_and_round_trips(self) -> None:
        cfg = self._load_from_ini(
            """
[tracker_control]
target_arrival_tol_deg = 0.75
target_deadband_deg = 0.02
            """.strip()
        )
        self.assertAlmostEqual(cfg.tracker_control.target_arrival_tol_deg, 0.75, places=6)
        self.assertAlmostEqual(cfg.tracker_control.target_deadband_deg, 0.02, places=6)

        with tempfile.NamedTemporaryFile("w", suffix=".ini", delete=False, encoding="utf-8") as f:
            path = f.name
        cfg.save(path)
        cfg2 = AppConfig.load(path)
        self.assertAlmostEqual(cfg2.tracker_control.target_arrival_tol_deg, 0.75, places=6)
        self.assertAlmostEqual(cfg2.tracker_control.target_deadband_deg, 0.02, places=6)
        with open(path, "r", encoding="utf-8") as saved:
            saved_text = saved.read()
        self.assertIn("target_arrival_tol_deg = 0.75", saved_text)
        self.assertIn("target_deadband_deg = 0.02", saved_text)

    def test_wcs_status_multicast_config_loads_and_round_trips(self) -> None:
        cfg = self._load_from_ini(
            """
[wcs_status_multicast]
enabled = true
group_addr = 239.255.2.7
port = 50107
iface = 192.168.1.10
loopback = false
ttl = 4
cadence_ms = 350
topic_id = 6001
source = test_wcs
instance = WCS-LAB
            """.strip()
        )
        self.assertTrue(cfg.wcs_status_multicast.enabled)
        self.assertEqual(cfg.wcs_status_multicast.group_addr, "239.255.2.7")
        self.assertEqual(cfg.wcs_status_multicast.port, 50107)
        self.assertEqual(cfg.wcs_status_multicast.iface, "192.168.1.10")
        self.assertFalse(cfg.wcs_status_multicast.loopback)
        self.assertEqual(cfg.wcs_status_multicast.ttl, 4)
        self.assertEqual(cfg.wcs_status_multicast.cadence_ms, 350)
        self.assertEqual(cfg.wcs_status_multicast.topic_id, 6001)
        self.assertEqual(cfg.wcs_status_multicast.source, "test_wcs")
        self.assertEqual(cfg.wcs_status_multicast.instance, "WCS-LAB")

        with tempfile.NamedTemporaryFile("w", suffix=".ini", delete=False, encoding="utf-8") as f:
            path = f.name
        cfg.save(path)
        cfg2 = AppConfig.load(path)
        self.assertTrue(cfg2.wcs_status_multicast.enabled)
        self.assertEqual(cfg2.wcs_status_multicast.group_addr, "239.255.2.7")
        self.assertEqual(cfg2.wcs_status_multicast.port, 50107)
        self.assertEqual(cfg2.wcs_status_multicast.iface, "192.168.1.10")
        self.assertFalse(cfg2.wcs_status_multicast.loopback)
        self.assertEqual(cfg2.wcs_status_multicast.ttl, 4)
        self.assertEqual(cfg2.wcs_status_multicast.cadence_ms, 350)
        self.assertEqual(cfg2.wcs_status_multicast.topic_id, 6001)
        self.assertEqual(cfg2.wcs_status_multicast.source, "test_wcs")
        self.assertEqual(cfg2.wcs_status_multicast.instance, "WCS-LAB")


if __name__ == "__main__":
    unittest.main()
