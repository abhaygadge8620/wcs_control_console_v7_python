import unittest
from unittest.mock import patch

from wcs_hmi.config import JoystickSection
from wcs_hmi.controller.multicast_pygame_joystick import MulticastPygameJoystick


class _FakeSocket:
    def __init__(self) -> None:
        self.memberships = []

    def setsockopt(self, *_args, **_kwargs) -> None:
        if len(_args) >= 3:
            self.memberships.append((_args[0], _args[1], _args[2]))
        return None

    def bind(self, *_args, **_kwargs) -> None:
        return None

    def settimeout(self, *_args, **_kwargs) -> None:
        return None

    def close(self) -> None:
        return None


class _FakeThread:
    def __init__(self, target=None, name=None, daemon=None) -> None:
        self._alive = False

    def start(self) -> None:
        self._alive = True

    def is_alive(self) -> bool:
        return self._alive

    def join(self, timeout=None) -> None:
        self._alive = False


class MulticastPygameJoystickTests(unittest.TestCase):
    def _make_joystick(self) -> MulticastPygameJoystick:
        cfg = JoystickSection(
            joystick_type="MULTICAST_UDP",
            multicast_group_addr="239.255.2.2",
            multicast_port=50101,
            multicast_staleness_ms=1000,
        )
        with patch.object(MulticastPygameJoystick, "_create_socket", return_value=_FakeSocket()):
            with patch("wcs_hmi.controller.multicast_pygame_joystick.threading.Thread", _FakeThread):
                return MulticastPygameJoystick(cfg)

    def test_axes_buttons_and_hats_follow_latest_payload(self) -> None:
        js = self._make_joystick()
        with js._lock:
            js._state.axes = {"x": 0.25, "y": -0.5}
            js._state.thumbwheels = {"thumb_a": 0.75, "thumb_b": -1.5, "thumb_c": 0.1}
            js._state.buttons = {"button_1": 1, "button_2": 0, "trigger_up": 1}
            js._state.hats = {"hat_0": {"x": 1, "y": -1}}
            js._state.connected = True
            js._state.last_packet_monotonic_s = 100.0

        with patch("wcs_hmi.controller.multicast_pygame_joystick.time.monotonic", return_value=100.2):
            self.assertAlmostEqual(js.get_axis(0), 0.25, places=6)
            self.assertAlmostEqual(js.get_axis(1), -0.5, places=6)
            self.assertAlmostEqual(js.get_axis(2), 0.75, places=6)
            self.assertAlmostEqual(js.get_axis(3), -1.0, places=6)
            self.assertEqual(js.get_numbuttons(), 4)
            self.assertEqual(js.get_button(0), 0)
            self.assertEqual(js.get_button(1), 1)
            self.assertEqual(js.get_button(2), 0)
            self.assertEqual(js.get_button(3), 1)
            self.assertEqual(js.get_hat(0), (1, -1))
            self.assertTrue(js.is_connected())

    def test_stale_or_disconnected_state_returns_neutral_values(self) -> None:
        js = self._make_joystick()
        with js._lock:
            js._state.axes = {"x": 0.9}
            js._state.buttons = {"button_1": 1}
            js._state.connected = False
            js._state.last_packet_monotonic_s = 10.0

        with patch("wcs_hmi.controller.multicast_pygame_joystick.time.monotonic", return_value=10.1):
            self.assertFalse(js.is_connected())
            self.assertEqual(js.get_axis(0), 0.0)
            self.assertEqual(js.get_button(0), 0)

        with js._lock:
            js._state.connected = True
            js._state.last_packet_monotonic_s = 10.0

        with patch("wcs_hmi.controller.multicast_pygame_joystick.time.monotonic", return_value=11.5):
            self.assertFalse(js.is_connected())
            self.assertEqual(js.get_hat(0), (0, 0))

    def test_heartbeat_keeps_connection_alive_for_exact_lifetime(self) -> None:
        js = self._make_joystick()
        with js._lock:
            js._state.connected = True
            js._state.heartbeat = 1234.0
            js._state.last_heartbeat_monotonic_s = 10.0
            js._state.last_packet_monotonic_s = 10.0

        with patch("wcs_hmi.controller.multicast_pygame_joystick.time.monotonic", return_value=10.99):
            self.assertTrue(js.is_connected())

        with patch("wcs_hmi.controller.multicast_pygame_joystick.time.monotonic", return_value=11.0):
            self.assertTrue(js.is_connected())

        with patch("wcs_hmi.controller.multicast_pygame_joystick.time.monotonic", return_value=11.01):
            self.assertFalse(js.is_connected())

    def test_heartbeat_takes_precedence_over_older_motion_packets(self) -> None:
        js = self._make_joystick()
        with js._lock:
            js._state.connected = True
            js._state.heartbeat = 42.0
            js._state.last_heartbeat_monotonic_s = 20.0
            js._state.last_packet_monotonic_s = 20.8

        with patch("wcs_hmi.controller.multicast_pygame_joystick.time.monotonic", return_value=21.05):
            self.assertFalse(js.is_connected())

    def test_packets_only_drive_liveness_when_no_heartbeat_has_been_seen(self) -> None:
        js = self._make_joystick()
        with js._lock:
            js._state.connected = True
            js._state.last_packet_monotonic_s = 30.4
            js._state.last_heartbeat_monotonic_s = None

        with patch("wcs_hmi.controller.multicast_pygame_joystick.time.monotonic", return_value=31.0):
            self.assertTrue(js.is_connected())

        with patch("wcs_hmi.controller.multicast_pygame_joystick.time.monotonic", return_value=31.41):
            self.assertFalse(js.is_connected())

    def test_invalid_iface_falls_back_to_default_membership(self) -> None:
        cfg = JoystickSection(
            joystick_type="MULTICAST_UDP",
            multicast_group_addr="239.255.2.2",
            multicast_port=50101,
            multicast_iface="192.168.1.250",
        )
        fake_sock = _FakeSocket()

        original_inet_aton = __import__("socket").inet_aton

        def _fake_inet_aton(addr: str) -> bytes:
            if addr == "192.168.1.250":
                return b"bad!"
            return original_inet_aton(addr)

        def _fake_setsockopt(level, optname, value) -> None:
            if optname == __import__("socket").IP_ADD_MEMBERSHIP and value.endswith(b"bad!"):
                raise OSError(10049, "The requested address is not valid in its context")
            fake_sock.memberships.append((level, optname, value))

        fake_sock.setsockopt = _fake_setsockopt  # type: ignore[method-assign]

        with patch("wcs_hmi.controller.multicast_pygame_joystick.socket.socket", return_value=fake_sock):
            with patch("wcs_hmi.controller.multicast_pygame_joystick.socket.inet_aton", side_effect=_fake_inet_aton):
                with patch("wcs_hmi.controller.multicast_pygame_joystick.threading.Thread", _FakeThread):
                    js = MulticastPygameJoystick(cfg)

        self.assertTrue(any(value.endswith(original_inet_aton("0.0.0.0")) for _, opt, value in fake_sock.memberships if opt == __import__("socket").IP_ADD_MEMBERSHIP))
        js.quit()


if __name__ == "__main__":
    unittest.main()
