import json
import socket
import unittest
from unittest.mock import patch

from wcs_hmi.config import PanelIoSection
from wcs_hmi.controller.panel_io import PanelElementState, PanelIoController


class _DummyEventLog:
    def info(self, _msg: str) -> None:
        return None

    def warn(self, _msg: str) -> None:
        return None

    def error(self, _msg: str) -> None:
        return None


class _FakeRxSocket:
    def __init__(self) -> None:
        self.closed = False

    def recvfrom(self, _size: int):
        raise socket.timeout()

    def close(self) -> None:
        self.closed = True


class _FakeTxSocket:
    def __init__(self) -> None:
        self.sent = []

    def sendto(self, data: bytes, addr) -> None:
        self.sent.append((data, addr))

    def close(self) -> None:
        return None


class PanelIoControllerTests(unittest.TestCase):
    def test_panel_io_default_port_matches_active_multicast_channel(self) -> None:
        self.assertEqual(PanelIoSection().port, 50103)

    def test_snapshot_parsing_populates_ids_and_names(self) -> None:
        ctl = PanelIoController(PanelIoSection(), _DummyEventLog())
        payload = {
            "type": "button_led_snapshot",
            "channel": "button_led",
            "buttons": {"PARK": {"id": 5, "value": 1}},
            "switches": {"LOCK": {"id": 21, "value": 1}, "UNLOCK": {"id": 94, "value": 0}},
            "knobs": {"MODE": {"id": 52, "value": 2}},
        }
        now_ms = 123456
        with ctl._lock:
            ctl._inputs_by_id = {
                int(item["id"]): PanelElementState(id=int(item["id"]), name=name, value=int(item["value"]))
                for section in ("buttons", "switches", "knobs")
                for name, item in payload[section].items()
            }
            ctl._inputs_by_name = {
                str(name).upper(): PanelElementState(id=int(item["id"]), name=name, value=int(item["value"]))
                for section in ("buttons", "switches", "knobs")
                for name, item in payload[section].items()
            }
            ctl._last_rx_time_ms = now_ms

        with patch("wcs_hmi.controller.panel_io.time.time", return_value=now_ms / 1000.0):
            snap = ctl.snapshot()

        self.assertTrue(snap.connected)
        self.assertEqual(snap.inputs_by_id[5].name, "PARK")
        self.assertEqual(snap.inputs_by_id[21].value, 1)
        self.assertEqual(snap.inputs_by_name["LOCK"].id, 21)
        self.assertEqual(snap.inputs_by_name["MODE"].value, 2)

    def test_led_sync_only_sends_changes(self) -> None:
        ctl = PanelIoController(PanelIoSection(), _DummyEventLog())
        fake_tx = _FakeTxSocket()
        ctl._tx_sock = fake_tx

        ctl.sync_leds({64: ("PARK_LED", 1), 34: ("TRN_LOCK", 0)})
        ctl.sync_leds({64: ("PARK_LED", 1), 34: ("TRN_LOCK", 0)})
        ctl.sync_leds({64: ("PARK_LED", 0), 34: ("TRN_LOCK", 1)})

        self.assertEqual(len(fake_tx.sent), 4)
        first_payload = json.loads(fake_tx.sent[0][0].decode("utf-8"))
        last_payload = json.loads(fake_tx.sent[-1][0].decode("utf-8"))
        self.assertEqual(first_payload["id"], 34)
        self.assertEqual(last_payload["id"], 64)
        self.assertEqual(last_payload["value"], 0)

    def test_led_sync_force_ids_resends_even_when_value_is_unchanged(self) -> None:
        ctl = PanelIoController(PanelIoSection(), _DummyEventLog())
        fake_tx = _FakeTxSocket()
        ctl._tx_sock = fake_tx

        ctl.sync_leds({34: ("TRN_LOCK", 1)})
        ctl.sync_leds({34: ("TRN_LOCK", 1)}, force_ids={34})

        self.assertEqual(len(fake_tx.sent), 2)
        first_payload = json.loads(fake_tx.sent[0][0].decode("utf-8"))
        second_payload = json.loads(fake_tx.sent[1][0].decode("utf-8"))
        self.assertEqual(first_payload["id"], 34)
        self.assertEqual(second_payload["id"], 34)
        self.assertEqual(first_payload["value"], 1)
        self.assertEqual(second_payload["value"], 1)

    def test_connected_age_refresh_does_not_log_repeated_connected_status(self) -> None:
        ctl = PanelIoController(PanelIoSection(), _DummyEventLog())

        with patch("wcs_hmi.controller.panel_io.log.info") as log_info:
            ctl._set_connected(True, "CONNECTED 239.255.2.3:50103 age=100ms")
            ctl._set_connected(True, "CONNECTED 239.255.2.3:50103 age=250ms")

        log_info.assert_called_once_with("Panel I/O status: connected=True desc=CONNECTED 239.255.2.3:50103 age=100ms")


if __name__ == "__main__":
    unittest.main()
