"""Receive/display regression tests; no real sockets or mount controllers."""
import json
import os
import socket
import struct
import threading
from types import SimpleNamespace
from unittest.mock import Mock

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")

import pytest
from PyQt6.QtCore import QTimer
from PyQt6.QtWidgets import QApplication, QLabel

from wcs_hmi.config import AppConfig
from wcs_hmi.model.drive_state import DriveStateModel
from wcs_hmi.telemetry.structs import TelemetryStructs
from wcs_hmi.transport.imu_multicast import ImuMulticastReceiver
from wcs_hmi.ui.main_window import MainWindow
from wcs_hmi.wcs_log.event_log import EventLog

STAMP = 1790746255478
NAV = {"t": {"epoch": 1704107095, "iso": "2024-01-01T11:04:55.970000Z"},
       "euler_deg": [0.123476, -0.428212, 0.019674],
       "wgs84": {"lat": 0.00022298, "lon": -0.00001006, "alt": 0.001}}


def packet(topic="IMU/NAV_PARA1", payload=NAV, stamp=STAMP, seq=164914):
    topic = topic.encode()
    body = json.dumps(payload).encode()
    return struct.pack("!IBBHHIQI", 0x554D4331, 1, 0, 26 + len(topic),
                       len(topic), len(body), stamp, seq) + topic + body


@pytest.fixture(scope="module")
def app():
    return QApplication.instance() or QApplication([])


@pytest.fixture
def rx(app):
    cfg = AppConfig()
    cfg.imu_telemetry.enabled = True
    cfg.imu_telemetry.staleness_ms = 500
    return ImuMulticastReceiver(cfg.imu_telemetry, cfg.transport, EventLog())


def receive(rx, packets):
    pending = iter(packets)
    def recvfrom(_):
        try:
            return next(pending), ("169.254.214.171", 50020)
        except StopIteration:
            rx._stop.set()
            raise socket.timeout()
    rx._rx_sock = Mock(recvfrom=recvfrom)
    rx._stop.clear()
    rx._receive_packets()


def test_captured_header(rx):
    header = bytes.fromhex("554d433101000027000d0000014a000001a0f0cb607600028432")
    assert struct.unpack("!IBBHHIQI", header) == (
        0x554D4331, 1, 0, 39, 13, 330, STAMP, 164914)
    body = b'{"t":{"epoch":1704107095,"usec":970000,"iso":"2024-01-01T11:04:55.970000Z","date":"2024-01-01","time":"11:04:55.970000"},"ins":"POS:INER|ATT:INER|HDG:INER|VEL:INER|ALT:INER|VVL:BARO","hw":"ETHER|IPSTAT","euler_deg":[0.123476,-0.428212,0.019674],"vned":[0.000,-0.000,0.000],"wgs84":{"lat":0.00022298,"lon":-0.00001006,"alt":0.001}}'
    data = header + b"IMU/NAV_PARA1" + body
    assert len(data) == 369
    topic, payload, stamp, seq = rx._parse_umc_packet(data)
    assert (topic, stamp, seq) == ("IMU/NAV_PARA1", STAMP, 164914)
    assert payload["euler_deg"] == NAV["euler_deg"]


@pytest.mark.parametrize("age,accepted", [(0, True), (500, True), (501, False), (80000, False)])
def test_freshness_uses_envelope_not_sensor_date(rx, monkeypatch, caplog, age, accepted):
    monkeypatch.setattr("wcs_hmi.transport.imu_multicast.time.time", lambda: (STAMP + age) / 1000)
    emitted = []
    rx.telemetry_received.connect(lambda *args: emitted.append(args))
    receive(rx, [packet()])
    assert bool(emitted) == accepted
    if not accepted:
        assert "reason=stale" in caplog.text
        assert f"age_ms={age}" in caplog.text


@pytest.mark.parametrize("data,reason", [
    (b"short", "short_header"),
    (b"FAIL" + packet()[4:], "protocol"),
    (packet()[:6] + b"\x00\x1a" + packet()[8:], "header_length"),
    (packet()[:-1], "truncated"),
    (packet()[:-1] + b"!", "json_utf8"),
    (packet(payload=[]), "payload_type"),
    (packet(topic="OTHER/NAV_PARA1"), "topic_prefix"),
    (packet(topic="IMU/UNKNOWN"), "topic_leaf"),
])
def test_rejection_reasons(rx, monkeypatch, caplog, data, reason):
    monkeypatch.setattr("wcs_hmi.transport.imu_multicast.time.time", lambda: STAMP / 1000)
    receive(rx, [data, data])
    assert rx._last_rx_time_ms is None
    assert rx._reject_counts[reason] == 2
    assert caplog.text.count(f"reason={reason}") == 1


def test_sequence_and_stale_traffic(rx, monkeypatch, caplog):
    monkeypatch.setattr("wcs_hmi.transport.imu_multicast.time.time", lambda: STAMP / 1000)
    receive(rx, [packet(), packet(), packet(seq=1)])
    assert rx._reject_counts["sequence"] == 2
    assert "last_seq=164914" in caplog.text
    monkeypatch.setattr("wcs_hmi.transport.imu_multicast.time.time", lambda: (STAMP + 501) / 1000)
    receive(rx, [packet()])
    assert not rx._connected


def test_restart_resets_sequence_and_duplicate_start_is_ignored(rx, monkeypatch):
    thread = Mock()
    thread.is_alive.return_value = True
    factory = Mock(return_value=thread)
    monkeypatch.setattr("wcs_hmi.transport.imu_multicast.threading.Thread", factory)
    monkeypatch.setattr(rx, "_setup_socket", lambda: None)
    rx._last_seq_by_topic["IMU/NAV_PARA1"] = 164914
    rx.start()
    assert rx._last_seq_by_topic == {}
    rx.start()
    assert factory.call_count == 1
    rx.stop()


def test_setup_failure_closes_socket_and_logs(rx, monkeypatch, caplog):
    sock = Mock()
    sock.bind.side_effect = OSError("bind failed")
    monkeypatch.setattr("wcs_hmi.transport.imu_multicast.socket.socket", lambda *a: sock)
    rx.start()
    sock.close.assert_called_once()
    assert rx._rx_sock is None
    assert "IMU telemetry setup failed" in caplog.text


def test_membership_matches_test_script(rx, monkeypatch):
    rx._cfg.iface = "169.254.214.172"
    rx._cfg.group_addr = "239.255.0.20"
    rx._cfg.port = 50020
    sock = Mock()
    monkeypatch.setattr("wcs_hmi.transport.imu_multicast.socket.socket", lambda *a: sock)
    rx._setup_socket()
    sock.bind.assert_called_once_with(("", 50020))
    sock.setsockopt.assert_any_call(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP,
                                   socket.inet_aton("239.255.0.20") + socket.inet_aton("169.254.214.172"))
    rx.stop()


def test_worker_signal_model_timer_and_display(rx, app, monkeypatch):
    monkeypatch.setattr("wcs_hmi.transport.imu_multicast.time.time", lambda: STAMP / 1000)
    model = DriveStateModel(AppConfig(), TelemetryStructs({}), EventLog())
    rx.telemetry_received.connect(model.on_imu_telemetry)
    fields = {name: QLabel() for name in (
        "imu_link", "imu_roll", "imu_pitch", "imu_heading", "imu_wgs84", "imu_time", "imu_temp")}
    view = SimpleNamespace(model=model, _page_fields={"IMU": fields}, _badge_tracker=Mock())
    timer = QTimer()
    timer.setSingleShot(True)
    timer.setInterval(75)
    view._deferred_refresh_timer = timer
    threads = []
    def refresh():
        threads.append(threading.get_ident())
        MainWindow._refresh_system_pages(view)
    timer.timeout.connect(refresh)
    model.changed.connect(lambda: MainWindow._schedule_refresh(view))
    worker = threading.Thread(target=lambda: receive(rx, [packet(), packet(
        topic="IMU/SENS_PARA", payload={"temp": 50.638}, seq=164915)]))
    worker.start()
    worker.join(timeout=2)
    assert not worker.is_alive()
    assert model.imu.nav_para1 == {}  # queued until GUI events are processed
    from PyQt6.QtTest import QTest
    QTest.qWait(150)
    assert threads == [threading.get_ident()]
    assert fields["imu_link"].text() == "LIVE"
    assert fields["imu_roll"].text() == "0.12 deg"
    assert fields["imu_pitch"].text() == "-0.43 deg"
    assert fields["imu_heading"].text() == "0.02 deg"
    assert fields["imu_wgs84"].text() != "-"
    assert fields["imu_time"].text() == NAV["t"]["iso"]
    assert fields["imu_temp"].text() == "50.64 C"
    monkeypatch.setattr("wcs_hmi.model.drive_state._now_ms", lambda: STAMP + 501)
    model.tick()
    QTest.qWait(150)
    assert fields["imu_link"].text() == "STALE"


def test_unexpected_worker_failure_logged(rx, monkeypatch, caplog):
    monkeypatch.setattr(rx, "_receive_packets", Mock(side_effect=RuntimeError("test failure")))
    rx._rx_loop()
    assert "IMU receiver thread terminated unexpectedly" in caplog.text
    assert not rx._connected
