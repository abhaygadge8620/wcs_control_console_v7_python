"""TD receiver/publisher over real loopback sockets, reconnect, shutdown, heartbeat cadence."""

import json
import socket
import struct
import threading
import time

import pytest

from tests.td_helpers import FakeClock, FakeDrive, make_manager, qapp, td_config
from wcs_hmi.td.manager import TdManager
from wcs_hmi.td.receiver import ReceiverSettings, TdReceiver, open_receiver_socket
from wcs_hmi.td.status import DiagnosticPublisher, build_heartbeat


def free_udp_port() -> int:
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    port = s.getsockname()[1]
    s.close()
    return port


def settings(**kw) -> ReceiverSettings:
    base = dict(
        receiver_mode="UDP", bind_ip="127.0.0.1", port=free_udp_port(), multicast_group="", iface="",
        loopback=True, max_packet_bytes=4096, auto_reconnect=True, reconnect_delay_ms=100,
        message_format="JSON", schema="AUTO", elevation_meaning="height_above_ellipsoid", source_name="RADAR1",
    )
    base.update(kw)
    return ReceiverSettings(**base)


def wait_for(predicate, timeout=3.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if predicate():
            return True
        time.sleep(0.02)
    return False


def send(port, payload: bytes, host="127.0.0.1"):
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.sendto(payload, (host, port))
    s.close()


def target(tid):
    return json.dumps({"target_id": tid, "timestamp": time.time(), "range": 100, "bearing": 5}).encode()


def test_udp_unicast_reception_and_malformed_resilience():
    rx = TdReceiver(settings())
    rx.start()
    try:
        assert wait_for(lambda: rx.status()[0])
        send(rx.settings.port, b"{garbage")
        send(rx.settings.port, b"x" * 5000)  # oversize
        send(rx.settings.port, target("A"))
        got = []
        assert wait_for(lambda: got.extend(rx.drain()) or got)
        assert [r.target_id for r in got] == ["A"] and got[0].source_id == "RADAR1"
        assert rx.stats["invalid"] >= 2 and rx.is_running()
    finally:
        rx.stop()
    assert not rx.is_running() and rx.status()[0] is False


def _multicast_available(group: str, port: int) -> bool:
    try:
        sock = open_receiver_socket(settings(receiver_mode="MULTICAST", multicast_group=group, port=port))
        sock.close()
        return True
    except OSError:
        return False


def test_multicast_loopback_reception():
    group, port = "239.255.2.211", free_udp_port()
    if not _multicast_available(group, port):
        pytest.skip("multicast not available on this host")
    rx = TdReceiver(settings(receiver_mode="MULTICAST", multicast_group=group, port=port))
    rx.start()
    try:
        assert wait_for(lambda: rx.status()[0])
        tx = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        tx.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_LOOP, 1)
        tx.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, struct.pack("B", 1))
        got = []

        def received():
            tx.sendto(target("M1"), (group, port))
            got.extend(rx.drain())
            return bool(got)

        ok = wait_for(received, timeout=3.0)
        tx.close()
        if not ok:
            pytest.skip("multicast loopback not delivered on this host")
        assert got[0].target_id == "M1"
    finally:
        rx.stop()


def test_reconnect_after_socket_error():
    real = settings()
    calls = {"n": 0}

    class BrokenSocket:
        def settimeout(self, _t):
            pass

        def recvfrom(self, _n):
            raise OSError("simulated link drop")

        def close(self):
            pass

    def factory(s):
        calls["n"] += 1
        if calls["n"] == 1:
            raise OSError("bind failed (simulated)")
        if calls["n"] == 2:
            return BrokenSocket()
        return open_receiver_socket(s)

    rx = TdReceiver(real, socket_factory=factory)
    rx.start()
    try:
        assert wait_for(lambda: calls["n"] >= 3 and rx.status()[0], timeout=5.0)
        send(real.port, target("AFTER"))
        got = []
        assert wait_for(lambda: got.extend(rx.drain()) or got)
        assert got[0].target_id == "AFTER" and rx.stats["reconnects"] >= 1
    finally:
        rx.stop()


def test_bounded_queue_drops_oldest():
    rx = TdReceiver(settings(), queue_size=3)
    for i in range(5):
        rx._handle_packet(target(f"T{i}"), ("x", 0))  # noqa: SLF001
    got = [r.target_id for r in rx.drain()]
    assert got == ["T2", "T3", "T4"] and rx.stats["queue_dropped"] == 2


def test_diagnostic_publisher_sends_to_multicast_group():
    group, port = "239.255.2.212", free_udp_port()
    if not _multicast_available(group, port):
        pytest.skip("multicast not available on this host")
    listener = open_receiver_socket(settings(receiver_mode="MULTICAST", multicast_group=group, port=port))
    pub = DiagnosticPublisher(group, port, loopback=True)
    assert pub.start()
    try:
        assert pub.publish(build_heartbeat(td_on=False, mode="AUTONOMOUS", state="DISABLED",
                                           receiver_connected=False, active_review=False, drive_busy=False))
        try:
            data, _ = listener.recvfrom(4096)
        except socket.timeout:
            pytest.skip("multicast loopback not delivered on this host")
        msg = json.loads(data)
        assert msg["module"] == "TD" and msg["event"] == "HEARTBEAT" and msg["state"] == "DISABLED"
    finally:
        pub.stop()
        listener.close()
    assert not pub.is_open and pub.publish({"x": 1}) is False


def test_heartbeat_timer_cadence_and_clean_shutdown():
    app = qapp()
    cfg = td_config(td_on=False)
    cfg.td_diagnostics.heartbeat_hz = 1.0
    drive = FakeDrive()
    published = []

    class Pub:
        def __init__(self, *a):
            pass

        def start(self):
            return True

        def stop(self):
            pass

        def publish(self, payload):
            published.append((time.monotonic(), payload))
            return True

    manager = TdManager(
        cfg, send_move=drive.send_move, feedback_getter=drive.feedback, interlock_getter=drive.interlock_failures,
        publisher_factory=Pub, use_timers=True,
    )
    manager.start()
    assert manager._heartbeat_timer.interval() == 1000  # noqa: SLF001 - 1 Hz
    deadline = time.monotonic() + 2.3
    while time.monotonic() < deadline:
        app.processEvents()
        time.sleep(0.01)
    manager.stop()
    # one immediate heartbeat at start + one per second
    assert 3 <= len(published) <= 4, len(published)
    gaps = [b[0] - a[0] for a, b in zip(published[1:], published[2:])]
    assert all(0.8 <= g <= 1.3 for g in gaps), gaps
    assert all(p["event"] == "HEARTBEAT" and p["td_on"] is False for _t, p in published)
    count = len(published)
    for _ in range(30):
        app.processEvents()
        time.sleep(0.01)
    assert len(published) == count  # heartbeat stopped


def test_manager_end_to_end_udp_and_no_leaked_threads():
    qapp()
    port = free_udp_port()
    cfg = td_config(mode="AUTONOMOUS")
    cfg.td_receiver.enabled = True
    cfg.td_receiver.receiver_mode = "UDP"
    cfg.td_receiver.bind_ip = "127.0.0.1"
    cfg.td_receiver.port = port
    drive = FakeDrive()
    manager = make_manager(cfg, drive, FakeClock(time.time()))
    manager._clock = time.time  # noqa: SLF001 - real time for freshness
    before = {t.name for t in threading.enumerate()}
    manager.start()
    try:
        assert wait_for(lambda: manager.receiver is not None and manager.receiver.status()[0])
        send(port, target("E2E"))
        assert wait_for(lambda: (manager.poll(), len(manager.cache))[1] == 1)
        assert manager.status().receiver_connected and drive.sent == []
    finally:
        manager.stop()
    assert manager.receiver is None
    assert wait_for(lambda: "td-receiver" not in {t.name for t in threading.enumerate()} - before)
    # The port is free again (socket closed).
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", port))
    s.close()


def test_receiver_not_started_without_port():
    qapp()
    cfg = td_config()
    cfg.td_receiver.enabled = True
    cfg.td_receiver.receiver_mode = "UDP"
    cfg.td_receiver.port = 0
    manager = make_manager(cfg, FakeDrive(), FakeClock())
    manager.start()
    assert manager.receiver is None and "port 0" in manager.status().receiver_description
    manager.stop()
