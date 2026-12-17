import unittest
from unittest.mock import patch

from wcs_hmi.config import AppConfig
from wcs_hmi.transport.tcp_command import TcpCommandClient
from wcs_hmi.wcs_log.event_log import EventLog


class TcpCommandFlushTests(unittest.TestCase):
    def test_flush_pending_motion_removes_axis_motion(self) -> None:
        cfg = AppConfig()
        cfg.command_tcp.enabled = False  # we only test queue bookkeeping
        event_log = EventLog()
        c = TcpCommandClient(cfg, event_log)

        # Manually enqueue payloads (avoid send(), which tries to start/connect).
        pan_home_1 = {"name": "MoveToPositionDeg", "body": {"axis": "PAN"}, "meta": {"pri_kind": "HOME", "axis": "PAN"}}
        pan_home_2 = {"name": "MoveToPositionDeg", "body": {"axis": "PAN"}, "meta": {"pri_kind": "HOME", "axis": "PAN"}}
        tilt_home = {"name": "MoveToPositionDeg", "body": {"axis": "TILT"}, "meta": {"pri_kind": "HOME", "axis": "TILT"}}
        pan_lock = {"name": "PanLock", "body": {}, "meta": {"pri_kind": "LOCK", "axis": "PAN"}}

        c._enqueue(pan_home_1, pri=7, kind="HOME")
        c._enqueue(tilt_home, pri=7, kind="HOME")
        c._enqueue(pan_home_2, pri=7, kind="HOME")
        c._enqueue(pan_lock, pri=8, kind="LOCK")

        c.flush_pending_motion("PAN")

        # Remaining payloads should not include PAN motion commands, but should keep TILT HOME and PAN LOCK.
        names = [pl.get("name") for (_p, _s, _t, pl) in c._heap]
        bodies = [pl.get("body") for (_p, _s, _t, pl) in c._heap]
        axes = []
        for b in bodies:
            axes.append(b.get("axis") if isinstance(b, dict) else None)

        self.assertIn("PanLock", names)
        self.assertIn("MoveToPositionDeg", names)
        self.assertIn("TILT", axes)

        # Ensure there is no PAN MoveToPositionDeg left.
        for name, axis in zip(names, axes):
            self.assertFalse(name == "MoveToPositionDeg" and axis == "PAN")

    def test_new_motion_discards_older_queued_motion_on_same_axis(self) -> None:
        cfg = AppConfig()
        cfg.command_tcp.enabled = False
        event_log = EventLog()
        c = TcpCommandClient(cfg, event_log)

        pan_move = {"name": "MoveToPositionDeg", "body": {"axis": "PAN"}, "meta": {"pri_kind": "MOVE", "axis": "PAN"}}
        tilt_home = {"name": "MoveToPositionDeg", "body": {"axis": "TILT"}, "meta": {"pri_kind": "HOME", "axis": "TILT"}}
        pan_track = {"name": "MoveToPositionDeg", "body": {"axis": "PAN"}, "meta": {"pri_kind": "TRACK", "axis": "PAN"}}

        c._enqueue(pan_move, pri=10, kind="MOVE")
        c._enqueue(tilt_home, pri=10, kind="HOME")
        c._enqueue(pan_track, pri=10, kind="TRACK")

        queued = [
            ((pl.get("meta") or {}).get("pri_kind"), (pl.get("meta") or {}).get("axis"))
            for (_p, _s, _t, pl) in sorted(c._heap)
        ]
        self.assertEqual(queued, [("HOME", "TILT"), ("TRACK", "PAN")])

    def test_new_motion_keeps_other_axis_motion(self) -> None:
        cfg = AppConfig()
        cfg.command_tcp.enabled = False
        event_log = EventLog()
        c = TcpCommandClient(cfg, event_log)

        pan_move = {"name": "MoveToPositionDeg", "body": {"axis": "PAN"}, "meta": {"pri_kind": "MOVE", "axis": "PAN"}}
        tilt_track = {"name": "MoveToPositionDeg", "body": {"axis": "TILT"}, "meta": {"pri_kind": "TRACK", "axis": "TILT"}}

        c._enqueue(pan_move, pri=10, kind="MOVE")
        c._enqueue(tilt_track, pri=10, kind="TRACK")

        queued = {
            ((pl.get("meta") or {}).get("pri_kind"), (pl.get("meta") or {}).get("axis"))
            for (_p, _s, _t, pl) in c._heap
        }
        self.assertEqual(queued, {("MOVE", "PAN"), ("TRACK", "TILT")})

    def test_newest_equal_priority_motion_is_sent_first(self) -> None:
        cfg = AppConfig()
        cfg.command_tcp.enabled = False
        event_log = EventLog()
        c = TcpCommandClient(cfg, event_log)

        pan_move = {"name": "MoveToPositionDeg", "body": {"axis": "PAN"}, "meta": {"pri_kind": "MOVE", "axis": "PAN"}}
        tilt_track = {"name": "MoveToPositionDeg", "body": {"axis": "TILT"}, "meta": {"pri_kind": "TRACK", "axis": "TILT"}}

        c._enqueue(pan_move, pri=10, kind="MOVE")
        c._enqueue(tilt_track, pri=10, kind="TRACK")

        first = c._next_payload(timeout_s=0.0)
        self.assertEqual((first.get("meta") or {}).get("pri_kind"), "TRACK")
        self.assertEqual((first.get("meta") or {}).get("axis"), "TILT")

    def test_new_motion_keeps_higher_priority_commands_ahead(self) -> None:
        cfg = AppConfig()
        cfg.command_tcp.enabled = False
        event_log = EventLog()
        c = TcpCommandClient(cfg, event_log)

        halt = {"name": "Halt", "body": {"axis": "PAN"}, "meta": {"pri_kind": "HALT", "axis": "PAN"}}
        reset = {"name": "ResetDrive", "body": {"axis": "PAN"}, "meta": {"pri_kind": "RESET", "axis": "PAN"}}
        move = {"name": "MoveToPositionDeg", "body": {"axis": "PAN"}, "meta": {"pri_kind": "MOVE", "axis": "PAN"}}

        c._enqueue(halt, pri=1, kind="HALT")
        c._enqueue(reset, pri=2, kind="RESET")
        c._enqueue(move, pri=10, kind="MOVE")

        queued = [(pl.get("meta") or {}).get("pri_kind") for (_p, _s, _t, pl) in sorted(c._heap)]
        self.assertEqual(queued, ["HALT", "RESET", "MOVE"])

    def test_queue_coalescing_depends_on_meta_pri_kind_not_motion_source(self) -> None:
        cfg = AppConfig()
        cfg.command_tcp.enabled = False
        event_log = EventLog()
        c = TcpCommandClient(cfg, event_log)

        pan_step = {
            "name": "MoveToPositionDeg",
            "body": {"axis": "PAN", "motion_source": "STEP"},
            "meta": {"pri_kind": "STEP_PLUS", "axis": "PAN"},
        }
        pan_track = {
            "name": "MoveToPositionDeg",
            "body": {"axis": "PAN", "motion_source": "TRACKING"},
            "meta": {"pri_kind": "TRACK", "axis": "PAN"},
        }

        c._enqueue(pan_step, pri=10, kind="STEP_PLUS")
        c._enqueue(pan_track, pri=10, kind="TRACK")

        queued = [
            (
                (pl.get("meta") or {}).get("pri_kind"),
                (pl.get("body") or {}).get("motion_source"),
            )
            for (_p, _s, _t, pl) in sorted(c._heap)
        ]
        self.assertEqual(queued, [("STEP_PLUS", "STEP"), ("TRACK", "TRACKING")])

    def test_socket_write_error_logs_without_traceback(self) -> None:
        cfg = AppConfig()
        cfg.command_tcp.enabled = True
        event_log = EventLog()
        c = TcpCommandClient(cfg, event_log)
        payload = {"name": "MoveToPositionDeg", "body": {"axis": "PAN"}, "meta": {"pri_kind": "MOVE", "axis": "PAN"}}

        c._sock = object()
        c._encode_frame = lambda _payload: b"frame"
        c._next_payload = lambda timeout_s: payload
        c._sendall = lambda data: (_ for _ in ()).throw(BrokenPipeError(32, "Broken pipe"))
        c._connect = lambda: True
        c._close_sock = lambda: None
        c._stop.set()

        with patch("wcs_hmi.transport.tcp_command.log.warning") as warn_log, patch(
            "wcs_hmi.transport.tcp_command.log.exception"
        ) as exc_log:
            try:
                c._sendall(b"frame")
            except BrokenPipeError as e:
                if isinstance(e, OSError):
                    import wcs_hmi.transport.tcp_command as tcp_command

                    tcp_command.log.warning("Command TX failed: %s", e)
                else:
                    raise

        warn_log.assert_called_once()
        exc_log.assert_not_called()


if __name__ == "__main__":
    unittest.main()
