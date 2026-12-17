"""
TD GUI-side checks:
- the popup reports Accept/Reject with its ids and disables Accept with a reason;
- MainWindow._td_send_move goes through the EXISTING CommandBuilder +
  _send_dual_position_command + _send_command_guarded path and emits exactly one
  MoveToPositionDeg per axis with motion_source=TD and the TD motion parameters;
- the Settings dialog builds the TD tab, locks it while TD is ON and writes TD values.
"""

from types import SimpleNamespace

from tests.td_helpers import qapp, td_config
from wcs_hmi.controller.command_builder import CommandBuilder
from wcs_hmi.controller.safety_gate import SafetyGate
from wcs_hmi.model.drive_state import AxisComms, DriveState
from wcs_hmi.td.coordinate import ConversionConfig
from wcs_hmi.td.models import CoordinateType, MoveRequest, ReviewInfo, TargetRecord
from wcs_hmi.td.selector import build_candidate
from wcs_hmi.telemetry.structs import TelemetryStructs
from wcs_hmi.ui import main_window as mw


def _review(bearing=20.0, elev=10.0, allowed=True, reason=""):
    rec = TargetRecord("T9", "RADAR1", 1.8e9, 1.8e9, CoordinateType.POLAR3D, range_m=900.0,
                       bearing_deg=bearing, elevation_deg=elev, quality=0.9)
    cand = build_candidate(rec, ConversionConfig(), (-90, 90), (0, 50))
    return ReviewInfo(session_id=3, review_id=7, candidate=cand, created_at=1.8e9,
                      accept_allowed=allowed, accept_block_reason=reason)


def test_popup_reports_ids_and_blocks_accept_with_reason():
    qapp()
    from wcs_hmi.ui.td_review_dialog import TITLE, TdReviewDialog

    cfg = td_config()
    dlg = TdReviewDialog(cfg, _review())
    assert dlg.windowTitle() == TITLE == "TARGET DESIGNATOR — NEW TARGET"
    assert not dlg.isModal()
    assert set(dlg._fields) == {"pan", "tilt"}  # noqa: SLF001
    assert dlg._fields["pan"].text().startswith("+20.00")  # noqa: SLF001
    assert dlg._fields["tilt"].text().startswith("+10.00")  # noqa: SLF001
    got = []
    dlg.accept_requested.connect(lambda s, r: got.append(("A", s, r)))
    dlg.reject_requested.connect(lambda s, r: got.append(("R", s, r)))
    dlg._btn_accept.click()  # noqa: SLF001
    dlg._btn_accept.click()  # noqa: SLF001 - second click ignored
    dlg._btn_reject.click()  # noqa: SLF001 - already answered
    assert got == [("A", 3, 7)]
    dlg.close_review()

    blocked = TdReviewDialog(cfg, _review(allowed=False, reason="out of drive limits: PAN"))
    assert not blocked._btn_accept.isEnabled()  # noqa: SLF001
    assert "out of drive limits" in blocked._block_label.text()  # noqa: SLF001
    assert "(tilt assumed)" not in blocked._fields["tilt"].text()  # noqa: SLF001
    blocked.close_review()


class _Transport:
    def __init__(self):
        self.sent = []

    def send_command(self, payload):
        self.sent.append(payload)


def _ready_axis(name):
    st = DriveState(axis_name=name, enabled=True, locked=False, lock_state_text="UNLOCKED", actual_deg=0.0)
    st.comms = AxisComms(last_rx_time_ms=1, stale=False)
    return st


class _WindowStub:
    """Borrows the real MainWindow methods; replaces only Qt widgets/status output."""

    _td_send_move = mw.MainWindow._td_send_move
    _td_interlock_failures = mw.MainWindow._td_interlock_failures
    _send_dual_position_command = mw.MainWindow._send_dual_position_command
    _tag_tx = mw.MainWindow._tag_tx
    _send_command_guarded = mw.MainWindow._send_command_guarded
    _validate_downstream_motion_payload = mw.MainWindow._validate_downstream_motion_payload
    _note_panel_motion_command = mw.MainWindow._note_panel_motion_command
    _set_axis_command_reference = mw.MainWindow._set_axis_command_reference
    _drive_cfg = mw.MainWindow._drive_cfg
    _axis_motion_config_error = mw.MainWindow._axis_motion_config_error
    _ui_deg_to_lcs_deg = mw.MainWindow._ui_deg_to_lcs_deg
    _slew_source_from_kind = staticmethod(mw.MainWindow._slew_source_from_kind)
    _manual_tracker_override_active = mw.MainWindow._manual_tracker_override_active

    def __init__(self, cfg, panel_ok=True):
        structs = TelemetryStructs.load_from_file(
            str(__import__("pathlib").Path(__file__).resolve().parents[1] / "multicast_telemetry_structs.json")
        )
        self.cfg = cfg
        self.command_builder = CommandBuilder(cfg, structs)
        self.safety_gate = SafetyGate(cfg, structs)
        self.model = SimpleNamespace(pan=_ready_axis("PAN"), tilt=_ready_axis("TILT"), link_state="OK")
        self.transport = _Transport()
        self._panel_ok = panel_ok
        self._panel_motion_cmd_seen_ms = {"PAN": 0, "TILT": 0, "BOTH": 0}
        self._panel_park_cmd_seen_ms = 0
        self._axis_command_source = {"PAN": None, "TILT": None}
        self._s_curve_motion_body = {"PAN": None, "TILT": None}
        self._status_slew_source = "NONE"
        self._tracker = SimpleNamespace(enabled=False)
        self._jog_dir = {"PAN": 0, "TILT": 0}
        self._js_last_nonzero = {"PAN": False, "TILT": False}
        self._js_pending_pos_plans = {}
        self._js_motion_active = {"PAN": False, "TILT": False}
        self.status = []

    def _lcs_connected(self):
        return True

    def _panel_command_ready(self):
        return self._panel_ok, "CONNECTED" if self._panel_ok else "WAITING"

    def _set_joystick_preview_target(self, *_a):
        pass

    def _set_command_status(self, text, **_k):
        self.status.append(text)

    _set_panel_status = _set_command_status

    def _refresh(self):
        pass


def _request():
    return MoveRequest(session_id=1, review_id=1, target_id="T9", pan_deg=20.0, tilt_deg=10.0,
                       pan_velocity=6.0, pan_accel=8.0, pan_decel=8.0,
                       tilt_velocity=5.0, tilt_accel=6.0, tilt_decel=6.0)


def test_td_send_move_uses_existing_guarded_path_one_command_per_axis():
    win = _WindowStub(td_config())
    ok, detail = win._td_send_move(_request())
    assert ok, detail
    sent = win.transport.sent
    assert [p["name"] for p in sent] == ["MoveToPositionDeg", "MoveToPositionDeg"]
    pan, tilt = sent
    assert pan["body"] == {"target_deg": 20.0, "velocity": 6.0, "accel": 8.0, "decel": 8.0,
                           "motion_source": "TD", "axis": "PAN"}
    assert tilt["body"] == {"target_deg": 10.0, "velocity": 5.0, "accel": 6.0, "decel": 6.0,
                            "motion_source": "TD", "axis": "TILT"}
    assert pan["meta"]["pri_kind"] == "MOVE" and tilt["meta"]["axis"] == "TILT"
    assert win.model.pan.commanded_deg == 20.0 and win._axis_command_source["TILT"] == "TD"


def test_td_send_move_blocked_by_guard_and_gate():
    win = _WindowStub(td_config(), panel_ok=False)
    ok, _ = win._td_send_move(_request())
    assert not ok and win.transport.sent == []
    win2 = _WindowStub(td_config())
    win2.model.tilt.lock_state_text = "LOCKED"
    win2.model.tilt.locked = True
    ok, detail = win2._td_send_move(_request())
    assert not ok and "LOCKED" in detail and win2.transport.sent == []


def test_td_interlocks_report_tracker_joystick_and_lock():
    win = _WindowStub(td_config())
    assert win._td_interlock_failures() == []
    win._tracker.enabled = True
    win._js_last_nonzero["PAN"] = True
    win.model.pan.estop_active = True
    failures = " | ".join(win._td_interlock_failures())
    assert "auto-tracker" in failures and "joystick" in failures and "ESTOP" in failures


def test_reserved_ids_include_existing_mappings_and_default_is_free():
    reserved = mw._td_reserved_panel_ids()
    for panel_id in (5, 21, 94, 7, 8, 4, 15, 11, 12, 13, 14, 75, 34, 64):
        assert panel_id in reserved
    assert 82 not in reserved


def test_settings_tab_locks_and_applies_td_values():
    qapp()
    from wcs_hmi.controller.joystick import JoystickController
    from wcs_hmi.td.models import TdStatus
    from wcs_hmi.ui.settings_dialog import SettingsDialog
    from wcs_hmi.wcs_log.event_log import EventLog

    cfg = td_config(td_on=False)
    structs = TelemetryStructs.load_from_file(
        str(__import__("pathlib").Path(__file__).resolve().parents[1] / "multicast_telemetry_structs.json")
    )
    dlg = SettingsDialog(cfg, structs, JoystickController(cfg, EventLog()))
    titles = [dlg._tabs.tabText(i) for i in range(dlg._tabs.count())]  # noqa: SLF001
    assert "Target Designator" in titles
    dlg.set_td_reserved_panel_ids(mw._td_reserved_panel_ids())
    dlg._td_panel_id.setValue(21)  # noqa: SLF001
    assert "CONFLICT" in dlg._td_conflict_label.text() and "LOCK" in dlg._td_conflict_label.text()  # noqa: SLF001
    dlg._td_panel_id.setValue(82)  # noqa: SLF001

    on = TdStatus(True, True, "CENTRALISED", "MONITORING", True, "", False, False, True, "", (), 0)
    dlg.set_td_status(on)
    assert dlg._td_locked and "locked" in dlg._td_lock_label.text()  # noqa: SLF001
    candidate = __import__("copy").deepcopy(cfg)
    dlg._td_rx_port.setValue(50999)  # noqa: SLF001 - locked: must not be applied
    dlg._td_mode.setCurrentText("AUTONOMOUS")  # noqa: SLF001 - mode is not locked
    dlg._apply_td_widget_values(candidate)  # noqa: SLF001
    assert candidate.td_receiver.port == cfg.td_receiver.port
    assert candidate.target_designator.mode == "AUTONOMOUS"

    off = TdStatus(True, False, "CENTRALISED", "DISABLED", False, "", False, False, True, "", (), 0)
    dlg.set_td_status(off)
    dlg._td_clear_position(dlg._td_orig_lat, dlg._td_orig_lon, dlg._td_orig_alt)  # noqa: SLF001
    dlg._apply_td_widget_values(candidate)  # noqa: SLF001
    assert candidate.td_receiver.port == 50999
    assert candidate.td_reference.orig_latitude is None and candidate.td_reference.orig_altitude_m is None
    dlg.close()
