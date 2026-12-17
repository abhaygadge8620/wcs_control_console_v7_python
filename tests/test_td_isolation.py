"""Regression: TD package isolation and its only output channels."""

import ast
from pathlib import Path

TD_DIR = Path(__file__).resolve().parents[1] / "wcs_hmi" / "td"

FORBIDDEN_PREFIXES = (
    "wcs_hmi.controller",  # command_builder, joystick, panel_io, safety gate
    "wcs_hmi.transport",  # tcp_command / LCU multicast transport
    "wcs_hmi.tracker",
    "wcs_hmi.tracking",
    "wcs_hmi.ui",
    "wcs_hmi.model",
    "wcs_hmi.units",
)
ALLOWED_APP_IMPORTS = ("wcs_hmi.td", "wcs_hmi.config")


def _imports(path: Path):
    tree = ast.parse(path.read_text(encoding="utf-8"))
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            for alias in node.names:
                yield alias.name
        elif isinstance(node, ast.ImportFrom) and node.module:
            yield node.module


def test_td_package_imports_no_drive_or_tracker_modules():
    files = sorted(TD_DIR.glob("*.py"))
    assert {f.name for f in files} >= {
        "__init__.py", "models.py", "parser.py", "coordinate.py", "receiver.py",
        "selector.py", "panel_adapter.py", "status.py", "manager.py",
    }
    for path in files:
        for module in _imports(path):
            assert not module.startswith(FORBIDDEN_PREFIXES), f"{path.name} imports {module}"
            if module.startswith("wcs_hmi"):
                assert module.startswith(ALLOWED_APP_IMPORTS), f"{path.name} imports {module}"


def _method_calls(path: Path):
    tree = ast.parse(path.read_text(encoding="utf-8"))
    for node in ast.walk(tree):
        if isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute):
            yield node.func.attr


def test_only_status_module_transmits_on_the_network():
    transmitters = {}
    for path in sorted(TD_DIR.glob("*.py")):
        for attr in _method_calls(path):
            if attr in ("sendto", "send", "sendall", "sendmsg"):
                transmitters.setdefault(path.name, set()).add(attr)
    assert transmitters == {"status.py": {"sendto"}}


def test_only_receiver_and_status_use_sockets():
    users = sorted(p.name for p in TD_DIR.glob("*.py") if "socket" in set(_imports(p)))
    assert users == ["receiver.py", "status.py"]


def test_receiver_is_receive_only_and_manager_has_single_drive_bridge():
    calls = list(_method_calls(TD_DIR / "receiver.py"))
    assert "recvfrom" in calls and not {"sendto", "send", "sendall"} & set(calls)
    manager = (TD_DIR / "manager.py").read_text(encoding="utf-8")
    # The injected send_move callback is the only drive output and is called once.
    assert manager.count("self._send_move(") == 1


def test_status_payload_builders_contain_no_coordinates_or_commands():
    from wcs_hmi.td.status import build_heartbeat, build_reject_event

    hb = build_heartbeat(td_on=True, mode="CENTRALISED", state="MONITORING", receiver_connected=True,
                         active_review=False, drive_busy=False)
    rj = build_reject_event("T1")
    assert set(hb) == {"module", "event", "td_on", "mode", "state", "receiver_connected", "active_review",
                       "drive_busy", "imu_fresh", "heading_source", "position_source", "static_fallback_active",
                       "timestamp"}
    assert set(rj) == {"module", "event", "message", "target_id", "timestamp"}
