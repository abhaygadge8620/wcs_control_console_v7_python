import types

import pytest

pytest.importorskip("PyQt6")

from wcs_hmi.ui.main_window import MainWindow


def test_synchronized_dispatch_sends_neither_when_one_axis_not_ready() -> None:
    sent: list[object] = []
    fake = types.SimpleNamespace()
    fake._prepare_tracker_target = lambda axis, result: {"axis": axis} if result else None
    fake._tracker_plan_due = lambda axis, plan: axis == "PAN"
    fake._send_tracker_target_single = lambda plan: sent.append(plan) or True
    fake._send_tracker_targets_combined = lambda pan, tilt: sent.extend([pan, tilt]) or True
    result = types.SimpleNamespace(pan=object(), tilt=object(), synchronized_dispatch=True, requires_synchronised_dispatch=True)
    assert MainWindow._send_tracker_targets(fake, result) is True
    assert sent == []


def test_synchronized_dispatch_allows_single_participating_axis() -> None:
    sent: list[object] = []
    scheduler = types.SimpleNamespace()
    fake = types.SimpleNamespace()
    fake._prepare_tracker_target = lambda axis, result: {"axis": axis} if result else None
    fake._tracker_plan_due = lambda axis, plan: axis == "PAN"
    fake._send_tracker_target_single = lambda plan: sent.append(plan) or True
    fake._send_tracker_targets_combined = lambda pan, tilt: sent.extend([pan, tilt]) or True
    result = types.SimpleNamespace(
        pan=object(),
        tilt=object(),
        synchronized_dispatch=True,
        requires_synchronised_dispatch=True,
        pan_participates=True,
        tilt_participates=False,
        scheduler=scheduler,
    )

    assert MainWindow._send_tracker_targets(fake, result) is True
    assert sent == [{"axis": "PAN"}]
    assert scheduler.command_dispatched_pan is True
    assert scheduler.command_dispatched_tilt is False
    assert scheduler.command_dispatch_deferred_reason == ""
    assert scheduler.feedback_gate_state_pan == "READY"
    assert scheduler.feedback_gate_state_tilt == "WAITING"


def test_synchronized_dispatch_requires_both_participating_axes() -> None:
    sent: list[object] = []
    scheduler = types.SimpleNamespace()
    fake = types.SimpleNamespace()
    fake._prepare_tracker_target = lambda axis, result: {"axis": axis} if result else None
    fake._tracker_plan_due = lambda axis, plan: axis == "PAN"
    fake._send_tracker_target_single = lambda plan: sent.append(plan) or True
    fake._send_tracker_targets_combined = lambda pan, tilt: sent.extend([pan, tilt]) or True
    result = types.SimpleNamespace(
        pan=object(),
        tilt=object(),
        synchronized_dispatch=True,
        requires_synchronised_dispatch=True,
        pan_participates=True,
        tilt_participates=True,
        scheduler=scheduler,
    )

    assert MainWindow._send_tracker_targets(fake, result) is True
    assert sent == []
    assert scheduler.command_dispatch_deferred_reason == "synchronized dispatch waiting for both axes"


def test_synchronized_dispatch_allows_tilt_only_participation() -> None:
    sent: list[object] = []
    scheduler = types.SimpleNamespace()
    fake = types.SimpleNamespace()
    fake._prepare_tracker_target = lambda axis, result: {"axis": axis} if result else None
    fake._tracker_plan_due = lambda axis, plan: axis == "TILT"
    fake._send_tracker_target_single = lambda plan: sent.append(plan) or True
    fake._send_tracker_targets_combined = lambda pan, tilt: sent.extend([pan, tilt]) or True
    result = types.SimpleNamespace(
        pan=object(),
        tilt=object(),
        synchronized_dispatch=True,
        requires_synchronised_dispatch=True,
        pan_participates=False,
        tilt_participates=True,
        scheduler=scheduler,
    )

    assert MainWindow._send_tracker_targets(fake, result) is True
    assert sent == [{"axis": "TILT"}]


def test_unsynchronized_dispatch_allows_independent_axis_send() -> None:
    sent: list[object] = []
    scheduler = types.SimpleNamespace()
    fake = types.SimpleNamespace()
    fake._prepare_tracker_target = lambda axis, result: {"axis": axis} if result else None
    fake._tracker_plan_due = lambda axis, plan: axis == "PAN"
    fake._send_tracker_target_single = lambda plan: sent.append(plan) or True
    result = types.SimpleNamespace(
        pan=object(),
        tilt=object(),
        synchronized_dispatch=False,
        requires_synchronised_dispatch=False,
        scheduler=scheduler,
    )

    assert MainWindow._send_tracker_targets(fake, result) is True
    assert sent == [{"axis": "PAN"}]


def test_unsynchronized_dispatch_uses_explicit_axis_lookup_when_order_reversed() -> None:
    sent: list[object] = []
    scheduler = types.SimpleNamespace()
    fake = types.SimpleNamespace()
    fake._prepare_tracker_target = lambda axis, result: {"axis": axis} if result else None
    fake._tracker_plan_due = lambda axis, plan: True
    fake._send_tracker_target_single = lambda plan: sent.append(plan["axis"]) or True
    result = types.SimpleNamespace(
        pan=object(),
        tilt=object(),
        synchronized_dispatch=False,
        requires_synchronised_dispatch=False,
        scheduler=scheduler,
    )

    assert MainWindow._send_tracker_targets(fake, result) is True
    assert sent == ["PAN", "TILT"]
