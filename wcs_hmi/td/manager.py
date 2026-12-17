"""
@file       manager.py
@brief      Target Designator state machine and orchestration (GUI-thread QObject).

@details
Mode (AUTONOMOUS | CENTRALISED) and state are independent.

State transitions (trigger -> new state):

    ======================  ===============================================  =================
    From                    Trigger                                          To
    ======================  ===============================================  =================
    DISABLED                TD ON, config valid                              MONITORING
    DISABLED                TD ON, config invalid                            ERROR
    MONITORING              CENTRALISED: nearest usable target selected      REVIEW_PENDING
    MONITORING              TD OFF                                           DISABLED
    REVIEW_PENDING          Accept, all checks pass (sent or dry-run)        ACCEPTED_MOVING
    REVIEW_PENDING          Accept refused (stale/limits/interlock/send)     MONITORING
    REVIEW_PENDING          Reject                                           REJECTED
    REVIEW_PENDING          mode change / config re-apply                    MONITORING
    REVIEW_PENDING          TD OFF                                           DISABLED
    REJECTED                (immediately, after publishing reject event)     MONITORING
    ACCEPTED_MOVING         both axes within arrival tolerance               MONITORING
    ACCEPTED_MOVING         move_timeout_s elapsed / mode change             MONITORING
    ACCEPTED_MOVING         TD OFF                                           DISABLED
    ERROR                   config fixed and re-applied (TD ON)              MONITORING
    ERROR                   TD OFF                                           DISABLED
    ======================  ===============================================  =================

AUTONOMOUS never leaves MONITORING while ON: targets are received, validated and
cached only. Every ON/OFF toggle, mode change, start/stop and config re-apply starts a
new session id; Accept/Reject events carrying an older session or review id are
ignored.

Moving ship: every conversion (selection, popup refresh, Accept) resolves the ship
heading/position afresh from the read-only IMU adapter (``imu``) or the static values
(see coordinate.resolve_pose). If the needed IMU data is missing/stale/invalid the
target is not convertible, ACCEPT is disabled and no drive command is sent.

The ONLY drive output is ``send_move(MoveRequest)`` (a callback provided by the main
window, which routes it through its existing guarded command path). The only network
output is the diagnostics publisher (heartbeat + reject event).
"""

from __future__ import annotations

import logging
import math
import time
from collections import deque
from typing import Any, Callable, Dict, List, Mapping, Optional, Tuple

from PyQt6.QtCore import QObject, QTimer, pyqtSignal

from wcs_hmi.config import td_config_errors
from wcs_hmi.td.coordinate import ConversionConfig, ShipPose, resolve_pose
from wcs_hmi.td.models import (
    TD_TRANSITIONS,
    Candidate,
    DriveFeedback,
    MoveRequest,
    RateLimitedLogger,
    ReviewInfo,
    TargetRecord,
    TdMode,
    TdState,
    TdStatus,
)
from wcs_hmi.td.panel_adapter import PanelButtonMonitor
from wcs_hmi.td.receiver import ReceiverSettings, TdReceiver
from wcs_hmi.td.selector import TargetCache, build_candidate, select_nearest
from wcs_hmi.td.status import DiagnosticPublisher, build_heartbeat, build_reject_event

log = logging.getLogger("wcs_hmi.td.manager")

SendMove = Callable[[MoveRequest], Tuple[bool, str]]
POLL_INTERVAL_MS = 50
ACCEPTED_POSITION_HALF_STEP_DEG = 180.0 / 4096.0


class TdManager(QObject):
    review_requested = pyqtSignal(object)  # ReviewInfo
    review_updated = pyqtSignal(object)  # ReviewInfo
    review_closed = pyqtSignal(int, int, str)  # session_id, review_id, reason
    status_changed = pyqtSignal(object)  # TdStatus
    operator_message = pyqtSignal(str, str)  # level (INFO|WARN|ERROR), text

    def __init__(
        self,
        cfg: Any,
        *,
        send_move: SendMove,
        feedback_getter: Callable[[], DriveFeedback],
        interlock_getter: Callable[[], List[str]],
        persist_td_on: Optional[Callable[[bool], None]] = None,
        reserved_panel_ids: Optional[Mapping[int, str]] = None,
        receiver_factory: Optional[Callable[[ReceiverSettings], TdReceiver]] = None,
        publisher_factory: Optional[Callable[..., DiagnosticPublisher]] = None,
        imu: Any = None,
        clock: Callable[[], float] = time.time,
        monotonic: Callable[[], float] = time.monotonic,
        use_timers: bool = True,
        parent: Optional[QObject] = None,
    ) -> None:
        super().__init__(parent)
        self._cfg = cfg
        self._send_move = send_move
        self._feedback_getter = feedback_getter
        self._interlock_getter = interlock_getter
        self._persist_td_on = persist_td_on
        self._imu = imu  # TdImuAdapter (read-only) or None
        if imu is not None:
            imu.configure_from(cfg.td_reference)
        self._reserved_panel_ids = dict(reserved_panel_ids or {})
        self._receiver_factory = receiver_factory or (lambda settings: TdReceiver(settings))
        self._publisher_factory = publisher_factory or (
            lambda group, port, iface, ttl, loopback: DiagnosticPublisher(
                group, port, iface=iface, ttl=ttl, loopback=loopback
            )
        )
        self._clock = clock
        self._mono = monotonic
        self._use_timers = bool(use_timers)
        self._rl = RateLimitedLogger(log, interval_s=5.0, clock=monotonic)

        td = cfg.target_designator
        self._running = False
        self._td_on = bool(td.td_on)
        self._mode = str(td.mode).upper()
        self._state = TdState.DISABLED
        self._session_id = 0
        self._review_seq = 0
        self._review: Optional[ReviewInfo] = None
        self._move: Optional[Dict[str, Any]] = None
        self._receiver: Optional[TdReceiver] = None
        self._receiver_sig: Optional[tuple] = None
        self._publisher: Optional[DiagnosticPublisher] = None
        self._publisher_sig: Optional[tuple] = None
        self._config_errors: Tuple[str, ...] = ()
        self._cache = TargetCache(int(td.max_targets), float(td.data_timeout_ms) / 1000.0)
        self._panel = self._make_panel_monitor()
        self._suppressed: Dict[str, float] = {}  # target_id -> monotonic expiry
        self._accepted_positions: Dict[str, Tuple[float, float]] = {}  # target_id -> accepted PAN/TILT
        self.history: "deque[Dict[str, Any]]" = deque(maxlen=200)
        self._last_message = ""
        self._last_status_key: Optional[tuple] = None
        self._selection_pending = False

        self._poll_timer = QTimer(self)
        self._poll_timer.setInterval(POLL_INTERVAL_MS)
        self._poll_timer.timeout.connect(self.poll)
        self._select_timer = QTimer(self)
        self._select_timer.setSingleShot(True)
        self._select_timer.timeout.connect(self.run_selection)
        self._heartbeat_timer = QTimer(self)
        self._heartbeat_timer.timeout.connect(self.publish_heartbeat)

    # ------------------------------------------------------------------ props
    @property
    def state(self) -> TdState:
        return self._state

    @property
    def td_on(self) -> bool:
        return self._td_on

    @property
    def mode(self) -> str:
        return self._mode

    @property
    def session_id(self) -> int:
        return self._session_id

    @property
    def active_review(self) -> Optional[ReviewInfo]:
        return self._review

    @property
    def running(self) -> bool:
        return self._running

    @property
    def cache(self) -> TargetCache:
        return self._cache

    @property
    def receiver(self) -> Optional[TdReceiver]:
        return self._receiver

    @property
    def publisher(self) -> Optional[DiagnosticPublisher]:
        return self._publisher

    @property
    def panel_conflict(self) -> str:
        return self._panel.conflict()

    @property
    def imu(self) -> Any:
        return self._imu

    def pose(self) -> ShipPose:
        """Ship pose resolved now from settings + latest IMU sample (for display/status)."""
        imu = self._imu
        sample = imu.latest() if imu is not None else None
        age = imu.age_ms() if imu is not None else None
        return resolve_pose(self._cfg.td_reference, sample, age)

    # -------------------------------------------------------------- lifecycle
    def start(self) -> None:
        """Start the module if the feature flag is set. Safe to call repeatedly."""
        td = self._cfg.target_designator
        if not bool(td.feature_enabled):
            self._emit_status(force=True)
            return
        if self._running:
            return
        self._running = True
        self._config_errors = tuple(td_config_errors(self._cfg))
        for err in self._config_errors:
            log.error("%s", err)
        self._mode = str(td.mode).upper()
        self._td_on = bool(td.td_on)
        self._new_session("start")
        conflict = self._panel.conflict()
        if conflict and bool(td.panel_monitor_enabled):
            self._message("ERROR", f"TD panel monitor disabled: {conflict}")
        self._restart_publisher()
        self._restart_receiver()
        self._enter_on_off_state()
        if self._use_timers:
            self._poll_timer.start()
        log.info(
            "TD module started: td_on=%s mode=%s drive_output_enabled=%s dry_run=%s",
            self._td_on,
            self._mode,
            bool(td.drive_output_enabled),
            bool(td.dry_run),
        )
        self.publish_heartbeat()
        self._emit_status(force=True)

    def stop(self) -> None:
        """Stop timers, receiver and heartbeat; close sockets and any open review."""
        self._poll_timer.stop()
        self._select_timer.stop()
        self._heartbeat_timer.stop()
        self._selection_pending = False
        if self._review is not None:
            self._close_review("TD module stopped")
        self._move = None
        if self._receiver is not None:
            self._receiver.stop()
            self._receiver = None
            self._receiver_sig = None
        if self._publisher is not None:
            self._publisher.stop()
            self._publisher = None
            self._publisher_sig = None
        was_running = self._running
        self._running = False
        self._force_state(TdState.DISABLED)
        if was_running:
            self._session_id += 1
            log.info("TD module stopped")
        self._emit_status(force=True)

    def apply_config(self, cfg: Any) -> None:
        """Re-apply settings; restarts only the TD receiver/publisher when their settings changed."""
        self._cfg = cfg
        td = cfg.target_designator
        if self._imu is not None:
            self._imu.configure_from(cfg.td_reference)
        # The runtime ON/OFF state is authoritative; keep the shared config in sync.
        td.td_on = bool(self._td_on)
        if not bool(td.feature_enabled):
            if self._running:
                self.stop()
            self._emit_status(force=True)
            return
        if not self._running:
            self._cache.reconfigure(int(td.max_targets), float(td.data_timeout_ms) / 1000.0)
            self._panel = self._make_panel_monitor()
            self.start()
            return
        self._config_errors = tuple(td_config_errors(cfg))
        self._cache.reconfigure(int(td.max_targets), float(td.data_timeout_ms) / 1000.0)
        if (int(td.panel_button_id), int(td.button_debounce_ms)) != (self._panel.button_id, self._panel.debounce_ms):
            self._panel = self._make_panel_monitor()
        new_mode = str(td.mode).upper()
        mode_changed = new_mode != self._mode
        if mode_changed:
            self._mode = new_mode
            self._new_session(f"mode changed to {new_mode}")
            self._message("INFO", f"TD mode changed to {new_mode}")
        self._restart_publisher()
        self._restart_receiver()
        if (
            mode_changed
            or self._config_errors
            or self._state in (TdState.REVIEW_PENDING, TdState.ACCEPTED_MOVING, TdState.ERROR)
        ):
            # Mode/settings changed under an active review/move: cancel safely.
            if self._review is not None:
                self._close_review("TD settings changed")
            self._move = None
            self._enter_on_off_state()
        self._emit_status(force=True)

    # ------------------------------------------------------------- ON / OFF
    def on_panel_inputs(self, inputs_by_id: Mapping[int, Any]) -> None:
        """Feed the panel snapshot (PanelSnapshot.inputs_by_id). Toggles TD on a rising edge."""
        td = self._cfg.target_designator
        if not self._running or not bool(td.panel_monitor_enabled):
            return
        conflict = self._panel.conflict()
        if conflict:
            self._rl.log(logging.ERROR, "panel-conflict", "TD panel monitor disabled: %s", conflict)
            return
        if self._panel.process_inputs(inputs_by_id):
            self.set_td_on(not self._td_on, source=f"panel button {self._panel.button_id}")

    def set_td_on(self, on: bool, source: str = "operator") -> None:
        if not self._running:
            return
        on = bool(on)
        if on == self._td_on:
            return
        self._td_on = on
        self._cfg.target_designator.td_on = on
        if self._persist_td_on is not None:
            try:
                self._persist_td_on(on)
            except Exception as exc:  # noqa: BLE001
                self._message("ERROR", f"TD state could not be saved: {exc}")
        self._new_session(f"TD {'ON' if on else 'OFF'} ({source})")
        if self._review is not None:
            self._close_review(f"TD switched {'ON' if on else 'OFF'}")
        self._move = None
        self._enter_on_off_state()
        self._message("INFO", f"TD {'ON' if on else 'OFF'} ({source}); mode={self._mode}")
        self.publish_heartbeat()
        self._emit_status(force=True)

    # --------------------------------------------------------------- polling
    def poll(self) -> None:
        """Periodic GUI-thread work: drain receiver, expire, arrival/timeout, status."""
        if not self._running:
            return
        try:
            if self._receiver is not None:
                records = self._receiver.drain()
                if records:
                    self.ingest(records)
            now = self._clock()
            self._cache.expire(now)
            self._expire_suppressions()
            self._refresh_review_validity()
            self._check_move_progress()
        except Exception:  # noqa: BLE001 - keep the GUI alive
            log.exception("TD poll failed")
        self._emit_status()

    def ingest(self, records: List[TargetRecord]) -> None:
        now = self._clock()
        accepted_any = False
        for record in records:
            ok, reason = self._cache.ingest(record, now)
            if not ok:
                self._rl.log(
                    logging.WARNING, f"cache:{reason[:24]}", "TD target %s dropped: %s", record.target_id, reason
                )
                continue
            accepted_any = True
            if self._review is not None and record.target_id == self._review.candidate.record.target_id:
                self._refresh_review_validity()
        if accepted_any and self._presentation_active() and self._state == TdState.MONITORING:
            self._schedule_selection()

    # ------------------------------------------------------------- selection
    def _presentation_active(self) -> bool:
        return self._running and self._td_on and self._mode == TdMode.CENTRALISED.value and not self._config_errors

    def _schedule_selection(self) -> None:
        self._selection_pending = True
        if not self._use_timers:
            return
        if not self._select_timer.isActive():
            self._select_timer.start(max(0, int(self._cfg.target_designator.selection_debounce_ms)))

    def _drive_limits(self) -> Tuple[Tuple[float, float], Tuple[float, float]]:
        return (
            (float(self._cfg.drive_pan.min_deg), float(self._cfg.drive_pan.max_deg)),
            (float(self._cfg.drive_tilt.min_deg), float(self._cfg.drive_tilt.max_deg)),
        )

    def _candidate_for(self, record: TargetRecord) -> Candidate:
        pan_limits, tilt_limits = self._drive_limits()
        # Live pose resolved at every call: popup time, refresh and again on Accept.
        conv = ConversionConfig.from_app_config(self._cfg, self._imu)
        return build_candidate(record, conv, pan_limits, tilt_limits)

    def run_selection(self) -> Optional[ReviewInfo]:
        self._selection_pending = False
        if not self._presentation_active() or self._state != TdState.MONITORING:
            return None
        td = self._cfg.target_designator
        now = self._clock()
        records = [r for r in self._cache.fresh_records(now) if r.target_id not in self._suppressed]
        if not records:
            return None
        candidates = [self._candidate_for(r) for r in records]
        candidates = [c for c in candidates if not self._accepted_position_unchanged(c)]
        for cand in candidates:
            if not cand.usable:
                self._rl.log(logging.INFO, f"unusable:{cand.record.target_id}", "TD target %s not presentable: %s",
                             cand.record.target_id, cand.reason)
        try:
            feedback = self._feedback_getter()
        except Exception:  # noqa: BLE001
            feedback = None
        chosen, why = select_nearest(candidates, str(td.selection_metric), feedback)
        if chosen is None:
            self._rl.log(logging.INFO, f"select:{why}", "TD no candidate presented: %s", why)
            return None
        if not bool(td.popup_enabled):
            self._rl.log(logging.WARNING, "popup-disabled",
                         "TD candidate %s not presented: popup_enabled=false", chosen.record.target_id)
            return None
        self._review_seq += 1
        review = ReviewInfo(
            session_id=self._session_id,
            review_id=self._review_seq,
            candidate=chosen,
            created_at=now,
            accept_allowed=chosen.usable,
            accept_block_reason=chosen.reason,
        )
        self._review = review
        self._set_state(TdState.REVIEW_PENDING)
        log.info(
            "TD review %d: target=%s source=%s pan=%.2f tilt=%.2f%s distance=%s (%s)",
            review.review_id,
            chosen.record.target_id,
            chosen.record.source_id,
            chosen.solution.pan_deg if chosen.solution else float("nan"),
            chosen.solution.tilt_deg if chosen.solution else float("nan"),
            " (tilt assumed)" if chosen.solution and chosen.solution.tilt_assumed else "",
            f"{chosen.distance_value:.3f}" if chosen.distance_value is not None else "-",
            chosen.distance_label,
        )
        self.review_requested.emit(review)
        self._emit_status(force=True)
        return review

    def _update_review_from(self, record: TargetRecord) -> None:
        self._refresh_review_validity()

    def _refresh_review_validity(self) -> None:
        """Recompute the open review with the latest target data AND the live ship pose."""
        review = self._review
        if review is None:
            return
        latest = self._cache.get(review.candidate.record.target_id) or review.candidate.record
        fresh = self._cache.is_fresh(latest, self._clock())
        cand = self._candidate_for(latest)
        if cand.solution is None:
            # Pose lost / not convertible: keep the last geometry on screen, block ACCEPT.
            display = review.candidate
            allowed, reason = False, cand.reason or "target not convertible"
        else:
            display = Candidate(
                record=cand.record,
                solution=cand.solution,
                usable=cand.usable,
                reason=cand.reason,
                in_limits=cand.in_limits,
                distance_value=review.candidate.distance_value,
                distance_label=review.candidate.distance_label,
            )
            allowed = cand.usable and fresh
            reason = cand.reason if not cand.usable else ("" if fresh else "target data stale")
        if (
            allowed != review.accept_allowed
            or reason != review.accept_block_reason
            or display.record is not review.candidate.record
            or _geometry_changed(review.candidate.solution, display.solution)
        ):
            self._review = ReviewInfo(
                session_id=review.session_id,
                review_id=review.review_id,
                candidate=display,
                created_at=review.created_at,
                accept_allowed=allowed,
                accept_block_reason=reason,
            )
            self.review_updated.emit(self._review)

    # --------------------------------------------------------- accept/reject
    def _review_matches(self, session_id: int, review_id: int) -> bool:
        review = self._review
        return (
            review is not None
            and int(session_id) == self._session_id
            and int(review_id) == review.review_id
            and self._state == TdState.REVIEW_PENDING
        )

    def accept(self, session_id: int, review_id: int) -> Tuple[bool, str]:
        if not self._review_matches(session_id, review_id):
            log.info("TD accept ignored: stale session/review (%s/%s)", session_id, review_id)
            return False, "stale review"
        review = self._review
        assert review is not None
        td = self._cfg.target_designator
        target_id = review.candidate.record.target_id
        if not self._td_on or self._mode != TdMode.CENTRALISED.value:
            return self._refuse(target_id, "TD no longer ON/CENTRALISED")
        latest = self._cache.get(target_id) or review.candidate.record
        if not self._cache.is_fresh(latest, self._clock()):
            return self._refuse(target_id, "target data no longer fresh")
        cand = self._candidate_for(latest)
        if not cand.usable or cand.solution is None:
            return self._refuse(target_id, cand.reason or "target not usable")
        try:
            failures = [str(f) for f in (self._interlock_getter() or []) if str(f).strip()]
        except Exception as exc:  # noqa: BLE001
            failures = [f"interlock check failed: {exc}"]
        if failures:
            return self._refuse(target_id, "interlock: " + "; ".join(failures))

        sol = cand.solution
        pose_text = _pose_summary(sol)
        request = MoveRequest(
            session_id=self._session_id,
            review_id=review.review_id,
            target_id=target_id,
            pan_deg=float(sol.pan_deg),
            tilt_deg=float(sol.tilt_deg),
            pan_velocity=float(td.pan_velocity),
            pan_accel=float(td.pan_accel),
            pan_decel=float(td.pan_decel),
            tilt_velocity=float(td.tilt_velocity),
            tilt_accel=float(td.tilt_accel),
            tilt_decel=float(td.tilt_decel),
        )
        summary = (
            f"target={target_id} PAN {request.pan_deg:+.2f} deg (v={request.pan_velocity:g} a={request.pan_accel:g} "
            f"d={request.pan_decel:g}) TILT {request.tilt_deg:+.2f} deg (v={request.tilt_velocity:g} "
            f"a={request.tilt_accel:g} d={request.tilt_decel:g}){' [tilt assumed]' if sol.tilt_assumed else ''}"
            f"{pose_text}"
        )
        if bool(td.drive_output_enabled) and not bool(td.dry_run):
            try:
                sent, detail = self._send_move(request)
            except Exception as exc:  # noqa: BLE001
                sent, detail = False, f"send failed: {exc}"
            if not sent:
                return self._refuse(target_id, f"drive command not sent: {detail}")
            self._message("INFO", f"TD ACCEPT: slewing {summary}")
        elif bool(td.dry_run):
            self._message("INFO", f"TD DRY-RUN: would send {summary}")
        else:
            self._message("WARN", f"TD drive output disabled: would send {summary}")

        self.history.append(
            {"event": "ACCEPTED", "target_id": target_id, "target_timestamp": latest.timestamp, "at": self._clock()}
        )
        self._accepted_positions[target_id] = (request.pan_deg, request.tilt_deg)
        if len(self._accepted_positions) > 1000:
            self._accepted_positions.pop(next(iter(self._accepted_positions)))
        self._suppress(target_id)
        self._review = None
        self._move = {
            "session_id": self._session_id,
            "target_id": target_id,
            "pan": request.pan_deg,
            "tilt": request.tilt_deg,
            "deadline": self._mono() + float(td.move_timeout_s),
        }
        self.review_closed.emit(request.session_id, request.review_id, "accepted")
        self._set_state(TdState.ACCEPTED_MOVING)
        self._emit_status(force=True)
        return True, summary

    def reject(self, session_id: int, review_id: int) -> bool:
        if not self._review_matches(session_id, review_id):
            log.info("TD reject ignored: stale session/review (%s/%s)", session_id, review_id)
            return False
        review = self._review
        assert review is not None
        record = review.candidate.record
        now = self._clock()
        self.history.append(
            {"event": "REJECTED", "target_id": record.target_id, "target_timestamp": record.timestamp, "at": now}
        )
        if self._publisher is not None:
            self._publisher.publish(build_reject_event(record.target_id, now))
        self._suppress(record.target_id)
        self._review = None
        self.review_closed.emit(review.session_id, review.review_id, "rejected")
        self._set_state(TdState.REJECTED)
        self._message("INFO", f"TD target {record.target_id} rejected by operator")
        self._set_state(TdState.MONITORING)
        self._schedule_selection()
        self._emit_status(force=True)
        return True

    def _refuse(self, target_id: str, reason: str) -> Tuple[bool, str]:
        review = self._review
        self.history.append({"event": "CANCELLED", "target_id": target_id, "reason": reason, "at": self._clock()})
        self._suppress(target_id)
        self._review = None
        if review is not None:
            self.review_closed.emit(review.session_id, review.review_id, f"cancelled: {reason}")
        self._message("ERROR", f"TD accept refused for {target_id}: {reason}")
        self._set_state(TdState.MONITORING)
        self._emit_status(force=True)
        return False, reason

    # ------------------------------------------------------------ move wait
    def _check_move_progress(self) -> None:
        move = self._move
        if move is None or self._state != TdState.ACCEPTED_MOVING:
            return
        tol = float(self._cfg.target_designator.arrival_tolerance_deg)
        try:
            fb = self._feedback_getter()
        except Exception:  # noqa: BLE001
            fb = None
        if fb is not None and fb.valid and fb.pan_deg is not None and fb.tilt_deg is not None:
            if abs(float(fb.pan_deg) - move["pan"]) <= tol and abs(float(fb.tilt_deg) - move["tilt"]) <= tol:
                self._suppressed.pop(move["target_id"], None)
                self._move = None
                self._message("INFO", f"TD drive arrived at target {move['target_id']}")
                self._set_state(TdState.MONITORING)
                self._schedule_selection()
                return
        if self._mono() >= float(move["deadline"]):
            self._move = None
            actual = (
                f"PAN {fb.pan_deg:+.2f} TILT {fb.tilt_deg:+.2f}"
                if fb is not None and fb.pan_deg is not None and fb.tilt_deg is not None else "unavailable"
            )
            valid = bool(fb is not None and fb.valid)
            self._message("WARN", f"TD move timeout for target {move['target_id']}; "
                          f"feedback valid={valid} actual={actual}; monitoring resumed")
            self._set_state(TdState.MONITORING)
            self._schedule_selection()

    # ------------------------------------------------------------ heartbeat
    def publish_heartbeat(self) -> bool:
        if not self._running or self._publisher is None:
            return False
        connected = bool(self._receiver.status()[0]) if self._receiver is not None else False
        pose = self.pose()
        ref = self._cfg.td_reference
        return self._publisher.publish(
            build_heartbeat(
                td_on=self._td_on,
                mode=self._mode,
                state=self._state.value,
                receiver_connected=connected,
                active_review=self._review is not None,
                drive_busy=self._state == TdState.ACCEPTED_MOVING,
                imu_fresh=pose.imu_fresh,
                heading_source=str(ref.heading_source),
                position_source=str(ref.position_source),
                static_fallback_active=pose.static_fallback_active,
                now=self._clock(),
            )
        )

    # -------------------------------------------------------------- status
    def status(self) -> TdStatus:
        td = self._cfg.target_designator
        if self._receiver is not None:
            connected, desc = self._receiver.status()
        else:
            connected, desc = False, self._receiver_off_reason()
        conflict = self._panel.conflict()
        pose = self.pose()
        ref = self._cfg.td_reference
        return TdStatus(
            feature_enabled=bool(td.feature_enabled),
            td_on=self._td_on,
            mode=self._mode,
            state=self._state.value,
            receiver_connected=bool(connected),
            receiver_description=str(desc),
            active_review=self._review is not None,
            drive_busy=self._state == TdState.ACCEPTED_MOVING,
            panel_monitor_active=bool(self._running and td.panel_monitor_enabled and not conflict),
            panel_conflict=conflict,
            config_errors=self._config_errors,
            cached_targets=len(self._cache),
            last_message=self._last_message,
            imu_fresh=pose.imu_fresh,
            heading_source=str(ref.heading_source),
            position_source=str(ref.position_source),
            static_fallback_active=pose.static_fallback_active,
            pose_description=describe_pose(pose),
        )

    # ------------------------------------------------------------- helpers
    def _make_panel_monitor(self) -> PanelButtonMonitor:
        td = self._cfg.target_designator
        return PanelButtonMonitor(
            int(td.panel_button_id), int(td.button_debounce_ms), self._reserved_panel_ids, clock=self._mono
        )

    def _receiver_off_reason(self) -> str:
        rx = self._cfg.td_receiver
        if not bool(self._cfg.target_designator.feature_enabled):
            return "TD FEATURE DISABLED"
        if not bool(rx.enabled):
            return "TD RX DISABLED"
        if int(rx.port) <= 0:
            return "TD RX NOT CONFIGURED (port 0)"
        if self._config_errors:
            return "TD RX BLOCKED: config invalid"
        return "TD RX STOPPED"

    def _receiver_settings_sig(self) -> Optional[tuple]:
        rx = self._cfg.td_receiver
        if not bool(rx.enabled) or int(rx.port) <= 0 or self._config_errors:
            return None
        return tuple(ReceiverSettings.from_section(rx).__dict__.items())

    def _restart_receiver(self) -> None:
        sig = self._receiver_settings_sig()
        if sig == self._receiver_sig and (sig is None or self._receiver is not None):
            return
        if self._receiver is not None:
            self._receiver.stop()
            self._receiver = None
        self._receiver_sig = sig
        if sig is None:
            return
        settings = ReceiverSettings.from_section(self._cfg.td_receiver)
        try:
            self._receiver = self._receiver_factory(settings)
            self._receiver.start()
            log.info("TD receiver started (%s %s:%d)", settings.receiver_mode,
                     settings.multicast_group or settings.bind_ip, settings.port)
        except Exception as exc:  # noqa: BLE001
            self._receiver = None
            self._message("ERROR", f"TD receiver failed to start: {exc}")

    def _restart_publisher(self) -> None:
        dg = self._cfg.td_diagnostics
        sig = None
        if bool(dg.enabled) and not self._config_errors:
            sig = (str(dg.multicast_group), int(dg.multicast_port), str(dg.iface), int(dg.ttl),
                   bool(dg.loopback), float(dg.heartbeat_hz))
        if sig == self._publisher_sig and (sig is None or self._publisher is not None):
            return
        self._heartbeat_timer.stop()
        if self._publisher is not None:
            self._publisher.stop()
            self._publisher = None
        self._publisher_sig = sig
        if sig is None:
            return
        try:
            publisher = self._publisher_factory(
                str(dg.multicast_group), int(dg.multicast_port), str(dg.iface), int(dg.ttl), bool(dg.loopback)
            )
            if publisher.start():
                self._publisher = publisher
        except Exception as exc:  # noqa: BLE001
            self._message("ERROR", f"TD diagnostics publisher failed: {exc}")
            self._publisher = None
        if self._publisher is not None and self._use_timers:
            hz = float(dg.heartbeat_hz) if math.isfinite(float(dg.heartbeat_hz)) else 1.0
            self._heartbeat_timer.start(max(100, int(round(1000.0 / max(0.1, hz)))))

    def _enter_on_off_state(self) -> None:
        if not self._running or not self._td_on:
            self._force_state(TdState.DISABLED)
        elif self._config_errors:
            self._force_state(TdState.ERROR)
        else:
            self._force_state(TdState.MONITORING)
            if self._presentation_active():
                self._schedule_selection()

    def _new_session(self, reason: str) -> None:
        self._session_id += 1
        self._select_timer.stop()
        self._selection_pending = False
        self._accepted_positions.clear()
        log.info("TD session %d: %s", self._session_id, reason)

    def _accepted_position_unchanged(self, candidate: Candidate) -> bool:
        accepted = self._accepted_positions.get(candidate.record.target_id)
        sol = candidate.solution
        if accepted is None or sol is None:
            return False
        if (abs(float(sol.pan_deg) - accepted[0]) < ACCEPTED_POSITION_HALF_STEP_DEG
                and abs(float(sol.tilt_deg) - accepted[1]) < ACCEPTED_POSITION_HALF_STEP_DEG):
            return True
        if candidate.usable:
            self._accepted_positions.pop(candidate.record.target_id, None)
        return False

    def _close_review(self, reason: str) -> None:
        review = self._review
        self._review = None
        if review is not None:
            self.history.append(
                {"event": "CANCELLED", "target_id": review.candidate.record.target_id, "reason": reason,
                 "at": self._clock()}
            )
            self.review_closed.emit(review.session_id, review.review_id, f"cancelled: {reason}")

    def _suppress(self, target_id: str) -> None:
        duration = float(self._cfg.target_designator.target_suppress_s)
        if duration > 0:
            self._suppressed[str(target_id)] = self._mono() + duration
            if len(self._suppressed) > 1000:
                for tid in sorted(self._suppressed, key=self._suppressed.get)[:500]:
                    self._suppressed.pop(tid, None)

    def _expire_suppressions(self) -> None:
        now = self._mono()
        for tid in [t for t, exp in self._suppressed.items() if exp <= now]:
            self._suppressed.pop(tid, None)

    def _set_state(self, new_state: TdState) -> None:
        if new_state == self._state:
            return
        if new_state not in TD_TRANSITIONS.get(self._state, frozenset()):
            log.error("TD illegal transition %s -> %s ignored", self._state.value, new_state.value)
            return
        log.info("TD state %s -> %s", self._state.value, new_state.value)
        self._state = new_state

    def _force_state(self, new_state: TdState) -> None:
        """Used for ON/OFF, start/stop and config re-apply, which may leave any state."""
        if new_state != self._state:
            log.info("TD state %s -> %s", self._state.value, new_state.value)
        self._state = new_state

    def _message(self, level: str, text: str) -> None:
        self._last_message = text
        {"ERROR": log.error, "WARN": log.warning}.get(level, log.info)("%s", text)
        self.operator_message.emit(level, text)

    def _emit_status(self, force: bool = False) -> None:
        status = self.status()
        key = (
            status.feature_enabled, status.td_on, status.mode, status.state, status.receiver_connected,
            status.receiver_description, status.active_review, status.drive_busy, status.panel_monitor_active,
            status.panel_conflict, status.config_errors, status.last_message, status.imu_fresh,
            status.static_fallback_active, status.pose_description,
        )
        if force or key != self._last_status_key:
            self._last_status_key = key
            self.status_changed.emit(status)


def describe_pose(pose: ShipPose) -> str:
    """Short operator text (no coordinates): which heading/position is in use or why not."""
    heading = pose.heading_label or "UNAVAILABLE"
    position = pose.position_label or "UNAVAILABLE"
    text = f"heading {heading}, position {position}"
    errors = [e for e in (pose.heading_error, pose.position_error, pose.attitude_error) if e]
    if errors:
        text += " - " + "; ".join(dict.fromkeys(errors))
    return text


def _pose_summary(sol: Any) -> str:
    parts = []
    if sol.heading_label and sol.heading_deg is not None:
        parts.append(f"heading {sol.heading_deg:.2f} deg ({sol.heading_label})")
    if sol.position_label:
        parts.append(f"position {sol.position_label}")
    if sol.attitude_compensated:
        parts.append("roll/pitch compensated")
    if sol.static_fallback:
        parts.append("STATIC FALLBACK")
    return (" [" + ", ".join(parts) + "]") if parts else ""


def _geometry_changed(old: Any, new: Any, eps_deg: float = 0.005) -> bool:
    if old is None or new is None:
        return old is not new
    if abs(float(old.pan_deg) - float(new.pan_deg)) > eps_deg or abs(float(old.tilt_deg) - float(new.tilt_deg)) > eps_deg:
        return True
    if (old.heading_label, old.position_label, old.static_fallback, old.tilt_assumed) != (
        new.heading_label, new.position_label, new.static_fallback, new.tilt_assumed
    ):
        return True
    if (old.heading_deg is None) != (new.heading_deg is None):
        return True
    return old.heading_deg is not None and abs(float(old.heading_deg) - float(new.heading_deg)) > 0.05
