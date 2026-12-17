from __future__ import annotations

import argparse
import json
import socket
import struct
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, Iterable, Optional

REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))

from wcs_hmi.axis_calibration import ui_deg_to_physical_deg, wrap_m180_180
from wcs_hmi.config import AppConfig
from wcs_hmi.controller.command_builder import CommandBuilder, CommandRequest, MOTION_SOURCE_NORMAL
from wcs_hmi.telemetry.structs import TelemetryStructs
from wcs_hmi.transport.framing import decode_datagram
from wcs_hmi.units import deg_per_s2_to_mm_per_s2, deg_per_s_to_mm_per_s


@dataclass
class AxisFeedback:
    actual_deg: Optional[float] = None
    velocity_deg_s: Optional[float] = None
    accel_deg_s2: Optional[float] = None
    feedback_ms: Optional[int] = None
    last_rx_ms: Optional[int] = None
    last_seq: Optional[int] = None


@dataclass
class MoveResult:
    target_ui_deg: float
    commanded_velocity: float
    commanded_accel: float
    commanded_decel: float
    start_deg: float
    final_deg: Optional[float]
    final_error_deg: Optional[float]
    peak_velocity_deg_s: float
    p95_velocity_deg_s: float
    filtered_peak_accel_deg_s2: float
    time_to_error_1deg_s: Optional[float]
    time_to_error_0p5deg_s: Optional[float]
    settled_1deg: bool
    settled_0p5deg: bool
    sample_count: int


class _NoopEventLog:
    def info(self, msg: str) -> None:
        return

    def warn(self, msg: str) -> None:
        return

    def error(self, msg: str) -> None:
        return


class FeedbackReceiver:
    def __init__(self, cfg: AppConfig, structs: TelemetryStructs) -> None:
        self._cfg = cfg
        self._structs = structs
        self._sock = self._open_socket()
        self.pan = AxisFeedback()
        self.tilt = AxisFeedback()

    def close(self) -> None:
        try:
            self._sock.close()
        except Exception:
            pass

    def _open_socket(self) -> socket.socket:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        if hasattr(socket, "SO_REUSEPORT"):
            try:
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
            except OSError:
                pass
        try:
            sock.bind(("", int(self._cfg.transport.port)))
        except OSError:
            sock.bind((str(self._cfg.transport.group_addr), int(self._cfg.transport.port)))

        group = socket.inet_aton(str(self._cfg.transport.group_addr))
        if self._cfg.transport.iface:
            mreq = group + socket.inet_aton(str(self._cfg.transport.iface))
        else:
            mreq = group + struct.pack("=I", socket.INADDR_ANY)
        sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, mreq)
        sock.settimeout(0.25)
        return sock

    def pump_until(self, deadline: float, axis_name: str) -> AxisFeedback:
        while time.time() < deadline:
            try:
                data, _src = self._sock.recvfrom(65535)
            except socket.timeout:
                continue
            rx_ms = int(time.time() * 1000)
            self._handle_datagram(data, rx_ms)
            axis = self.pan if axis_name == "PAN" else self.tilt
            if axis.actual_deg is not None:
                return axis
        axis = self.pan if axis_name == "PAN" else self.tilt
        return axis

    def _handle_datagram(self, data: bytes, rx_ms: int) -> None:
        try:
            header, payload_bytes = decode_datagram(data, self._structs)
            payload = json.loads(payload_bytes.decode("utf-8"))
        except Exception:
            return

        name = str(payload.get("name") or "")
        ptype = str(payload.get("type") or "")

        if name == "TelemetryPeriodic":
            body = payload.get("body")
            if isinstance(body, dict):
                self._update_from_axis_payload(body, rx_ms, header.seq)
            return
        if ptype == "continuous" and isinstance(payload, dict):
            self._update_from_axis_payload(payload, rx_ms, header.seq)
            return
        if ptype == "Reply":
            body = payload.get("body")
            if isinstance(body, dict):
                fb = body.get("feedback_state")
                if isinstance(fb, dict):
                    self._update_from_reply_feedback("PAN", fb.get("pan"), rx_ms, header.seq)
                    self._update_from_reply_feedback("TILT", fb.get("tilt"), rx_ms, header.seq)

    def _update_from_axis_payload(self, payload: Dict[str, Any], rx_ms: int, seq: int) -> None:
        axis_name = _axis_name_from_axis_id(payload.get("axis"))
        if axis_name is None:
            return
        if "angle_feedback" not in payload:
            return
        angle = _decode_lcu_angle_feedback_deg(payload.get("angle_feedback"))
        if angle is None:
            return
        axis = self.pan if axis_name == "PAN" else self.tilt
        _apply_feedback(axis, angle, rx_ms, seq, wrap_pan=(axis_name == "PAN"))

    def _update_from_reply_feedback(self, axis_name: str, payload: Any, rx_ms: int, seq: int) -> None:
        if not isinstance(payload, dict):
            return
        if "angle_feedback" not in payload:
            return
        angle = _decode_lcu_angle_feedback_deg(payload.get("angle_feedback"))
        if angle is None:
            return
        axis = self.pan if axis_name == "PAN" else self.tilt
        _apply_feedback(axis, angle, rx_ms, seq, wrap_pan=(axis_name == "PAN"))


def _axis_name_from_axis_id(value: Any) -> Optional[str]:
    try:
        axis_id = int(value)
    except Exception:
        return None
    if axis_id == 2:
        return "PAN"
    if axis_id == 1:
        return "TILT"
    return None


def _decode_lcu_angle_feedback_deg(value: Any) -> Optional[float]:
    try:
        if value is None:
            return None
        return float(value) / 100.0
    except Exception:
        return None


def _apply_feedback(axis: AxisFeedback, actual_deg: float, rx_ms: int, seq: int, *, wrap_pan: bool) -> None:
    prev_deg = axis.actual_deg
    prev_ms = axis.feedback_ms
    prev_vel = axis.velocity_deg_s
    axis.actual_deg = float(actual_deg)
    axis.feedback_ms = int(rx_ms)
    axis.last_rx_ms = int(rx_ms)
    axis.last_seq = int(seq)
    if prev_deg is None or prev_ms is None or int(rx_ms) <= int(prev_ms):
        axis.velocity_deg_s = 0.0
        axis.accel_deg_s2 = 0.0
        return
    dt_s = max(1e-3, (int(rx_ms) - int(prev_ms)) / 1000.0)
    delta_deg = float(actual_deg) - float(prev_deg)
    if wrap_pan:
        delta_deg = wrap_m180_180(delta_deg)
    velocity = delta_deg / dt_s
    axis.velocity_deg_s = float(velocity)
    if prev_vel is None:
        axis.accel_deg_s2 = 0.0
    else:
        axis.accel_deg_s2 = float((float(velocity) - float(prev_vel)) / dt_s)


def _send_tcp_payload(cfg: AppConfig, payload: Dict[str, Any]) -> None:
    raw = json.dumps(payload, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
    frame = struct.pack(">I", len(raw) & 0xFFFFFFFF) + raw
    sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    try:
        if cfg.command_tcp.bind_ip:
            sock.bind((str(cfg.command_tcp.bind_ip), 0))
        timeout_s = max(0.2, float(cfg.command_tcp.connect_timeout_ms) / 1000.0)
        sock.settimeout(timeout_s)
        sock.connect((str(cfg.command_tcp.lcu_ip), int(cfg.command_tcp.lcu_port)))
        sock.sendall(frame)
    finally:
        try:
            sock.close()
        except Exception:
            pass


def _build_move_payload(
    cfg: AppConfig,
    structs: TelemetryStructs,
    *,
    axis_name: str,
    target_ui_deg: float,
    velocity_deg_s: float,
    accel_deg_s2: float,
    decel_deg_s2: float,
) -> Dict[str, Any]:
    builder = CommandBuilder(cfg, structs)
    drive = cfg.drive_pan if axis_name == "PAN" else cfg.drive_tilt
    physical_target_deg = ui_deg_to_physical_deg(float(target_ui_deg), zero_offset_deg=float(drive.zero_offset_deg))
    req: CommandRequest = builder.cmd_home(
        axis_name,
        target_deg=physical_target_deg,
        velocity=deg_per_s_to_mm_per_s(float(velocity_deg_s)),
        accel=deg_per_s2_to_mm_per_s2(float(accel_deg_s2)),
        decel=deg_per_s2_to_mm_per_s2(float(decel_deg_s2)),
        motion_source=MOTION_SOURCE_NORMAL,
    )
    payload = builder.build(req)
    payload.setdefault("meta", {})
    payload["meta"]["axis"] = axis_name
    payload["meta"]["pri_kind"] = "MOVE"
    return payload


def _build_enable_payload(cfg: AppConfig, structs: TelemetryStructs, axis_name: str) -> Dict[str, Any]:
    builder = CommandBuilder(cfg, structs)
    payload = builder.build(builder.cmd_enable(axis_name))
    payload.setdefault("meta", {})
    payload["meta"]["axis"] = axis_name
    payload["meta"]["pri_kind"] = "ENABLE"
    return payload


def _build_halt_payload(cfg: AppConfig, structs: TelemetryStructs, axis_name: str) -> Dict[str, Any]:
    builder = CommandBuilder(cfg, structs)
    payload = builder.build(builder.cmd_halt(axis_name, motion_source=MOTION_SOURCE_NORMAL))
    payload.setdefault("meta", {})
    payload["meta"]["axis"] = axis_name
    payload["meta"]["pri_kind"] = "HALT"
    return payload


def _frange(lo: float, hi: float, steps: int) -> Iterable[float]:
    if steps <= 1:
        yield float(hi)
        return
    for idx in range(int(steps)):
        blend = float(idx) / float(steps - 1)
        yield float(lo + ((hi - lo) * blend))


def _wait_for_feedback(receiver: FeedbackReceiver, axis_name: str, timeout_s: float) -> AxisFeedback:
    deadline = time.time() + max(0.1, float(timeout_s))
    axis = receiver.pump_until(deadline, axis_name)
    if axis.actual_deg is None:
        raise RuntimeError(f"No {axis_name} feedback received within {timeout_s:.1f}s")
    return axis

def _probe_profile(
    cfg: AppConfig,
    structs: TelemetryStructs,
    receiver: FeedbackReceiver,
    *,
    axis_name: str,
    start_target_deg: float,
    end_target_deg: float,
    velocity_deg_s: float,
    accel_deg_s2: float,
    decel_deg_s2: float,
    settle_error_deg: float,
    settle_vel_deg_s: float,
    move_timeout_s: float,
) -> MoveResult:
    before = _wait_for_feedback(receiver, axis_name, 3.0)
    start_deg = float(before.actual_deg or 0.0)
    payload = _build_move_payload(
        cfg,
        structs,
        axis_name=axis_name,
        target_ui_deg=end_target_deg,
        velocity_deg_s=velocity_deg_s,
        accel_deg_s2=accel_deg_s2,
        decel_deg_s2=decel_deg_s2,
    )
    sent_ms = int(time.time() * 1000)
    _send_tcp_payload(cfg, payload)

    deadline = time.time() + max(1.0, float(move_timeout_s))
    peak_vel = 0.0
    velocity_samples: list[float] = []
    filtered_vel = 0.0
    filtered_peak_accel = 0.0
    prev_filtered_vel: Optional[float] = None
    prev_filtered_ms: Optional[int] = None
    sample_count = 0
    reached_1deg_ms: Optional[int] = None
    reached_0p5deg_ms: Optional[int] = None
    final_deg: Optional[float] = None
    final_error: Optional[float] = None
    settled_1deg = False
    settled_0p5deg = False

    while time.time() < deadline:
        axis = receiver.pump_until(time.time() + 0.5, axis_name)
        if axis.actual_deg is None or axis.feedback_ms is None or int(axis.feedback_ms) < sent_ms:
            continue
        sample_count += 1
        final_deg = float(axis.actual_deg)
        delta_deg = float(end_target_deg) - float(final_deg)
        if axis_name == "PAN":
            delta_deg = wrap_m180_180(delta_deg)
        final_error = float(delta_deg)
        inst_vel = abs(float(axis.velocity_deg_s or 0.0))
        peak_vel = max(peak_vel, inst_vel)
        velocity_samples.append(inst_vel)
        filtered_vel = (0.35 * inst_vel) + (0.65 * filtered_vel)
        if prev_filtered_vel is not None and prev_filtered_ms is not None and int(axis.feedback_ms) > int(prev_filtered_ms):
            dt_s = max(1e-3, (int(axis.feedback_ms) - int(prev_filtered_ms)) / 1000.0)
            filt_accel = abs(float(filtered_vel - prev_filtered_vel) / dt_s)
            filtered_peak_accel = max(filtered_peak_accel, filt_accel)
        prev_filtered_vel = float(filtered_vel)
        prev_filtered_ms = int(axis.feedback_ms)

        abs_err = abs(float(final_error))
        if abs_err <= 1.0:
            if reached_1deg_ms is None:
                reached_1deg_ms = int(axis.feedback_ms)
            if inst_vel <= max(float(settle_vel_deg_s), 2.0):
                settled_1deg = True
        if abs_err <= 0.5:
            if reached_0p5deg_ms is None:
                reached_0p5deg_ms = int(axis.feedback_ms)
            if inst_vel <= max(float(settle_vel_deg_s), 1.0):
                settled_0p5deg = True
        if abs_err <= float(settle_error_deg) and inst_vel <= float(settle_vel_deg_s):
            break

    time_to_error_1deg_s: Optional[float] = None
    time_to_error_0p5deg_s: Optional[float] = None
    if reached_1deg_ms is not None:
        time_to_error_1deg_s = max(0.0, (int(reached_1deg_ms) - int(sent_ms)) / 1000.0)
    if reached_0p5deg_ms is not None:
        time_to_error_0p5deg_s = max(0.0, (int(reached_0p5deg_ms) - int(sent_ms)) / 1000.0)
    p95_velocity = 0.0
    if velocity_samples:
        ordered = sorted(velocity_samples)
        p95_velocity = float(ordered[int(0.95 * (len(ordered) - 1))])
    return MoveResult(
        target_ui_deg=float(end_target_deg),
        commanded_velocity=float(velocity_deg_s),
        commanded_accel=float(accel_deg_s2),
        commanded_decel=float(decel_deg_s2),
        start_deg=float(start_deg),
        final_deg=final_deg,
        final_error_deg=final_error,
        peak_velocity_deg_s=float(peak_vel),
        p95_velocity_deg_s=float(p95_velocity),
        filtered_peak_accel_deg_s2=float(filtered_peak_accel),
        time_to_error_1deg_s=time_to_error_1deg_s,
        time_to_error_0p5deg_s=time_to_error_0p5deg_s,
        settled_1deg=bool(settled_1deg),
        settled_0p5deg=bool(settled_0p5deg),
        sample_count=int(sample_count),
    )


def _safe_targets(min_deg: float, max_deg: float, span_frac: float, margin_deg: float) -> tuple[float, float]:
    lo = float(min_deg) + float(margin_deg)
    hi = float(max_deg) - float(margin_deg)
    if hi <= lo:
        raise ValueError("Axis limits too narrow for requested safety margin")
    center = 0.5 * (lo + hi)
    half_span = min((hi - lo) * 0.5, max(0.5, (hi - lo) * 0.5 * float(span_frac)))
    return center - half_span, center + half_span


def _parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(description="Bench-test commanded drive speed/accel against live feedback.")
    p.add_argument("--config", default="config.ini")
    p.add_argument("--structs", default="multicast_telemetry_structs.json")
    p.add_argument("--axis", choices=("PAN", "TILT"), default="PAN")
    p.add_argument("--velocity-steps", type=int, default=4)
    p.add_argument("--accel-steps", type=int, default=3)
    p.add_argument("--min-velocity-frac", type=float, default=0.25)
    p.add_argument("--min-accel-frac", type=float, default=0.25)
    p.add_argument("--span-frac", type=float, default=0.70)
    p.add_argument("--margin-deg", type=float, default=3.0)
    p.add_argument("--settle-error-deg", type=float, default=0.25)
    p.add_argument("--settle-vel-deg-s", type=float, default=0.30)
    p.add_argument("--move-timeout-s", type=float, default=12.0)
    p.add_argument("--pause-s", type=float, default=0.5)
    p.add_argument("--enable-drive", action="store_true")
    return p.parse_args()


def main() -> int:
    args = _parse_args()
    cfg = AppConfig.load(str(Path(args.config)))
    structs = TelemetryStructs.load_from_file(str(Path(args.structs)))
    axis_name = str(args.axis).upper().strip()
    drive = cfg.drive_pan if axis_name == "PAN" else cfg.drive_tilt

    max_velocity = max(0.05, float(drive.velocity))
    max_accel = max(0.05, float(drive.accel))
    max_decel = max(0.05, float(drive.decel))
    min_velocity = max(0.05, max_velocity * max(0.05, float(args.min_velocity_frac)))
    min_accel = max(0.05, max_accel * max(0.05, float(args.min_accel_frac)))
    target_a, target_b = _safe_targets(float(drive.min_deg), float(drive.max_deg), float(args.span_frac), float(args.margin_deg))

    print(f"Axis: {axis_name}")
    print(f"Drive limits: min={drive.min_deg:.3f} max={drive.max_deg:.3f}")
    print(f"Probe targets: A={target_a:.3f} B={target_b:.3f}")
    print(f"Command envelope under test: velocity={min_velocity:.3f}..{max_velocity:.3f} accel/decel={min_accel:.3f}..{max_accel:.3f}")

    receiver = FeedbackReceiver(cfg, structs)
    try:
        _wait_for_feedback(receiver, axis_name, 5.0)
        if args.enable_drive:
            _send_tcp_payload(cfg, _build_enable_payload(cfg, structs, axis_name))
            time.sleep(0.5)

        results: list[MoveResult] = []
        current_target = target_a
        for velocity in _frange(min_velocity, max_velocity, int(args.velocity_steps)):
            for accel in _frange(min_accel, max_accel, int(args.accel_steps)):
                decel = min(max_decel, accel)
                next_target = target_b if current_target == target_a else target_a
                result = _probe_profile(
                    cfg,
                    structs,
                    receiver,
                    axis_name=axis_name,
                    start_target_deg=current_target,
                    end_target_deg=next_target,
                    velocity_deg_s=min(max_velocity, float(velocity)),
                    accel_deg_s2=min(max_accel, float(accel)),
                    decel_deg_s2=min(max_decel, float(decel)),
                    settle_error_deg=float(args.settle_error_deg),
                    settle_vel_deg_s=float(args.settle_vel_deg_s),
                    move_timeout_s=float(args.move_timeout_s),
                )
                results.append(result)
                current_target = next_target
                time.sleep(max(0.0, float(args.pause_s)))

        print()
        print(
            "cmd_v  cmd_a  cmd_d  peak_v  p95_v  filt_a  p95vr  arat   t_1deg  t_0p5  set1  set05  end_err  samples"
        )
        for r in results:
            p95_v_ratio = (r.p95_velocity_deg_s / r.commanded_velocity) if r.commanded_velocity > 1e-6 else 0.0
            a_ratio = (r.filtered_peak_accel_deg_s2 / r.commanded_accel) if r.commanded_accel > 1e-6 else 0.0
            t_1deg = "-" if r.time_to_error_1deg_s is None else f"{r.time_to_error_1deg_s:.2f}"
            t_0p5 = "-" if r.time_to_error_0p5deg_s is None else f"{r.time_to_error_0p5deg_s:.2f}"
            end_err = "-" if r.final_error_deg is None else f"{r.final_error_deg:+.3f}"
            print(
                f"{r.commanded_velocity:5.2f}  {r.commanded_accel:5.2f}  {r.commanded_decel:5.2f}  "
                f"{r.peak_velocity_deg_s:6.2f}  {r.p95_velocity_deg_s:5.2f}  {r.filtered_peak_accel_deg_s2:6.2f}  "
                f"{p95_v_ratio:5.2f}  {a_ratio:5.2f}  {t_1deg:>7}  {t_0p5:>6}  "
                f"{'yes' if r.settled_1deg else 'no ':>4}  {'yes' if r.settled_0p5deg else 'no ':>5}  {end_err:>7}  {r.sample_count:7d}"
            )
    finally:
        try:
            _send_tcp_payload(cfg, _build_halt_payload(cfg, structs, axis_name))
        except Exception:
            pass
        receiver.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
