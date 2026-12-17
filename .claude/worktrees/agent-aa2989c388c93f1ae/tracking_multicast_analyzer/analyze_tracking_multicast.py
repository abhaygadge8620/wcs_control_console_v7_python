from __future__ import annotations

import argparse
import configparser
import csv
import html
import http.server
import json
import math
import socket
import struct
import threading
import time
from bisect import bisect_left
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple
from urllib.parse import urlparse


TRANSPORT_MAGIC = 0x4C435531
TRANSPORT_HEADER_FMT = "!IHHIQI"
TRANSPORT_HEADER_LEN = struct.calcsize(TRANSPORT_HEADER_FMT)

SCRIPT_DIR = Path(__file__).resolve().parent
DEFAULT_OUTDIR = SCRIPT_DIR / "out"
DEFAULT_TRACKER_GROUP = "239.255.2.6"
DEFAULT_TRACKER_PORT = 50106
DEFAULT_WCS_STATUS_GROUP = "239.255.2.7"
DEFAULT_WCS_STATUS_PORT = 50107


def _now_ms() -> int:
    return int(time.time() * 1000)


def _maybe_float(value: Any) -> Optional[float]:
    if value is None or isinstance(value, bool):
        return None
    try:
        return float(value)
    except Exception:
        return None


def _shortest_angle_delta_deg(new_deg: float, old_deg: float) -> float:
    delta = float(new_deg) - float(old_deg)
    while delta > 180.0:
        delta -= 360.0
    while delta <= -180.0:
        delta += 360.0
    return delta


def _unwrap_angles(values: List[Optional[float]]) -> List[Optional[float]]:
    unwrapped: List[Optional[float]] = []
    prev_raw: Optional[float] = None
    prev_unwrapped: Optional[float] = None
    for value in values:
        if value is None:
            unwrapped.append(None)
            continue
        raw = float(value)
        if prev_raw is None or prev_unwrapped is None:
            current = raw
        else:
            current = prev_unwrapped + _shortest_angle_delta_deg(raw, prev_raw)
        unwrapped.append(current)
        prev_raw = raw
        prev_unwrapped = current
    return unwrapped


def _parse_transport_json(datagram: bytes) -> Optional[dict]:
    if not datagram:
        return None
    if datagram[:1] == b"{":
        try:
            return json.loads(datagram.decode("utf-8", errors="ignore"))
        except Exception:
            return None
    if len(datagram) < TRANSPORT_HEADER_LEN:
        return None
    try:
        magic, _version, _topic_id, _seq, _timestamp_ms, payload_len = struct.unpack(
            TRANSPORT_HEADER_FMT,
            datagram[:TRANSPORT_HEADER_LEN],
        )
        if magic != TRANSPORT_MAGIC or payload_len <= 0:
            return None
        payload = datagram[TRANSPORT_HEADER_LEN:TRANSPORT_HEADER_LEN + payload_len]
        return json.loads(payload.decode("utf-8", errors="ignore"))
    except Exception:
        return None


def _local_ipv4_addresses() -> List[str]:
    candidates: List[str] = []
    try:
        hostname = socket.gethostname()
        for family, _socktype, _proto, _canonname, sockaddr in socket.getaddrinfo(hostname, None, socket.AF_INET):
            if family != socket.AF_INET:
                continue
            addr = str(sockaddr[0]).strip()
            if addr and not addr.startswith("127."):
                candidates.append(addr)
    except Exception:
        pass

    unique: List[str] = []
    seen = set()
    for candidate in candidates:
        if candidate in seen:
            continue
        seen.add(candidate)
        unique.append(candidate)
    return unique


def _ipv4_membership_candidates(iface: str) -> Tuple[List[str], Optional[str]]:
    iface_text = str(iface or "").strip()
    local_ips = _local_ipv4_addresses()
    if not iface_text:
        return local_ips + ["0.0.0.0"], None

    try:
        socket.inet_aton(iface_text)
    except OSError:
        return local_ips + ["0.0.0.0"], f"Configured iface '{iface_text}' is not an IPv4 address; falling back to local interfaces."

    candidates: List[str] = [iface_text]
    for candidate in local_ips:
        if candidate != iface_text:
            candidates.append(candidate)
    candidates.append("0.0.0.0")

    if iface_text in local_ips:
        return candidates, None
    return candidates, (
        f"Configured iface {iface_text} was not found via hostname lookup; attempting it first anyway, "
        f"then falling back to local interfaces: {', '.join(local_ips) or 'none detected'}."
    )


def _create_multicast_socket(group_addr: str, port: int, iface: str) -> socket.socket:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
    sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    if hasattr(socket, "SO_REUSEPORT"):
        try:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
        except OSError:
            pass
    try:
        sock.bind(("", int(port)))
    except OSError:
        sock.bind((str(group_addr), int(port)))
    try:
        sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_LOOP, 1)
    except OSError:
        pass
    group = socket.inet_aton(group_addr)
    candidates, warning = _ipv4_membership_candidates(iface)
    if warning:
        print(f"[warn] {warning}")
    joined = False
    join_errors: List[str] = []
    for candidate in candidates:
        try:
            iface_ip = socket.inet_aton(candidate) if candidate != "0.0.0.0" else struct.pack("=I", socket.INADDR_ANY)
            sock.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP, group + iface_ip)
            joined = True
        except OSError:
            join_errors.append(candidate)
            continue
    if not joined:
        sock.close()
        raise OSError(
            f"Failed to join multicast group {group_addr}:{port} on iface '{iface or 'default'}'; "
            f"tried candidates: {', '.join(join_errors) or 'none'}"
        )
    sock.settimeout(0.25)
    return sock


@dataclass
class TimedValue:
    t_s: float
    value: float


@dataclass
class RxStats:
    name: str
    received_packets: int = 0
    parsed_packets: int = 0
    accepted_packets: int = 0
    last_error: str = ""
    last_preview: str = ""

    def record_received(self) -> None:
        self.received_packets += 1

    def record_parsed(self) -> None:
        self.parsed_packets += 1

    def record_accepted(self) -> None:
        self.accepted_packets += 1

    def record_error(self, message: str) -> None:
        self.last_error = str(message or "")[:200]

    def record_preview(self, data: bytes) -> None:
        if self.last_preview:
            return
        preview = data[:160]
        try:
            text = preview.decode("utf-8", errors="ignore")
        except Exception:
            text = repr(preview)
        self.last_preview = text

    def as_dict(self) -> Dict[str, Any]:
        return {
            "received_packets": self.received_packets,
            "parsed_packets": self.parsed_packets,
            "accepted_packets": self.accepted_packets,
            "last_error": self.last_error,
            "last_preview": self.last_preview,
        }


class CaptureStore:
    def __init__(self) -> None:
        self._lock = threading.Lock()
        self.tracker_pan: List[TimedValue] = []
        self.tracker_tilt: List[TimedValue] = []
        self.command_pan: List[TimedValue] = []
        self.command_tilt: List[TimedValue] = []
        self.actual_pan: List[TimedValue] = []
        self.actual_tilt: List[TimedValue] = []

    def add_tracker(self, t_s: float, pan_deg: Optional[float], tilt_deg: Optional[float]) -> None:
        with self._lock:
            if pan_deg is not None:
                self.tracker_pan.append(TimedValue(t_s, float(pan_deg)))
            if tilt_deg is not None:
                self.tracker_tilt.append(TimedValue(t_s, float(tilt_deg)))

    def add_wcs_status(
        self,
        t_s: float,
        cmd_pan: Optional[float],
        cmd_tilt: Optional[float],
        actual_pan: Optional[float],
        actual_tilt: Optional[float],
    ) -> None:
        with self._lock:
            if cmd_pan is not None:
                self.command_pan.append(TimedValue(t_s, float(cmd_pan)))
            if cmd_tilt is not None:
                self.command_tilt.append(TimedValue(t_s, float(cmd_tilt)))
            if actual_pan is not None:
                self.actual_pan.append(TimedValue(t_s, float(actual_pan)))
            if actual_tilt is not None:
                self.actual_tilt.append(TimedValue(t_s, float(actual_tilt)))

    def trim_older_than(self, min_t_s: float) -> None:
        def _trim(series: List[TimedValue]) -> List[TimedValue]:
            idx = 0
            while idx < len(series) and series[idx].t_s < min_t_s:
                idx += 1
            return series[idx:]

        with self._lock:
            self.tracker_pan = _trim(self.tracker_pan)
            self.tracker_tilt = _trim(self.tracker_tilt)
            self.command_pan = _trim(self.command_pan)
            self.command_tilt = _trim(self.command_tilt)
            self.actual_pan = _trim(self.actual_pan)
            self.actual_tilt = _trim(self.actual_tilt)

    def snapshot(self) -> "CaptureStore":
        snap = CaptureStore()
        with self._lock:
            snap.tracker_pan = list(self.tracker_pan)
            snap.tracker_tilt = list(self.tracker_tilt)
            snap.command_pan = list(self.command_pan)
            snap.command_tilt = list(self.command_tilt)
            snap.actual_pan = list(self.actual_pan)
            snap.actual_tilt = list(self.actual_tilt)
        return snap


class MulticastListener(threading.Thread):
    def __init__(self, sock: socket.socket, handler, stop_event: threading.Event, name: str) -> None:
        super().__init__(name=name, daemon=True)
        self._sock = sock
        self._handler = handler
        self._stop_event = stop_event

    def run(self) -> None:
        while not self._stop_event.is_set():
            try:
                data, _addr = self._sock.recvfrom(65535)
            except socket.timeout:
                continue
            except OSError:
                break
            try:
                self._handler(data, _now_ms())
            except Exception:
                continue


def _series_to_xy(series: List[TimedValue]) -> Tuple[List[float], List[float]]:
    return [p.t_s for p in series], [p.value for p in series]


def _resample_hold(times: List[float], source_times: List[float], source_values: List[Optional[float]]) -> List[Optional[float]]:
    if not source_times:
        return [None for _ in times]
    result: List[Optional[float]] = []
    for t_s in times:
        idx = bisect_left(source_times, t_s)
        if idx < len(source_times) and source_times[idx] == t_s:
            result.append(source_values[idx])
        elif idx == 0:
            result.append(source_values[0])
        else:
            result.append(source_values[idx - 1])
    return result


def _derive_kinematics(series: List[TimedValue]) -> Dict[str, Any]:
    if len(series) < 3:
        return {
            "samples": len(series),
            "velocity_deg_s": [],
            "acceleration_deg_s2": [],
            "min_velocity_deg_s": None,
            "max_velocity_deg_s": None,
            "min_acceleration_deg_s2": None,
            "max_acceleration_deg_s2": None,
            "max_deceleration_deg_s2": None,
        }

    times = [p.t_s for p in series]
    wrapped = [p.value for p in series]
    unwrapped = _unwrap_angles(wrapped)

    vel: List[Optional[float]] = [None]
    for i in range(1, len(series)):
        dt = times[i] - times[i - 1]
        if dt <= 0.0 or unwrapped[i] is None or unwrapped[i - 1] is None:
            vel.append(None)
            continue
        vel.append((unwrapped[i] - unwrapped[i - 1]) / dt)

    acc: List[Optional[float]] = [None]
    for i in range(1, len(vel)):
        dt = times[i] - times[i - 1]
        if dt <= 0.0 or vel[i] is None or vel[i - 1] is None:
            acc.append(None)
            continue
        acc.append((vel[i] - vel[i - 1]) / dt)

    vel_values = [v for v in vel if v is not None]
    acc_values = [a for a in acc if a is not None]
    decel_values = [-a for a in acc_values if a < 0.0]

    return {
        "samples": len(series),
        "velocity_deg_s": vel,
        "acceleration_deg_s2": acc,
        "min_velocity_deg_s": min(vel_values) if vel_values else None,
        "max_velocity_deg_s": max(vel_values) if vel_values else None,
        "min_acceleration_deg_s2": min(acc_values) if acc_values else None,
        "max_acceleration_deg_s2": max(acc_values) if acc_values else None,
        "max_deceleration_deg_s2": max(decel_values) if decel_values else None,
    }


def _extract_nested_mapping(payload: dict, *keys: str) -> dict:
    for key in keys:
        value = payload.get(key)
        if isinstance(value, dict):
            return value
    return {}


def _axis_mapping(axes: dict, axis_name: str) -> dict:
    if not isinstance(axes, dict):
        return {}
    variants = (
        axis_name,
        axis_name.lower(),
        axis_name.upper(),
        axis_name.capitalize(),
    )
    for variant in variants:
        value = axes.get(variant)
        if isinstance(value, dict):
            return value
    return {}


def _angle_feedback_to_deg(value: Any) -> Optional[float]:
    raw = _maybe_float(value)
    if raw is None:
        return None
    return raw / 100.0


def _extract_wcs_axes(payload: dict) -> Tuple[Optional[float], Optional[float], Optional[float], Optional[float]]:
    axes = _extract_nested_mapping(payload, "axes")
    pan = _axis_mapping(axes, "pan")
    tilt = _axis_mapping(axes, "tilt")

    cmd_pan = _maybe_float(pan.get("commanded_deg"))
    cmd_tilt = _maybe_float(tilt.get("commanded_deg"))
    act_pan = _maybe_float(pan.get("actual_deg"))
    act_tilt = _maybe_float(tilt.get("actual_deg"))

    if cmd_pan is not None or cmd_tilt is not None or act_pan is not None or act_tilt is not None:
        return cmd_pan, cmd_tilt, act_pan, act_tilt

    body = _extract_nested_mapping(payload, "body")
    drive_state = _extract_nested_mapping(body, "drive_state")
    feedback_state = _extract_nested_mapping(body, "feedback_state")
    pan_drive = _axis_mapping(drive_state, "pan")
    tilt_drive = _axis_mapping(drive_state, "tilt")
    pan_feedback = _axis_mapping(feedback_state, "pan")
    tilt_feedback = _axis_mapping(feedback_state, "tilt")

    return (
        _maybe_float(pan_drive.get("target_deg")),
        _maybe_float(tilt_drive.get("target_deg")),
        _angle_feedback_to_deg(pan_feedback.get("angle_feedback")),
        _angle_feedback_to_deg(tilt_feedback.get("angle_feedback")),
    )


def _html_series(name: str, times: List[float], values: List[Optional[float]]) -> Dict[str, Any]:
    return {"name": name, "times": times, "values": values}


def _build_live_html() -> str:
    return """<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <title>Tracking Multicast Analyzer Live</title>
  <style>
    body { font-family: Segoe UI, Arial, sans-serif; margin: 16px; background: #f4f1ea; color: #1f2328; }
    h1 { margin: 0 0 8px; }
    .meta { white-space: pre-wrap; font-family: Consolas, monospace; font-size: 12px; background: #fff; padding: 12px; border: 1px solid #d0c7b8; }
    .grid { display: grid; grid-template-columns: 1fr 1fr; gap: 16px; margin-top: 16px; }
    .card { background: #fff; border: 1px solid #d0c7b8; padding: 12px; }
    canvas { width: 100%; height: 320px; background: #fffdf8; border: 1px solid #e3dacc; }
    .legend span { display: inline-block; margin-right: 12px; font-size: 12px; }
    .status { margin: 8px 0 0; font-size: 12px; }
  </style>
</head>
<body>
  <h1>Tracking Multicast Analyzer Live</h1>
  <div class="status" id="status">Waiting for data...</div>
  <div class="meta" id="summary"></div>
  <div class="grid">
    <div class="card">
      <h3>PAN</h3>
      <div class="legend">
        <span style="color:#1f77b4">Tracker Offset</span>
        <span style="color:#d62728">WCS Commanded</span>
        <span style="color:#2ca02c">Actual Drive</span>
      </div>
      <canvas id="pan_main" width="900" height="320"></canvas>
    </div>
    <div class="card">
      <h3>TILT</h3>
      <div class="legend">
        <span style="color:#1f77b4">Tracker Offset</span>
        <span style="color:#d62728">WCS Commanded</span>
        <span style="color:#2ca02c">Actual Drive</span>
      </div>
      <canvas id="tilt_main" width="900" height="320"></canvas>
    </div>
    <div class="card">
      <h3>PAN Slip</h3>
      <div class="legend"><span style="color:#9467bd">Slip</span></div>
      <canvas id="pan_slip" width="900" height="320"></canvas>
    </div>
    <div class="card">
      <h3>TILT Slip</h3>
      <div class="legend"><span style="color:#9467bd">Slip</span></div>
      <canvas id="tilt_slip" width="900" height="320"></canvas>
    </div>
  </div>
  <script>
    function drawPlot(canvasId, times, seriesList) {
      const canvas = document.getElementById(canvasId);
      const ctx = canvas.getContext("2d");
      const pad = { left: 48, right: 16, top: 16, bottom: 28 };
      const w = canvas.width;
      const h = canvas.height;
      const allYs = [];
      for (const s of seriesList) {
        for (const v of s.values) {
          if (typeof v === "number" && Number.isFinite(v)) allYs.push(v);
        }
      }
      ctx.clearRect(0, 0, w, h);
      ctx.fillStyle = "#fffdf8";
      ctx.fillRect(0, 0, w, h);
      if (!times.length || !allYs.length) {
        ctx.fillStyle = "#666";
        ctx.fillText("No data", 20, 20);
        return;
      }
      const minX = times[0];
      const maxX = times[times.length - 1];
      let minY = Math.min(...allYs);
      let maxY = Math.max(...allYs);
      if (minY === maxY) { minY -= 1; maxY += 1; }
      const xScale = x => pad.left + ((x - minX) / Math.max(1e-6, maxX - minX)) * (w - pad.left - pad.right);
      const yScale = y => h - pad.bottom - ((y - minY) / Math.max(1e-6, maxY - minY)) * (h - pad.top - pad.bottom);

      ctx.strokeStyle = "#ddd";
      ctx.lineWidth = 1;
      for (let i = 0; i < 5; i++) {
        const y = pad.top + (i / 4) * (h - pad.top - pad.bottom);
        ctx.beginPath();
        ctx.moveTo(pad.left, y);
        ctx.lineTo(w - pad.right, y);
        ctx.stroke();
      }
      ctx.strokeStyle = "#333";
      ctx.beginPath();
      ctx.moveTo(pad.left, pad.top);
      ctx.lineTo(pad.left, h - pad.bottom);
      ctx.lineTo(w - pad.right, h - pad.bottom);
      ctx.stroke();

      ctx.fillStyle = "#333";
      ctx.font = "12px Segoe UI";
      ctx.fillText(minY.toFixed(2), 4, h - pad.bottom);
      ctx.fillText(maxY.toFixed(2), 4, pad.top + 10);
      ctx.fillText(minX.toFixed(2) + "s", pad.left, h - 6);
      ctx.fillText(maxX.toFixed(2) + "s", w - pad.right - 40, h - 6);

      for (const s of seriesList) {
        ctx.strokeStyle = s.color;
        ctx.lineWidth = 1.5;
        ctx.beginPath();
        let started = false;
        for (let i = 0; i < times.length; i++) {
          const v = s.values[i];
          if (!(typeof v === "number" && Number.isFinite(v))) {
            started = false;
            continue;
          }
          const x = xScale(times[i]);
          const y = yScale(v);
          if (!started) {
            ctx.moveTo(x, y);
            started = true;
          } else {
            ctx.lineTo(x, y);
          }
        }
        ctx.stroke();
      }
    }

    async function refresh() {
      try {
        const resp = await fetch("/latest.json?ts=" + Date.now(), { cache: "no-store" });
        const data = await resp.json();
        document.getElementById("summary").textContent = JSON.stringify(data.summary, null, 2);
        document.getElementById("status").textContent =
          "Updated " + new Date(data.generated_at_ms).toLocaleTimeString() +
          " | window " + data.window_s + "s";
        const times = data.times || [];
        drawPlot("pan_main", times, [
          { color: "#1f77b4", values: data.series.pan.tracker.values },
          { color: "#d62728", values: data.series.pan.command.values },
          { color: "#2ca02c", values: data.series.pan.actual.values },
        ]);
        drawPlot("tilt_main", times, [
          { color: "#1f77b4", values: data.series.tilt.tracker.values },
          { color: "#d62728", values: data.series.tilt.command.values },
          { color: "#2ca02c", values: data.series.tilt.actual.values },
        ]);
        drawPlot("pan_slip", times, [{ color: "#9467bd", values: data.series.pan.slip.values }]);
        drawPlot("tilt_slip", times, [{ color: "#9467bd", values: data.series.tilt.slip.values }]);
      } catch (err) {
        document.getElementById("status").textContent = "Refresh failed: " + err;
      }
    }
    refresh();
    setInterval(refresh, 500);
  </script>
</body>
</html>
"""


def _build_html_plot(summary: Dict[str, Any], base_times: List[float], series: Dict[str, Dict[str, Dict[str, Any]]]) -> str:
    payload = {
        "summary": summary,
        "times": base_times,
        "series": series,
    }
    return f"""<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <title>Tracking Multicast Analyzer</title>
  <style>
    body {{ font-family: Segoe UI, Arial, sans-serif; margin: 16px; background: #f4f1ea; color: #1f2328; }}
    h1 {{ margin: 0 0 8px; }}
    .meta {{ white-space: pre-wrap; font-family: Consolas, monospace; font-size: 12px; background: #fff; padding: 12px; border: 1px solid #d0c7b8; }}
    .grid {{ display: grid; grid-template-columns: 1fr 1fr; gap: 16px; margin-top: 16px; }}
    .card {{ background: #fff; border: 1px solid #d0c7b8; padding: 12px; }}
    canvas {{ width: 100%; height: 320px; background: #fffdf8; border: 1px solid #e3dacc; }}
    .legend span {{ display: inline-block; margin-right: 12px; font-size: 12px; }}
  </style>
</head>
<body>
  <h1>Tracking Multicast Analyzer</h1>
  <div class="meta" id="summary"></div>
  <div class="grid">
    <div class="card">
      <h3>PAN</h3>
      <div class="legend">
        <span style="color:#1f77b4">Tracker Offset</span>
        <span style="color:#d62728">WCS Commanded</span>
        <span style="color:#2ca02c">Actual Drive</span>
      </div>
      <canvas id="pan_main" width="900" height="320"></canvas>
    </div>
    <div class="card">
      <h3>TILT</h3>
      <div class="legend">
        <span style="color:#1f77b4">Tracker Offset</span>
        <span style="color:#d62728">WCS Commanded</span>
        <span style="color:#2ca02c">Actual Drive</span>
      </div>
      <canvas id="tilt_main" width="900" height="320"></canvas>
    </div>
    <div class="card">
      <h3>PAN Slip</h3>
      <div class="legend">
        <span style="color:#9467bd">Slip</span>
      </div>
      <canvas id="pan_slip" width="900" height="320"></canvas>
    </div>
    <div class="card">
      <h3>TILT Slip</h3>
      <div class="legend">
        <span style="color:#9467bd">Slip</span>
      </div>
      <canvas id="tilt_slip" width="900" height="320"></canvas>
    </div>
  </div>
  <script>
    const data = {json.dumps(payload)};
    const summaryEl = document.getElementById("summary");
    summaryEl.textContent = JSON.stringify(data.summary, null, 2);

    function finiteValues(values) {{
      return values.filter(v => typeof v === "number" && Number.isFinite(v));
    }}

    function drawPlot(canvasId, seriesList) {{
      const canvas = document.getElementById(canvasId);
      const ctx = canvas.getContext("2d");
      const pad = {{ left: 48, right: 16, top: 16, bottom: 28 }};
      const w = canvas.width;
      const h = canvas.height;
      const xs = data.times;
      const allYs = [];
      for (const s of seriesList) {{
        for (const v of s.values) {{
          if (typeof v === "number" && Number.isFinite(v)) allYs.push(v);
        }}
      }}
      if (!xs.length || !allYs.length) {{
        ctx.fillStyle = "#666";
        ctx.fillText("No data", 20, 20);
        return;
      }}
      const minX = xs[0];
      const maxX = xs[xs.length - 1];
      let minY = Math.min(...allYs);
      let maxY = Math.max(...allYs);
      if (minY === maxY) {{
        minY -= 1;
        maxY += 1;
      }}
      const xScale = x => pad.left + ((x - minX) / Math.max(1e-6, maxX - minX)) * (w - pad.left - pad.right);
      const yScale = y => h - pad.bottom - ((y - minY) / Math.max(1e-6, maxY - minY)) * (h - pad.top - pad.bottom);

      ctx.clearRect(0, 0, w, h);
      ctx.fillStyle = "#fffdf8";
      ctx.fillRect(0, 0, w, h);
      ctx.strokeStyle = "#ddd";
      ctx.lineWidth = 1;
      for (let i = 0; i < 5; i++) {{
        const y = pad.top + (i / 4) * (h - pad.top - pad.bottom);
        ctx.beginPath();
        ctx.moveTo(pad.left, y);
        ctx.lineTo(w - pad.right, y);
        ctx.stroke();
      }}
      ctx.strokeStyle = "#333";
      ctx.beginPath();
      ctx.moveTo(pad.left, pad.top);
      ctx.lineTo(pad.left, h - pad.bottom);
      ctx.lineTo(w - pad.right, h - pad.bottom);
      ctx.stroke();

      ctx.fillStyle = "#333";
      ctx.font = "12px Segoe UI";
      ctx.fillText(minY.toFixed(2), 4, h - pad.bottom);
      ctx.fillText(maxY.toFixed(2), 4, pad.top + 10);
      ctx.fillText(minX.toFixed(2) + "s", pad.left, h - 6);
      ctx.fillText(maxX.toFixed(2) + "s", w - pad.right - 40, h - 6);

      for (const s of seriesList) {{
        ctx.strokeStyle = s.color;
        ctx.lineWidth = 1.5;
        ctx.beginPath();
        let started = false;
        for (let i = 0; i < xs.length; i++) {{
          const v = s.values[i];
          if (!(typeof v === "number" && Number.isFinite(v))) {{
            started = false;
            continue;
          }}
          const x = xScale(xs[i]);
          const y = yScale(v);
          if (!started) {{
            ctx.moveTo(x, y);
            started = true;
          }} else {{
            ctx.lineTo(x, y);
          }}
        }}
        ctx.stroke();
      }}
    }}

    drawPlot("pan_main", [
      {{ color: "#1f77b4", values: data.series.pan.tracker.values }},
      {{ color: "#d62728", values: data.series.pan.command.values }},
      {{ color: "#2ca02c", values: data.series.pan.actual.values }},
    ]);
    drawPlot("tilt_main", [
      {{ color: "#1f77b4", values: data.series.tilt.tracker.values }},
      {{ color: "#d62728", values: data.series.tilt.command.values }},
      {{ color: "#2ca02c", values: data.series.tilt.actual.values }},
    ]);
    drawPlot("pan_slip", [
      {{ color: "#9467bd", values: data.series.pan.slip.values }},
    ]);
    drawPlot("tilt_slip", [
      {{ color: "#9467bd", values: data.series.tilt.slip.values }},
    ]);
  </script>
</body>
</html>
"""


def _build_export_payload(store: CaptureStore) -> Tuple[List[float], Dict[str, Any], Dict[str, Dict[str, Dict[str, Any]]]]:
    snap = store.snapshot()

    pan_tracker_t, pan_tracker_v = _series_to_xy(snap.tracker_pan)
    tilt_tracker_t, tilt_tracker_v = _series_to_xy(snap.tracker_tilt)
    pan_cmd_t, pan_cmd_v = _series_to_xy(snap.command_pan)
    tilt_cmd_t, tilt_cmd_v = _series_to_xy(snap.command_tilt)
    pan_act_t, pan_act_v = _series_to_xy(snap.actual_pan)
    tilt_act_t, tilt_act_v = _series_to_xy(snap.actual_tilt)

    pan_cmd_stats = _derive_kinematics(snap.command_pan)
    tilt_cmd_stats = _derive_kinematics(snap.command_tilt)
    pan_act_stats = _derive_kinematics(snap.actual_pan)
    tilt_act_stats = _derive_kinematics(snap.actual_tilt)

    base_times = sorted(set(pan_cmd_t + pan_act_t + pan_tracker_t + tilt_cmd_t + tilt_act_t + tilt_tracker_t))
    pan_tracker_r = _resample_hold(base_times, pan_tracker_t, pan_tracker_v)
    tilt_tracker_r = _resample_hold(base_times, tilt_tracker_t, tilt_tracker_v)
    pan_cmd_r = _resample_hold(base_times, pan_cmd_t, pan_cmd_v)
    tilt_cmd_r = _resample_hold(base_times, tilt_cmd_t, tilt_cmd_v)
    pan_act_r = _resample_hold(base_times, pan_act_t, pan_act_v)
    tilt_act_r = _resample_hold(base_times, tilt_act_t, tilt_act_v)

    pan_slip = [
        None if c is None or a is None else c - a
        for c, a in zip(pan_cmd_r, pan_act_r)
    ]
    tilt_slip = [
        None if c is None or a is None else c - a
        for c, a in zip(tilt_cmd_r, tilt_act_r)
    ]

    summary = {
        "samples": {
            "tracker_pan": len(snap.tracker_pan),
            "tracker_tilt": len(snap.tracker_tilt),
            "command_pan": len(snap.command_pan),
            "command_tilt": len(snap.command_tilt),
            "actual_pan": len(snap.actual_pan),
            "actual_tilt": len(snap.actual_tilt),
        },
        "pan": {
            "command": {k: v for k, v in pan_cmd_stats.items() if not isinstance(v, list)},
            "actual": {k: v for k, v in pan_act_stats.items() if not isinstance(v, list)},
            "max_abs_slip_deg": max((abs(v) for v in pan_slip if v is not None), default=None),
        },
        "tilt": {
            "command": {k: v for k, v in tilt_cmd_stats.items() if not isinstance(v, list)},
            "actual": {k: v for k, v in tilt_act_stats.items() if not isinstance(v, list)},
            "max_abs_slip_deg": max((abs(v) for v in tilt_slip if v is not None), default=None),
        },
    }

    html_payload = {
        "pan": {
            "tracker": _html_series("tracker", base_times, pan_tracker_r),
            "command": _html_series("command", base_times, pan_cmd_r),
            "actual": _html_series("actual", base_times, pan_act_r),
            "slip": _html_series("slip", base_times, pan_slip),
        },
        "tilt": {
            "tracker": _html_series("tracker", base_times, tilt_tracker_r),
            "command": _html_series("command", base_times, tilt_cmd_r),
            "actual": _html_series("actual", base_times, tilt_act_r),
            "slip": _html_series("slip", base_times, tilt_slip),
        },
    }
    return base_times, summary, html_payload


def _summary_with_stats(summary: Dict[str, Any], stats: Dict[str, RxStats]) -> Dict[str, Any]:
    result = dict(summary)
    result["rx"] = {name: stat.as_dict() for name, stat in stats.items()}
    return result


def _plot_and_export(store: CaptureStore, outdir: Path, prefix: str) -> None:
    outdir.mkdir(parents=True, exist_ok=True)
    base_times, summary, html_payload = _build_export_payload(store)

    pan_tracker_r = html_payload["pan"]["tracker"]["values"]
    tilt_tracker_r = html_payload["tilt"]["tracker"]["values"]
    pan_cmd_r = html_payload["pan"]["command"]["values"]
    tilt_cmd_r = html_payload["tilt"]["command"]["values"]
    pan_act_r = html_payload["pan"]["actual"]["values"]
    tilt_act_r = html_payload["tilt"]["actual"]["values"]
    pan_slip = html_payload["pan"]["slip"]["values"]
    tilt_slip = html_payload["tilt"]["slip"]["values"]

    csv_path = outdir / f"{prefix}.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as fh:
        writer = csv.writer(fh)
        writer.writerow(
            [
                "t_s",
                "tracker_pan_offset_deg",
                "tracker_tilt_offset_deg",
                "command_pan_deg",
                "command_tilt_deg",
                "actual_pan_deg",
                "actual_tilt_deg",
                "slip_pan_deg",
                "slip_tilt_deg",
            ]
        )
        for row in zip(base_times, pan_tracker_r, tilt_tracker_r, pan_cmd_r, tilt_cmd_r, pan_act_r, tilt_act_r, pan_slip, tilt_slip):
            writer.writerow(row)

    json_path = outdir / f"{prefix}_summary.json"
    json_path.write_text(json.dumps(summary, indent=2), encoding="utf-8")

    html_path = outdir / f"{prefix}.html"
    html_path.write_text(_build_html_plot(summary, base_times, html_payload), encoding="utf-8")

    print(f"Wrote plot: {html_path}")
    print(f"Wrote CSV:  {csv_path}")
    print(f"Wrote JSON: {json_path}")


class LiveRequestHandler(http.server.SimpleHTTPRequestHandler):
    def __init__(self, *args, directory: str, **kwargs) -> None:
        super().__init__(*args, directory=directory, **kwargs)

    def log_message(self, format: str, *args) -> None:
        return

    def do_GET(self) -> None:
        parsed = urlparse(self.path)
        self.path = parsed.path or "/"
        return super().do_GET()


def _run_live_mode(
    store: CaptureStore,
    outdir: Path,
    stop_event: threading.Event,
    window_s: float,
    http_port: int,
    stats: Dict[str, RxStats],
    start_monotonic: float,
) -> None:
    outdir.mkdir(parents=True, exist_ok=True)
    index_path = outdir / "index.html"
    latest_path = outdir / "latest.json"
    index_path.write_text(_build_live_html(), encoding="utf-8")

    handler = lambda *args, **kwargs: LiveRequestHandler(*args, directory=str(outdir), **kwargs)
    server = http.server.ThreadingHTTPServer(("127.0.0.1", int(http_port)), handler)
    server.timeout = 0.5

    def _server_loop() -> None:
        while not stop_event.is_set():
            server.handle_request()
        server.server_close()

    server_thread = threading.Thread(target=_server_loop, name="tracking-live-http", daemon=True)
    server_thread.start()

    print(f"Live view: http://127.0.0.1:{http_port}/")
    try:
        while not stop_event.is_set():
            current_t_s = time.monotonic() - start_monotonic
            store.trim_older_than(current_t_s - window_s)
            base_times, summary, html_payload = _build_export_payload(store)
            payload = {
                "generated_at_ms": _now_ms(),
                "window_s": window_s,
                "times": base_times,
                "summary": _summary_with_stats(summary, stats),
                "series": html_payload,
            }
            latest_path.write_text(json.dumps(payload), encoding="utf-8")
            time.sleep(0.5)
    finally:
        stop_event.set()
        try:
            with socket.create_connection(("127.0.0.1", int(http_port)), timeout=0.5):
                pass
        except Exception:
            pass
        server_thread.join(timeout=2.0)


def _load_optional_config(path: Optional[Path]) -> configparser.ConfigParser:
    cp = configparser.ConfigParser()
    if path is None:
        return cp
    try:
        if path.exists():
            cp.read(path, encoding="utf-8")
    except OSError:
        pass
    return cp


def _load_configs(main_display_cfg: Optional[Path], wcs_cfg: Optional[Path]) -> Dict[str, Any]:
    md = _load_optional_config(main_display_cfg)
    wcs = _load_optional_config(wcs_cfg)
    return {
        "tracker_group": md.get("tracker_telemetry_publish", "group_ip", fallback=DEFAULT_TRACKER_GROUP),
        "tracker_port": md.getint("tracker_telemetry_publish", "port", fallback=DEFAULT_TRACKER_PORT),
        "tracker_iface": wcs.get("tracker_telemetry", "iface", fallback=""),
        "wcs_status_group": wcs.get("wcs_status_multicast", "group_addr", fallback=DEFAULT_WCS_STATUS_GROUP),
        "wcs_status_port": wcs.getint("wcs_status_multicast", "port", fallback=DEFAULT_WCS_STATUS_PORT),
        "wcs_status_iface": wcs.get("wcs_status_multicast", "iface", fallback=""),
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Capture tracker, command, and actual drive curves from multicast and derive kinematics.")
    parser.add_argument("--duration-s", type=float, default=30.0, help="Capture duration in seconds.")
    parser.add_argument("--iface", type=str, default="", help="Override multicast interface IPv4 for all listeners.")
    parser.add_argument("--tracker-group", type=str, default="", help=f"Tracker multicast group. Default {DEFAULT_TRACKER_GROUP}.")
    parser.add_argument("--tracker-port", type=int, default=0, help=f"Tracker multicast port. Default {DEFAULT_TRACKER_PORT}.")
    parser.add_argument("--tracker-iface", type=str, default="", help="Tracker multicast interface IPv4.")
    parser.add_argument("--wcs-status-group", type=str, default="", help=f"WCS status multicast group. Default {DEFAULT_WCS_STATUS_GROUP}.")
    parser.add_argument("--wcs-status-port", type=int, default=0, help=f"WCS status multicast port. Default {DEFAULT_WCS_STATUS_PORT}.")
    parser.add_argument("--wcs-status-iface", type=str, default="", help="WCS status multicast interface IPv4.")
    parser.add_argument("--main-display-config", type=Path, default=None, help="Optional path to Main Display config.ini.")
    parser.add_argument("--wcs-config", type=Path, default=None, help="Optional path to WCS config.ini.")
    parser.add_argument("--outdir", type=Path, default=DEFAULT_OUTDIR)
    parser.add_argument("--prefix", type=str, default="", help="Output file prefix. Defaults to timestamp.")
    parser.add_argument("--live", action="store_true", help="Run as a real-time browser-served monitor.")
    parser.add_argument("--window-s", type=float, default=30.0, help="Rolling window for live mode.")
    parser.add_argument("--http-port", type=int, default=8787, help="Local HTTP port for live mode.")
    args = parser.parse_args()

    cfg = _load_configs(args.main_display_config, args.wcs_config)
    tracker_group = str(args.tracker_group or cfg["tracker_group"] or DEFAULT_TRACKER_GROUP)
    tracker_port = int(args.tracker_port or cfg["tracker_port"] or DEFAULT_TRACKER_PORT)
    wcs_status_group = str(args.wcs_status_group or cfg["wcs_status_group"] or DEFAULT_WCS_STATUS_GROUP)
    wcs_status_port = int(args.wcs_status_port or cfg["wcs_status_port"] or DEFAULT_WCS_STATUS_PORT)
    iface_override = str(args.iface or "").strip()
    tracker_iface = iface_override or str(args.tracker_iface or cfg["tracker_iface"] or "")
    wcs_status_iface = iface_override or str(args.wcs_status_iface or cfg["wcs_status_iface"] or "")

    store = CaptureStore()
    stop_event = threading.Event()
    stats = {
        "tracker": RxStats("tracker"),
        "wcs_status": RxStats("wcs_status"),
    }

    tracker_sock = _create_multicast_socket(tracker_group, tracker_port, tracker_iface)
    wcs_status_sock = _create_multicast_socket(wcs_status_group, wcs_status_port, wcs_status_iface)

    start_monotonic = time.monotonic()

    def tracker_handler(data: bytes, _rx_ms: int) -> None:
        stats["tracker"].record_received()
        stats["tracker"].record_preview(data)
        payload = _parse_transport_json(data)
        if not isinstance(payload, dict):
            stats["tracker"].record_error("tracker payload parse failed")
            return
        stats["tracker"].record_parsed()
        body = payload.get("body") if isinstance(payload.get("body"), dict) else payload
        if str(body.get("type") or payload.get("type") or "").strip().lower() != "tracker_telemetry":
            return
        t_s = time.monotonic() - start_monotonic
        store.add_tracker(
            t_s,
            _maybe_float(body.get("tracker_pan_offset_deg")),
            _maybe_float(body.get("tracker_tilt_offset_deg")),
        )
        stats["tracker"].record_accepted()

    def wcs_status_handler(data: bytes, _rx_ms: int) -> None:
        stats["wcs_status"].record_received()
        stats["wcs_status"].record_preview(data)
        payload = _parse_transport_json(data)
        if not isinstance(payload, dict):
            stats["wcs_status"].record_error("wcs status payload parse failed")
            return
        stats["wcs_status"].record_parsed()
        header = payload.get("header") if isinstance(payload.get("header"), dict) else {}
        if str(header.get("topic") or "").strip() != "WcsStatus":
            return
        t_s = time.monotonic() - start_monotonic
        cmd_pan, cmd_tilt, act_pan, act_tilt = _extract_wcs_axes(payload)
        if cmd_pan is None and cmd_tilt is None and act_pan is None and act_tilt is None:
            axes = payload.get("axes")
            body = payload.get("body")
            stats["wcs_status"].record_error(
                f"no usable axis values in WcsStatus; axes_keys={list(axes.keys()) if isinstance(axes, dict) else []} "
                f"body_keys={list(body.keys()) if isinstance(body, dict) else []}"
            )
        store.add_wcs_status(t_s, cmd_pan, cmd_tilt, act_pan, act_tilt)
        stats["wcs_status"].record_accepted()

    listeners = [
        MulticastListener(tracker_sock, tracker_handler, stop_event, "tracker-mcast-rx"),
        MulticastListener(wcs_status_sock, wcs_status_handler, stop_event, "wcs-status-mcast-rx"),
    ]
    for listener in listeners:
        listener.start()

    print(
        "Listening:\n"
        f"  tracker     {tracker_group}:{tracker_port} iface={tracker_iface or 'default'}\n"
        f"  wcs_status  {wcs_status_group}:{wcs_status_port} iface={wcs_status_iface or 'default'}\n"
        f"Output dir:   {args.outdir}"
    )

    try:
        if args.live:
            print(f"Starting live mode with {args.window_s:.1f}s rolling window...")
            _run_live_mode(store, args.outdir, stop_event, float(args.window_s), int(args.http_port), stats, start_monotonic)
        else:
            print(f"Capturing for {args.duration_s:.1f}s...")
            time.sleep(max(0.1, float(args.duration_s)))
            prefix = args.prefix.strip() or time.strftime("tracking-%Y%m%d-%H%M%S")
            _plot_and_export(store, args.outdir, prefix)
            print(json.dumps({"rx": {name: stat.as_dict() for name, stat in stats.items()}}, indent=2))
    except KeyboardInterrupt:
        pass
    finally:
        stop_event.set()
        for listener in listeners:
            listener.join(timeout=1.0)
        for sock in (tracker_sock, wcs_status_sock):
            try:
                sock.close()
            except Exception:
                pass
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
