from __future__ import annotations

import json
import socket
from dataclasses import dataclass


@dataclass(frozen=True)
class ExternalTrackCommandSender:
    group_ip: str
    port: int
    ttl: int = 1
    enabled: bool = True

    def __post_init__(self) -> None:
        ttl = min(max(0, int(self.ttl)), 255)
        object.__setattr__(self, "ttl", ttl)
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM, socket.IPPROTO_UDP)
        sock.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, ttl)
        object.__setattr__(self, "_sock", sock)

    def close(self) -> None:
        try:
            self._sock.close()
        except Exception:
            pass

    def send_start(self, cam_id: int, x: int, y: int, box: dict | None = None) -> bool:
        payload = {
            "type": "external_track",
            "cam_id": int(cam_id),
            "x": int(x),
            "y": int(y),
            "command": "start",
        }
        if box:
            payload.update(
                {
                    "center_x": int(x),
                    "center_y": int(y),
                    "box_x1": int(box.get("x1", 0)),
                    "box_y1": int(box.get("y1", 0)),
                    "box_x2": int(box.get("x2", 0)),
                    "box_y2": int(box.get("y2", 0)),
                    "box_w": int(box.get("w", 0)),
                    "box_h": int(box.get("h", 0)),
                }
            )
        return self._send_payload(payload)

    def send_drop(self, cam_id: int) -> bool:
        payload = {
            "type": "external_track",
            "cam_id": int(cam_id),
            "command": "drop",
        }
        return self._send_payload(payload)

    def _send_payload(self, payload: dict) -> bool:
        if not self.enabled:
            return False
        try:
            data = json.dumps(payload, separators=(",", ":")).encode("utf-8")
            self._sock.sendto(data, (self.group_ip, int(self.port)))
            return True
        except OSError:
            return False
