from __future__ import annotations

from dataclasses import dataclass
import json
import struct
from typing import Any, Dict, Tuple

from wcs_hmi.telemetry.structs import TelemetryStructs


HEADER_FMT = "!IHHIQI"  # magic,u16 version,u16 topic,u32 seq,u64 ts_ms,u32 payload_len
HEADER_LEN = struct.calcsize(HEADER_FMT)


@dataclass(frozen=True)
class TransportHeader:
    magic: int
    version: int
    topic_id: int
    seq: int
    timestamp_ms: int
    payload_len: int


def decode_datagram(data: bytes, structs: TelemetryStructs) -> Tuple[TransportHeader, bytes]:
    if len(data) < HEADER_LEN:
        raise ValueError(f"datagram too small: {len(data)}")
    magic, version, topic_id, seq, timestamp_ms, payload_len = struct.unpack_from(HEADER_FMT, data, 0)
    header = TransportHeader(
        magic=magic,
        version=version,
        topic_id=topic_id,
        seq=seq,
        timestamp_ms=timestamp_ms,
        payload_len=payload_len,
    )
    payload = data[HEADER_LEN:]
    if payload_len != len(payload):
        raise ValueError(f"payload_len mismatch header={payload_len} actual={len(payload)}")
    if header.magic != structs.transport_magic_u32():
        raise ValueError(f"bad magic 0x{header.magic:08X}")
    if header.version != structs.transport_version_u16():
        raise ValueError(f"bad version {header.version}")
    return header, payload


def encode_datagram(topic_id: int, seq: int, timestamp_ms: int, payload_obj: Dict[str, Any], structs: TelemetryStructs) -> bytes:
    payload_bytes = json.dumps(payload_obj, separators=(",", ":"), ensure_ascii=False).encode("utf-8")
    header = struct.pack(
        HEADER_FMT,
        structs.transport_magic_u32(),
        structs.transport_version_u16(),
        int(topic_id) & 0xFFFF,
        int(seq) & 0xFFFFFFFF,
        int(timestamp_ms) & 0xFFFFFFFFFFFFFFFF,
        len(payload_bytes) & 0xFFFFFFFF,
    )
    return header + payload_bytes

