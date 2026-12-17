from __future__ import annotations

from dataclasses import dataclass
import json
from pathlib import Path
from typing import Any, Dict, Iterable, List, Optional, Tuple


@dataclass(frozen=True)
class StructField:
    name: str
    type: str
    size_in_bytes: int


class TelemetryStructs:
    def __init__(self, raw: Dict[str, Any]) -> None:
        self.raw = raw

    @staticmethod
    def load_from_file(path: str) -> "TelemetryStructs":
        raw = json.loads(Path(path).read_text(encoding="utf-8"))
        return TelemetryStructs(raw)

    def _get_struct_fields(self, struct_name: str) -> List[StructField]:
        struct = self.raw.get(struct_name)
        if not isinstance(struct, dict):
            return []
        fields = struct.get("fields")
        if not isinstance(fields, list):
            return []
        out: List[StructField] = []
        for f in fields:
            if not isinstance(f, dict):
                continue
            name = str(f.get("name", "")).strip()
            ftype = str(f.get("type", "")).strip()
            try:
                size = int(f.get("size_in_bytes"))
            except Exception:
                size = 0
            if name:
                out.append(StructField(name=name, type=ftype, size_in_bytes=size))
        return out

    def transport_header_len(self) -> int:
        try:
            return int(self.raw["_constants"]["TRANSPORT_HEADER_LEN_BYTES"]["value_u32"])
        except Exception:
            try:
                return int(self.raw["_constants"]["TRANSPORT_HEADER_LEN_BYTES"]["value_u32_hex"], 0)
            except Exception:
                return 24

    def transport_magic_u32(self) -> int:
        try:
            s = self.raw["_constants"]["TRANSPORT_MAGIC"]["value_u32_hex"]
            return int(str(s), 0)
        except Exception:
            return 0x4C435531  # "LCU1"

    def transport_version_u16(self) -> int:
        try:
            return int(self.raw["_constants"]["TRANSPORT_VERSION"]["value_u16"])
        except Exception:
            return 1

    def transport_header_fields(self) -> List[StructField]:
        return self._get_struct_fields("TransportDatagramHeader")

    def fault_status_fields(self) -> List[str]:
        return [f.name for f in self._get_struct_fields("FaultStatus_t")]

    def drive_axis_state_fields(self) -> List[str]:
        return [f.name for f in self._get_struct_fields("DriveAxisState")]

    def wcs_axis_accepted_values(self) -> List[str]:
        try:
            vals = self.raw["_constants"]["WcsAxisString"]["accepted_values"]
            if isinstance(vals, list):
                return [str(v) for v in vals]
        except Exception:
            pass
        return ["PAN", "TILT", "BOTH", "1", "2", "3"]

    def command_type_enum(self) -> Dict[str, int]:
        try:
            vals = self.raw["_constants"]["CommandType_t"]["values"]
            if isinstance(vals, dict):
                return {str(k): int(v) for k, v in vals.items()}
        except Exception:
            pass
        return {}

    def accepted_commands(self) -> List[Dict[str, Any]]:
        obj = self.raw.get("WcsAcceptedCommands")
        if not isinstance(obj, dict):
            return []
        cmds = obj.get("commands")
        if not isinstance(cmds, list):
            return []
        return [c for c in cmds if isinstance(c, dict)]

    def accepted_command_by_name(self, name: str) -> Optional[Dict[str, Any]]:
        for c in self.accepted_commands():
            if str(c.get("name")) == name:
                return c
        return None

    def envelope_required_fields(self) -> List[str]:
        obj = self.raw.get("WcsAcceptedCommands")
        if not isinstance(obj, dict):
            return ["v", "id", "type", "name", "body"]
        env = obj.get("envelope_required")
        if not isinstance(env, dict):
            return ["v", "id", "type", "name", "body"]
        return [str(k) for k in env.keys()]

    def command_body_fields(self) -> List[str]:
        obj = self.raw.get("WcsAcceptedCommands")
        if not isinstance(obj, dict):
            return []
        body = obj.get("body_fields_parsed")
        if not isinstance(body, dict):
            return []
        return [str(k) for k in body.keys()]


def get_by_path(obj: Any, path: str) -> Any:
    if not path:
        return None
    cur = obj
    for part in path.split("."):
        if part == "":
            continue
        if isinstance(cur, dict):
            if part not in cur:
                return None
            cur = cur[part]
            continue
        return None
    return cur


def coerce_struct_fields(payload: Any, allowed_fields: Iterable[str]) -> Tuple[Dict[str, Any], List[str]]:
    allowed = set(allowed_fields)
    out: Dict[str, Any] = {}
    warnings: List[str] = []
    if not isinstance(payload, dict):
        return out, ["payload not an object"]
    for k, v in payload.items():
        if k in allowed:
            out[k] = v
        else:
            warnings.append(f"unknown field '{k}'")
    missing = [k for k in allowed if k not in out]
    if missing:
        warnings.append(f"missing fields: {', '.join(sorted(missing))}")
    return out, warnings

