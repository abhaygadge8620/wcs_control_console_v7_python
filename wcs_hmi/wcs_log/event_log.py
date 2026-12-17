from __future__ import annotations

import logging
from logging.handlers import RotatingFileHandler
from dataclasses import dataclass
from datetime import datetime
from pathlib import Path
from typing import List, Optional

from PyQt6.QtCore import QObject, pyqtSignal

from wcs_hmi.config import AppConfig


class _ExcludeLoggerFilter(logging.Filter):
    def __init__(self, *blocked_prefixes: str) -> None:
        super().__init__()
        self._blocked_prefixes = tuple(p for p in blocked_prefixes if p)

    def filter(self, record: logging.LogRecord) -> bool:
        name = str(getattr(record, "name", "") or "")
        return not any(name == prefix or name.startswith(prefix + ".") for prefix in self._blocked_prefixes)


@dataclass(frozen=True)
class Event:
    ts: datetime
    level: str
    message: str


class EventLog(QObject):
    event_added = pyqtSignal(object)  # Event

    def __init__(self, cap: int = 100) -> None:
        super().__init__()
        self._cap = cap
        self._events: List[Event] = []

    def events(self) -> List[Event]:
        return list(self._events)

    def add(self, level: str, message: str) -> None:
        ev = Event(ts=datetime.now(), level=level, message=message)
        self._events.append(ev)
        if len(self._events) > self._cap:
            self._events = self._events[-self._cap :]
        try:
            self.event_added.emit(ev)
        except RuntimeError:
            # Background threads may still report while Qt is tearing down.
            pass

    def info(self, msg: str) -> None:
        self.add("INFO", msg)

    def warn(self, msg: str) -> None:
        self.add("WARN", msg)

    def error(self, msg: str) -> None:
        self.add("ERROR", msg)


_EVENT_LOG: Optional[EventLog] = None


def get_event_log() -> EventLog:
    global _EVENT_LOG
    if _EVENT_LOG is None:
        _EVENT_LOG = EventLog()
    return _EVENT_LOG


def configure_logging(cfg: AppConfig) -> None:
    log_dir = Path(cfg.app.log_dir)
    log_dir.mkdir(parents=True, exist_ok=True)

    root = logging.getLogger()
    root.setLevel(logging.INFO)

    for h in list(root.handlers):
        root.removeHandler(h)

    fmt = logging.Formatter("%(asctime)s %(levelname)s %(name)s: %(message)s")

    fh = RotatingFileHandler(log_dir / "wcs_hmi.log", maxBytes=2_000_000, backupCount=5, encoding="utf-8")
    fh.setFormatter(fmt)
    fh.addFilter(_ExcludeLoggerFilter("wcs_hmi.drive_state", "wcs_hmi.joystick"))
    root.addHandler(fh)

    sh = logging.StreamHandler()
    sh.setFormatter(fmt)
    sh.addFilter(_ExcludeLoggerFilter("wcs_hmi.drive_state", "wcs_hmi.joystick"))
    root.addHandler(sh)

