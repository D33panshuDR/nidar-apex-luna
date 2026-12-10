"""Structured JSON-lines logging for the Python processes (same shape as rs_core's ``core.jsonl``).

Each record is one JSON object: ``ts`` (UNIX seconds), ``level``, ``module``, ``msg`` plus every ``extra=``
field. Correlation ids (``task_id``, ``target_id``, ``report_seq``) are ordinary extra fields, so one
``grep task_id`` across ``core.jsonl``, ``mission.jsonl`` and ``air-<callsign>.jsonl`` follows a delivery.
"""

from __future__ import annotations

import json
import logging
import sys
from pathlib import Path

_STD = set(vars(logging.LogRecord("", 0, "", 0, "", None, None))) | {"message", "asctime", "taskName"}


class JsonFormatter(logging.Formatter):
    def __init__(self, process: str) -> None:
        super().__init__()
        self.process = process

    def format(self, record: logging.LogRecord) -> str:
        d: dict[str, object] = {"ts": round(record.created, 3), "level": record.levelname.lower(),
                                "proc": self.process, "module": record.name, "msg": record.getMessage()}
        for k, v in vars(record).items():
            if k not in _STD and not k.startswith("_"):
                d[k] = v
        if record.exc_info:
            d["exc"] = self.formatException(record.exc_info)
        return json.dumps(d, default=str)


class _ConsoleFormatter(logging.Formatter):
    def format(self, record: logging.LogRecord) -> str:
        extras = " ".join(f"{k}={v}" for k, v in vars(record).items() if k not in _STD and not k.startswith("_"))
        base = f"{self.formatTime(record, '%H:%M:%S')} {record.levelname[0]} {record.name}: {record.getMessage()}"
        return f"{base}  {extras}" if extras else base


def setup_logging(process: str, log_file: Path | None, level: str = "info") -> None:
    """Configure the root logger: JSON lines to ``log_file`` (if given) and a readable line on stderr.

    Call once, from ``main`` only.
    """
    root = logging.getLogger()
    root.handlers.clear()
    root.setLevel(level.upper())
    console = logging.StreamHandler(sys.stderr)
    console.setFormatter(_ConsoleFormatter())
    root.addHandler(console)
    if log_file is not None:
        log_file.parent.mkdir(parents=True, exist_ok=True)
        fh = logging.FileHandler(log_file, encoding="utf-8")
        fh.setFormatter(JsonFormatter(process))
        root.addHandler(fh)
