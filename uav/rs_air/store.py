"""Crash-safe local persistence for the agent .

Atomic JSON documents: write temp → fsync → rename → fsync dir. A corrupt or
missing document is reported (``corrupt=True``) so callers fall back to the
safe interpretation.
"""

from __future__ import annotations

import json
import os
from pathlib import Path
from typing import Any


class StateStore:
    def __init__(self, directory: str | Path | None) -> None:
        """``directory=None`` keeps everything in memory (simulation)."""
        self.dir = Path(directory) if directory else None
        self._mem: dict[str, dict[str, Any]] = {}
        self.corrupt: set[str] = set()
        if self.dir:
            self.dir.mkdir(parents=True, exist_ok=True)

    def save(self, name: str, data: dict[str, Any]) -> None:
        if self.dir is None:
            self._mem[name] = json.loads(json.dumps(data))
            return
        path = self.dir / f"{name}.json"
        tmp = path.with_suffix(".tmp")
        with open(tmp, "w", encoding="utf-8") as fh:
            json.dump(data, fh, sort_keys=True)
            fh.flush()
            os.fsync(fh.fileno())
        os.replace(tmp, path)
        fd = os.open(self.dir, os.O_RDONLY)
        try:
            os.fsync(fd)
        finally:
            os.close(fd)

    def load(self, name: str) -> dict[str, Any] | None:
        if self.dir is None:
            d = self._mem.get(name)
            return json.loads(json.dumps(d)) if d is not None else None
        path = self.dir / f"{name}.json"
        if not path.exists():
            return None
        try:
            with open(path, encoding="utf-8") as fh:
                data = json.load(fh)
        except (OSError, ValueError):
            self.corrupt.add(name)
            return None
        if not isinstance(data, dict):
            self.corrupt.add(name)
            return None
        return data
