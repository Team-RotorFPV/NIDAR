"""Writes everything to one log file per run, one JSON object per line."""

from __future__ import annotations

import json
from pathlib import Path
from typing import Any


class Logger:
    def __init__(self, folder: str | Path, name: str = "log.jsonl"):
        self.path = Path(folder) / name
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._file = self.path.open("a", encoding="utf-8")

    def write(self, now: float, kind: str, data: Any) -> None:
        self._file.write(json.dumps({"time": now, "kind": kind, "data": data}, default=str) + "\n")
        self._file.flush()

    def close(self) -> None:
        self._file.close()
