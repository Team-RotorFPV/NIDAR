"""Reads faults.yaml again whenever it was saved."""

from pathlib import Path
from typing import Any

import yaml


class Faults:
    def __init__(self, file: Path):
        self.file = file
        self._saved_at, self._values = 0.0, {}
        self.get("wifi", "works", 1)  # a broken file has to show up at the start

    def get(self, layer: str, name: str, drone: int) -> Any:
        saved_at = self.file.stat().st_mtime
        if saved_at != self._saved_at:
            self._saved_at = saved_at
            try:
                self._values = yaml.safe_load(self.file.read_text(encoding="utf-8"))
            except yaml.YAMLError as problem:
                if not self._values:
                    raise
                print(f"faults.yaml not used: {problem}", flush=True)
        return self._values[layer][name][drone - 1]
