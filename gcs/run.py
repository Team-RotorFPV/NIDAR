"""Starts the GCS, and starts it again after a crash with the same folder, so the mission goes on.

    python -m gcs.run --lan --lora COM5 --model models/person.pt
    python -m gcs.run --folder logs/2026-12-20_14-00-00     continue an earlier run, for example after a reboot
"""

from __future__ import annotations

import subprocess
import sys
import time
from pathlib import Path

from gcs.main import new_folder

RESTART_S = 1.0


def run(argv: list[str]) -> int:
    folder = None
    for i, arg in enumerate(argv):
        if arg == "--folder" and i + 1 < len(argv):
            folder = Path(argv[i + 1])
        elif arg.startswith("--folder="):
            folder = Path(arg.partition("=")[2])
    if folder is None:
        folder = new_folder()
        argv = [*argv, "--folder", str(folder)]

    while True:
        child = subprocess.Popen([sys.executable, "-m", "gcs.main", *argv])
        try:
            code = child.wait()
        except KeyboardInterrupt:  # Ctrl+C reaches the child too, which then closes by itself
            return child.wait()
        # 0: stopped on purpose, 2: wrong options. Without a saved state it never ran
        if code in (0, 2) or not (folder / "state.json").exists():
            return code
        print(f"The GCS stopped with code {code}, starting again", flush=True)
        time.sleep(RESTART_S)


if __name__ == "__main__":
    sys.exit(run(sys.argv[1:]))
