"""Simulation only. Keep all virtual Pi processes on the same continuous WSL timeline."""

import time
from pathlib import Path

# WSL periodically steps CLOCK_REALTIME forward by ~3 s. Anchor once per run so
# heartbeat ages, camera timestamps and the GCS all advance with elapsed time.
epoch = Path.home() / "nidar-sim/epoch"
if epoch.exists():
    offset = float(epoch.read_text())
    time.time = lambda: offset + time.monotonic()
