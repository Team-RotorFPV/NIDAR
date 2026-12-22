"""Simulation only. Keep all virtual Pi processes on the same continuous WSL timeline."""

import os
import time
from pathlib import Path

# WSL periodically steps CLOCK_REALTIME forward by ~3 s. Anchor once per run so
# heartbeat ages, camera timestamps and the GCS all advance with elapsed time.
epoch = Path.home() / "nidar-sim/epoch"
if epoch.exists():
    offset = float(epoch.read_text())
    time.time = lambda: offset + time.monotonic()

# A Pi has 4 cores. YOLO starts a thread for almost every core it sees and ignores OMP_NUM_THREADS. On this laptop three
# drones then fought for the processor: 1 to 3 s for a picture, and the X8 throws away every picture older than 0.5 s.
os.cpu_count = lambda: 4
