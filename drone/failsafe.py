"""Drone-side safety helpers: link-loss check, early battery return, and child-process watchdog."""

from __future__ import annotations

from typing import Any, Callable


def watch_gcs(links: Any, now: float, lost_s: float) -> bool:
    """True only when both LoRa and Wi-Fi have been silent (two-way) for at least `lost_s`."""
    return bool(links.both_lost(now, lost_s))


def early_return(
    battery_pct: float | None,
    low_pct: float,
    pct_per_min: float,
    home_s: float,
    wait_s: float,
    land_s: float,
) -> bool:
    """True when remaining battery only just covers flying home, waiting, and landing above `low_pct`."""
    if battery_pct is None or pct_per_min <= 0:
        return False
    needed = pct_per_min * (home_s + wait_s + land_s) / 60.0
    return battery_pct <= low_pct + needed


def watch_process(proc: Any, spawn: Callable[[], Any]) -> tuple[Any, bool]:
    """Restart a dead child process. Returns (process, restarted)."""
    if proc is not None and proc.is_alive():
        return proc, False
    nxt = spawn()
    nxt.start()
    return nxt, True
