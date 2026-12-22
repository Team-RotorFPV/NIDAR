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


VISION_START_TIMEOUT_S = 90.0
VISION_HEALTH_TIMEOUT_S = 10.0


def watch_process(
    proc: Any,
    spawn: Callable[[], Any],
    *,
    now: float | None = None,
    started_at: float | None = None,
    last_health: float | None = None,
) -> tuple[Any, bool]:
    """Restart a dead or hung child process. Returns (process, restarted)."""
    if proc is not None and proc.is_alive():
        hung = now is not None and (
            (last_health is not None and now - last_health >= VISION_HEALTH_TIMEOUT_S)
            or (last_health is None and started_at is not None and now - started_at >= VISION_START_TIMEOUT_S)
        )
        if not hung:
            return proc, False
        proc.kill()
        proc.join(timeout=0)
    nxt = spawn()
    nxt.start()
    return nxt, True
