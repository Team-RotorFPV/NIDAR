"""When the GCS believes that a Pixhawk restarted. Then it throws away the checked plan, and the drone cannot launch."""

from __future__ import annotations

from gcs.main import PixhawkWorker


def restarts(messages: list[tuple[float, float]]) -> list[bool]:
    """Messages are (laptop time, seconds since the Pixhawk started)."""
    worker = object.__new__(PixhawkWorker)
    worker._booted_at = None
    return [worker._restarted(heard_at - uptime) for heard_at, uptime in messages]


def test_slow_drift_is_no_restart():
    assert not any(restarts([(1000 + s, 50 + 0.9 * s) for s in range(600)]))  # 60 s apart in the end


def test_real_restart_is_seen_once():
    assert restarts([(1000, 300), (1001, 301), (1015, 4), (1016, 5)]) == [False, False, True, False]
