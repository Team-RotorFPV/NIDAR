"""Vision process watchdog tests: hung detection, slow load, queue replacement, early-return paths."""

from __future__ import annotations

import queue
import subprocess
import sys
import time
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import pytest

from drone.failsafe import VISION_HEALTH_TIMEOUT_S, VISION_START_TIMEOUT_S, watch_process
from test_drone import _real_setup, ready_app


class FakeQueue:
    def __init__(self) -> None:
        self._q: queue.Queue[Any] = queue.Queue()
        self.events: list[str] = []

    def put(self, item: Any) -> None:
        self._q.put(item)

    def get_nowait(self) -> Any:
        return self._q.get_nowait()

    def cancel_join_thread(self) -> None:
        self.events.append("cancel_join_thread")

    def close(self) -> None:
        self.events.append("close")


class FakeProc:
    def __init__(self, target: Any = None, args: tuple[Any, ...] = (), daemon: bool = True) -> None:
        self.target = target
        self.args = args
        self.daemon = daemon
        self.alive = False
        self.started = False
        self.killed = False
        self.join_timeouts: list[float | None] = []

    def start(self) -> None:
        self.started = True
        self.alive = True

    def is_alive(self) -> bool:
        return self.alive

    def kill(self) -> None:
        self.killed = True
        self.alive = False

    def join(self, timeout: float | None = None) -> None:
        self.join_timeouts.append(timeout)


class FakeCtx:
    def __init__(self) -> None:
        self.queues: list[FakeQueue] = []
        self.procs: list[FakeProc] = []

    def Queue(self) -> FakeQueue:
        q = FakeQueue()
        self.queues.append(q)
        return q

    def Process(self, target: Any, args: tuple[Any, ...], daemon: bool = True) -> FakeProc:
        p = FakeProc(target=target, args=args, daemon=daemon)
        self.procs.append(p)
        return p


@pytest.fixture(scope="module")
def setup_bundle() -> dict[str, Any]:
    return _real_setup()


def _attach_fake_ctx(app: Any) -> FakeCtx:
    ctx = FakeCtx()
    app._ctx = ctx
    return ctx


def _health_event() -> dict[str, Any]:
    return {"type": "health", "camera": True, "vision": True, "job": "detect"}


def test_hung_after_health_restarts_once_with_fresh_queues(tmp_path: Path, setup_bundle: dict[str, Any]) -> None:
    app, px, _ = ready_app(tmp_path, setup_bundle, "1")
    px.status.update(armed=True, mode="AUTO", height=30.0)
    app.state = "Searching"
    ctx = _attach_fake_ctx(app)

    assert app._check_vision(0.0) is True
    first_proc = ctx.procs[0]
    old_jobs, old_results = app._vision_jobs, app._vision_results

    old_results.put(_health_event())
    app.step(0.5, 100.5)
    assert app._last_health == 0.5
    assert app.health["camera"] is True and app.health["vision"] is True
    assert old_jobs.get_nowait()["job"] == "detect"

    # Just before timeout: still running
    assert app._check_vision(0.5 + VISION_HEALTH_TIMEOUT_S - 0.1) is False
    assert len(ctx.procs) == 1 and not first_proc.killed

    # A late health event still sitting in the old queue must NOT count for the new process.
    old_results.put(_health_event())

    t_restart = 0.5 + VISION_HEALTH_TIMEOUT_S
    assert app._check_vision(t_restart) is True
    assert len(ctx.procs) == 2
    assert first_proc.killed is True
    assert first_proc.join_timeouts == [0]
    assert old_jobs.events == ["cancel_join_thread", "close"]
    assert old_results.events == ["cancel_join_thread", "close"]
    assert app._vision_jobs is not old_jobs
    assert app._vision_results is not old_results
    assert app._last_health is None
    assert app.health["camera"] is False and app.health["vision"] is False

    # Same tick step drains the new empty queue and resends the active job immediately.
    app.step(t_restart, 100.0 + t_restart)
    assert app._last_health is None
    assert app.health["camera"] is False and app.health["vision"] is False
    assert app._vision_jobs.get_nowait()["job"] == "detect"

    # New process gets the full start timeout before another restart (restarted only once).
    assert app._check_vision(t_restart + 15.0) is False
    assert len(ctx.procs) == 2


def test_slow_load_60s_not_restarted(tmp_path: Path, setup_bundle: dict[str, Any]) -> None:
    proc = FakeProc()
    proc.start()
    spawned: list[FakeProc] = []

    def spawn() -> FakeProc:
        p = FakeProc()
        spawned.append(p)
        return p

    same, restarted = watch_process(proc, spawn, now=60.0, started_at=0.0, last_health=None)
    assert same is proc and restarted is False
    assert not proc.killed and spawned == []

    app, _, _ = ready_app(tmp_path, setup_bundle, "1")
    ctx = _attach_fake_ctx(app)
    assert app._check_vision(0.0) is True
    assert app._check_vision(60.0) is False
    assert len(ctx.procs) == 1 and not ctx.procs[0].killed


def test_never_healthy_90s_restarted(tmp_path: Path, setup_bundle: dict[str, Any]) -> None:
    app, _, _ = ready_app(tmp_path, setup_bundle, "1")
    ctx = _attach_fake_ctx(app)

    assert app._check_vision(10.0) is True
    first_proc = ctx.procs[0]
    old_jobs, old_results = app._vision_jobs, app._vision_results

    assert app._check_vision(10.0 + VISION_START_TIMEOUT_S - 0.1) is False
    assert len(ctx.procs) == 1

    assert app._check_vision(10.0 + VISION_START_TIMEOUT_S) is True
    assert len(ctx.procs) == 2
    assert first_proc.killed is True
    assert first_proc.join_timeouts == [0]
    assert old_jobs.events == ["cancel_join_thread", "close"]
    assert old_results.events == ["cancel_join_thread", "close"]
    assert app.health["camera"] is False and app.health["vision"] is False


def test_healthy_under_pilot_control_not_restarted(tmp_path: Path, setup_bundle: dict[str, Any]) -> None:
    app, px, _ = ready_app(tmp_path, setup_bundle, "1")
    px.status.update(armed=True, mode="LOITER")
    px._ingest(
        SimpleNamespace(get_type=lambda: "HEARTBEAT", base_mode=128, custom_mode=5), time.time()
    )
    assert px.pilot_has_control() is True
    ctx = _attach_fake_ctx(app)

    assert app._check_vision(0.0) is True
    for i in range(1, 41):
        t = i * 0.5
        app._vision_results.put(_health_event())
        assert app._check_vision(t) is False
        app.step(t, 100.0 + t)

    assert len(ctx.procs) == 1 and not ctx.procs[0].killed
    assert app._last_health == 20.0
    assert app.health["camera"] is True and app.health["vision"] is True


def test_healthy_under_silent_pixhawk_not_restarted(tmp_path: Path, setup_bundle: dict[str, Any]) -> None:
    app, px, _ = ready_app(tmp_path, setup_bundle, "1")
    px.status.update(heartbeat_at=0.0)
    ctx = _attach_fake_ctx(app)

    assert app._check_vision(0.0) is True
    for i in range(1, 41):
        t = i * 0.5
        app._vision_results.put(_health_event())
        assert app._check_vision(t) is False
        app.step(t, 100.0 + t)

    assert len(ctx.procs) == 1 and not ctx.procs[0].killed
    assert app._last_health == 20.0
    assert app.health["camera"] is True and app.health["vision"] is True


def test_dead_process_restarted_without_kill(tmp_path: Path, setup_bundle: dict[str, Any]) -> None:
    app, _, _ = ready_app(tmp_path, setup_bundle, "1")
    ctx = _attach_fake_ctx(app)

    assert app._check_vision(0.0) is True
    first_proc = ctx.procs[0]
    old_jobs, old_results = app._vision_jobs, app._vision_results
    first_proc.alive = False

    assert app._check_vision(1.0) is True
    assert len(ctx.procs) == 2
    assert first_proc.killed is False
    assert old_jobs.events == ["cancel_join_thread", "close"]
    assert old_results.events == ["cancel_join_thread", "close"]


def _sleep_forever(_q: Any) -> None:
    time.sleep(60)


def test_drop_real_mp_queues_exits_promptly_after_kill() -> None:
    repo_root = Path(__file__).resolve().parent.parent
    tests_dir = Path(__file__).resolve().parent
    script = (
        f"import multiprocessing, sys, time\n"
        f"from types import SimpleNamespace\n"
        f"sys.path.insert(0, {str(tests_dir)!r})\n"
        f"from drone.failsafe import watch_process\n"
        f"from drone.main import DroneApp\n"
        f"from test_vision_watchdog import _sleep_forever\n"
        f"if __name__ == '__main__':\n"
        f"    ctx = multiprocessing.get_context('spawn')\n"
        f"    jobs = ctx.Queue()\n"
        f"    results = ctx.Queue()\n"
        f"    p = ctx.Process(target=_sleep_forever, args=(jobs,), daemon=True)\n"
        f"    p.start()\n"
        f"    jobs.put(b'x' * 200_000)\n"
        f"    time.sleep(0.05)\n"
        f"    nxt, restarted = watch_process(\n"
        f"        p, lambda: ctx.Process(target=time.sleep, args=(60,), daemon=True),\n"
        f"        now=20.0, started_at=0.0, last_health=0.0,\n"
        f"    )\n"
        f"    assert restarted is True\n"
        f"    holder = SimpleNamespace(_vision_jobs=jobs, _vision_results=results)\n"
        f"    DroneApp._drop_vision_queues(holder)\n"
        f"    assert holder._vision_jobs is None and holder._vision_results is None\n"
        f"    assert jobs._joincancelled is True and jobs._closed is True\n"
        f"    assert results._joincancelled is True and results._closed is True\n"
        f"    nxt.kill()\n"
        f"    nxt.join(timeout=2)\n"
    )
    t0 = time.monotonic()
    res = subprocess.run(
        [sys.executable, "-c", script], cwd=str(repo_root), capture_output=True, text=True, timeout=10
    )
    assert res.returncode == 0, res.stderr
    assert time.monotonic() - t0 < 5.0
