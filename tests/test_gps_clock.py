"""GPS clock tests for lost-link landing slots and SYSTEM_TIME handling."""

from __future__ import annotations

import asyncio
import math
import time
from pathlib import Path
from types import SimpleNamespace
from typing import Any

import pytest
from pymavlink.dialects.v20 import ardupilotmega as mav

from drone import main as drone_main
from drone.main import DroneApp
from drone.pixhawk import Pixhawk
from shared.geo import to_gps
from shared.settings import load_mission_bundle
from test_drone import ORIGIN, FakeConn, FakeLora, _make_pixhawk, _real_setup, command, ready_app


def _sys_time(usec: int | float) -> SimpleNamespace:
    return SimpleNamespace(get_type=lambda: "SYSTEM_TIME", time_unix_usec=usec)


def _ack(
    command_id: int = mav.MAV_CMD_REQUEST_MESSAGE,
    result: int = mav.MAV_RESULT_ACCEPTED,
    target_system: int = 201,
    target_component: int = 1,
) -> SimpleNamespace:
    return SimpleNamespace(
        get_type=lambda: "COMMAND_ACK",
        command=command_id,
        result=result,
        target_system=target_system,
        target_component=target_component,
    )


@pytest.fixture(scope="module")
def setup_bundle() -> dict[str, Any]:
    return _real_setup()


@pytest.mark.parametrize(
    "bad_usec",
    [0, -1, 1_000_000, 1.5e15, 1.6e15, 4.1e15, 1e16, 2**64 - 1, math.inf, math.nan],
)
def test_system_time_ignores_zero_and_absurd_dates(bad_usec: int | float, monkeypatch) -> None:
    now = 1_800_000_000.0
    monkeypatch.setattr(time, "time", lambda: now)
    px = Pixhawk(FakeConn(), drone_sysid=1, pi_sysid=201)
    assert px.status["clock_offset"] is None
    assert px.gps_time() is None

    px._ingest(_sys_time(bad_usec), now)
    assert px.status["clock_offset"] is None
    assert px.gps_time() is None

    # A valid offset must survive a later bad SYSTEM_TIME.
    px._ingest(_sys_time((now + 75.0) * 1e6), now)
    assert px.status["clock_offset"] == pytest.approx(75.0)
    assert px.gps_time() == pytest.approx(now + 75.0)

    px._ingest(_sys_time(bad_usec), now + 1.0)
    assert px.status["clock_offset"] == pytest.approx(75.0)
    assert px.gps_time() == pytest.approx(now + 75.0)


def test_send_heartbeat_requests_system_time_and_handles_ack(monkeypatch) -> None:
    now = 1_800_000_000.0
    monkeypatch.setattr(time, "time", lambda: now)
    px, conn = _make_pixhawk("1")

    px.send_heartbeat()
    reqs = [c[1][4] for c in conn.mav.calls if c[0] == "command_long" and c[1][2] == mav.MAV_CMD_REQUEST_MESSAGE]
    assert reqs == [mav.MAVLINK_MSG_ID_HEARTBEAT, mav.MAVLINK_MSG_ID_SYSTEM_TIME]

    conn.mav.calls.clear()
    now += 0.5
    px.send_heartbeat()
    assert conn.mav.calls == []

    now += 0.6
    px.send_heartbeat()
    reqs = [c[1][4] for c in conn.mav.calls if c[0] == "command_long" and c[1][2] == mav.MAV_CMD_REQUEST_MESSAGE]
    assert reqs == [mav.MAVLINK_MSG_ID_HEARTBEAT, mav.MAVLINK_MSG_ID_SYSTEM_TIME]

    px._ingest(_ack(result=mav.MAV_RESULT_DENIED), now)
    assert px.status["echo_at"] == 0.0
    px._ingest(_ack(target_system=202), now)
    assert px.status["echo_at"] == 0.0
    px._ingest(_ack(), now)
    assert px.status["echo_at"] == now


def test_not_ready_without_gps_clock(tmp_path: Path, setup_bundle: dict[str, Any], monkeypatch) -> None:
    now = 1_800_000_000.0
    monkeypatch.setattr(time, "time", lambda: now)
    mission, configs = load_mission_bundle()
    px, _ = _make_pixhawk("1")
    px.status["clock_offset"] = None
    app = DroneApp("1", configs["1"], mission, tmp_path / "d1", px, lora=FakeLora())
    assert app.save_setup(setup_bundle) is None
    app.health.update(camera=True, vision=True)

    assert app._ready_reason() == "no GPS"
    app.step(1.0, px.gps_time())
    assert app.state == "NotReady"
    command(app, "launch")
    assert any(m["type"] == "refused" and m["reason"] == "no GPS" for m in app.radio.links.waiting().values())

    px._ingest(_sys_time(now * 1e6), now)
    assert app._ready_reason() is None
    app.step(2.0, px.gps_time())
    assert app.state == "Ready"


def test_wrong_pi_clock_lands_only_in_gps_slot(tmp_path: Path, setup_bundle: dict[str, Any], monkeypatch) -> None:
    # 1_800_000_000 % 180 == 0; drone 1 owns [60, 70).
    pi_now = 1_800_000_065.0
    monkeypatch.setattr(time, "time", lambda: pi_now)
    app, px, calls = ready_app(tmp_path, setup_bundle, "1")
    px._ingest(_sys_time((pi_now + 75.0) * 1e6), pi_now)  # true GPS = 1_800_000_140 (drone 2's slot)
    px.status.update(armed=True, mode="GUIDED", height=30.0)
    px.status["lat"], px.status["lon"] = to_gps(*setup_bundle["waiting"]["1"], ORIGIN)
    app.state = "WaitingToLand"

    # Pi clock says drone 1's minute (:05), GPS clock says drone 2's minute (:20) -> keep waiting.
    calls.clear()
    app.step(100.0, px.gps_time())
    assert app.state == "WaitingToLand"
    assert not any(c[0] == "set_mode" for c in calls)

    # Pi clock says drone 2's minute (:50), GPS clock says drone 1's minute (:05) -> return home.
    pi_now = 1_799_999_990.0
    px.status["heartbeat_at"] = pi_now
    app.step(101.0, px.gps_time())
    assert app.state == "Returning"
    assert any(c[0] == "set_mode" for c in calls)

    # Heartbeat age and poses stay on Pi time.time(), unaffected by clock_offset.
    px._ingest(
        SimpleNamespace(get_type=lambda: "GLOBAL_POSITION_INT", lat=int(ORIGIN[0] * 1e7), lon=int(ORIGIN[1] * 1e7),
                        relative_alt=30000, vx=0, vy=0, hdg=0),
        pi_now,
    )
    assert px.hears_pixhawk(pi_now + 1.0) is True
    assert px.hears_pixhawk(pi_now + 3.1) is False
    assert px.position_at(pi_now) is not None
    assert px.position_at(px.gps_time()) is None


def test_none_gps_time_waits_and_never_lands(tmp_path: Path, setup_bundle: dict[str, Any]) -> None:
    app, px, calls = ready_app(tmp_path, setup_bundle, "1")
    px.status["clock_offset"] = None
    px.status.update(armed=True, mode="AUTO", height=30.0)
    app.state = "Searching"

    app.step(100.0, px.gps_time())
    assert app.state == "WaitingToLand"
    px.status["lat"], px.status["lon"] = to_gps(*setup_bundle["waiting"]["1"], ORIGIN)
    calls.clear()

    for offset in (0, 5, 60, 65, 120, 125, 180, 185):
        app.step(101.0 + offset, px.gps_time())
        assert app.state == "WaitingToLand"
    assert not any(c[0] == "set_mode" for c in calls)


def test_run_passes_gps_time_to_step(tmp_path: Path, setup_bundle: dict[str, Any], monkeypatch) -> None:
    now = 1_800_000_000.0
    monkeypatch.setattr(time, "time", lambda: now)
    app, px, _ = ready_app(tmp_path, setup_bundle, "1")
    seen: list[float | None] = []

    async def noop(*args: Any, **kwargs: Any) -> None:
        return None

    async def stop_after_ticks(_delay: float) -> None:
        if len(seen) >= 2:
            raise asyncio.CancelledError

    def record_step(_now_mono: float, now_utc: float | None) -> None:
        seen.append(now_utc)
        px._ingest(_sys_time((now + 75.0) * 1e6), now)

    px.status["clock_offset"] = None
    monkeypatch.setattr(px, "start", lambda: None)
    monkeypatch.setattr(px, "close", lambda: None)
    monkeypatch.setattr(app, "_check_vision", lambda _t: False)
    monkeypatch.setattr(app, "_poll_radio", noop)
    monkeypatch.setattr(app.radio, "run_wifi", noop)
    monkeypatch.setattr(drone_main, "run_wifi_sender", noop)
    monkeypatch.setattr(drone_main.asyncio, "sleep", stop_after_ticks)
    monkeypatch.setattr(app, "step", record_step)

    with pytest.raises(asyncio.CancelledError):
        asyncio.run(app.run("127.0.0.1"))

    assert seen == [None, now + 75.0]
