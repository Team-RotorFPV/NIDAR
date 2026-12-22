"""Tests for 20 Hz pose message interval requests and pose buffer coverage."""

from __future__ import annotations

import time
from types import SimpleNamespace

import pytest
from pymavlink.dialects.v20 import ardupilotmega as mav

from drone.pixhawk import POSE_INTERVAL_US, POSE_WINDOW_S, Pixhawk
from shared.geo import to_gps
from test_drone import ORIGIN, FakeConn, _make_pixhawk


def _ack(command_id: int, result: int = mav.MAV_RESULT_ACCEPTED, target_system: int = 201, target_component: int = 1) -> SimpleNamespace:
    return SimpleNamespace(
        get_type=lambda: "COMMAND_ACK",
        command=command_id,
        result=result,
        target_system=target_system,
        target_component=target_component,
    )


def _gpi(lat: float, lon: float, alt_m: float = 30.0) -> SimpleNamespace:
    return SimpleNamespace(
        get_type=lambda: "GLOBAL_POSITION_INT",
        lat=round(lat * 1e7),
        lon=round(lon * 1e7),
        relative_alt=round(alt_m * 1000),
        vx=600,
        vy=0,
        hdg=9000,
    )


def _att(roll: float = 0.0, pitch: float = 0.0) -> SimpleNamespace:
    return SimpleNamespace(get_type=lambda: "ATTITUDE", roll=roll, pitch=pitch)


def test_send_heartbeat_requests_pose_interval_every_second(monkeypatch) -> None:
    now = 1_800_000_000.0
    monkeypatch.setattr(time, "time", lambda: now)
    px, conn = _make_pixhawk("1")

    assert POSE_INTERVAL_US == 50000
    expected_msgs = [mav.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, mav.MAVLINK_MSG_ID_ATTITUDE]

    px.send_heartbeat()
    interval_calls = [
        c[1] for c in conn.mav.calls if c[0] == "command_long" and c[1][2] == mav.MAV_CMD_SET_MESSAGE_INTERVAL
    ]
    assert interval_calls == [
        (1, 1, mav.MAV_CMD_SET_MESSAGE_INTERVAL, 0, msg_id, POSE_INTERVAL_US, 0, 0, 0, 0, 0)
        for msg_id in expected_msgs
    ]

    conn.mav.calls.clear()
    now += 0.5
    px.send_heartbeat()
    assert conn.mav.calls == []

    now += 0.6
    px.send_heartbeat()
    interval_calls = [
        c[1] for c in conn.mav.calls if c[0] == "command_long" and c[1][2] == mav.MAV_CMD_SET_MESSAGE_INTERVAL
    ]
    assert [c[4] for c in interval_calls] == expected_msgs
    assert all(c[5] == POSE_INTERVAL_US for c in interval_calls)


def test_set_message_interval_ack_does_not_update_echo_at() -> None:
    now = 1_800_000_000.0
    px, _ = _make_pixhawk("1")
    assert px.status["echo_at"] == 0.0

    px._ingest(_ack(mav.MAV_CMD_SET_MESSAGE_INTERVAL), now)
    assert px.status["echo_at"] == 0.0

    px._ingest(_ack(mav.MAV_CMD_REQUEST_MESSAGE), now)
    assert px.status["echo_at"] == now

    px._ingest(_ack(mav.MAV_CMD_SET_MESSAGE_INTERVAL), now + 1.0)
    assert px.status["echo_at"] == now


def test_pose_deque_covers_window_at_20hz() -> None:
    px = Pixhawk(FakeConn(), drone_sysid=1, pi_sysid=201, origin=ORIGIN)
    dt = POSE_INTERVAL_US / 1e6
    t0 = 1_000.0
    steps = int((POSE_WINDOW_S + 0.5) / dt) + 1
    for i in range(steps):
        t = t0 + i * dt
        px._ingest(_gpi(ORIGIN[0], ORIGIN[1]), t)
        px._ingest(_att(), t + dt / 2)

    latest = px._poses[-1]["time"]
    oldest = px._poses[0]["time"]
    assert px._poses.maxlen is not None and px._poses.maxlen >= int(POSE_WINDOW_S * 40)
    assert latest - oldest >= POSE_WINDOW_S - dt
    near_start = px.position_at(latest - POSE_WINDOW_S + dt)
    assert near_start is not None
    assert abs(near_start["time"] - (latest - POSE_WINDOW_S + dt)) <= dt


@pytest.mark.parametrize(("rate_hz", "expected_worst_m"), [(2, 1.5), (20, 0.15)])
def test_position_at_nearest_pose_error_at_6mps(rate_hz: int, expected_worst_m: float) -> None:
    speed = 6.0
    px = Pixhawk(FakeConn(), drone_sysid=1, pi_sysid=201, origin=ORIGIN)
    dt = 1.0 / rate_hz
    t0 = 1_000.0
    for i in range(int(4.0 * rate_hz) + 1):
        t = t0 + i * dt
        lat, lon = to_gps(speed * (t - t0), 0.0, ORIGIN)
        px._ingest(_gpi(lat, lon), t)

    worst = 0.0
    for k in range(2001):
        ts = t0 + 1.0 + 2.0 * k / 2000
        pose = px.position_at(ts)
        assert pose is not None
        worst = max(worst, abs(pose["x"] - speed * (ts - t0)))

    assert worst == pytest.approx(expected_worst_m, abs=0.01)
