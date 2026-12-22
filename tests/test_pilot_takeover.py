"""Pilot takeover latches on any armed mode outside SYSTEM_MODES."""

from __future__ import annotations

import time
from pathlib import Path
from types import SimpleNamespace

import pytest
from pymavlink.dialects.v20 import ardupilotmega as mav

from test_drone import _make_pixhawk, _real_setup, ready_app


def _hb(custom_mode: int, *, armed: bool = True) -> SimpleNamespace:
    base_mode = mav.MAV_MODE_FLAG_SAFETY_ARMED if armed else 0
    return SimpleNamespace(get_type=lambda: "HEARTBEAT", base_mode=base_mode, custom_mode=custom_mode)


@pytest.fixture(scope="module")
def setup_bundle():
    return _real_setup()


@pytest.mark.parametrize(
    "custom_mode",
    [
        pytest.param(16, id="POSHOLD"),
        pytest.param(1, id="ACRO"),
        pytest.param(13, id="SPORT"),
        pytest.param(17, id="BRAKE"),
        pytest.param(5, id="LOITER"),
    ],
)
def test_non_system_modes_latch_pilot_and_block_link_loss_commands(
    tmp_path: Path, setup_bundle, custom_mode: int
) -> None:
    app, px, calls = ready_app(tmp_path, setup_bundle)
    app.state = "Searching"
    px.status.update(armed=True, mode="AUTO", height=30.0)

    px._ingest(_hb(custom_mode, armed=True), time.time())
    assert px.pilot_has_control() is True

    calls.clear()
    app.step(100.0, 0.0)  # past link_lost_s (30 s) with no GCS heartbeat
    routine = (mav.MAV_CMD_REQUEST_MESSAGE, mav.MAV_CMD_SET_MESSAGE_INTERVAL)
    flight_calls = [c for c in calls if not (c[0] == "command_long" and c[1][2] in routine)]
    assert not flight_calls


@pytest.mark.parametrize(
    "custom_mode",
    [
        pytest.param(3, id="AUTO"),
        pytest.param(4, id="GUIDED"),
        pytest.param(6, id="RTL"),
        pytest.param(9, id="LAND"),
        pytest.param(21, id="SMART_RTL"),
    ],
)
def test_system_modes_do_not_latch_pilot(custom_mode: int) -> None:
    px, _ = _make_pixhawk("1")
    px._ingest(_hb(custom_mode, armed=True), time.time())
    assert px.pilot_has_control() is False


def test_unknown_mode_latches_until_disarm_and_disarmed_does_not_latch() -> None:
    px, _ = _make_pixhawk("1")
    now = time.time()
    px._ingest(_hb(16, armed=False), now)
    px._ingest(_hb(99, armed=False), now)
    assert px.pilot_has_control() is False

    px._ingest(_hb(99, armed=True), now)
    assert px.pilot_has_control() is True
    # Returning to a system mode while still armed must keep the latch.
    px._ingest(_hb(3, armed=True), now)
    px._ingest(_hb(4, armed=True), now)
    assert px.pilot_has_control() is True

    px._ingest(_hb(16, armed=False), now)
    assert px.pilot_has_control() is False
