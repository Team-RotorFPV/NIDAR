"""Checks for the X8's battery reserve for the lost-link wait."""

from __future__ import annotations

from pathlib import Path


from drone.failsafe import early_return
from gcs.dispatcher import Dispatcher
from gcs.kml_loader import boundary_to_metres, load_kml
from gcs.mission_state import PAD, X8, MissionState
from gcs.pad import SLOT_START_S, Pad
from gcs.planner import make_plan
from gcs.strip_manager import StripManager
from gcs.survivors import Survivors
from shared.settings import load_mission_bundle

ORIGIN = [-35.363261, 149.165230]


def _big_state(tmp_path: Path):
    settings, drones = load_mission_bundle()
    gps = load_kml(Path(__file__).parent / "data" / "reference.kml")
    plan = make_plan(boundary_to_metres(gps, ORIGIN), ORIGIN, settings, drones)
    plan["fence"] = [[-10000.0, -10000.0], [10000.0, -10000.0], [10000.0, 10000.0], [-10000.0, 10000.0]]
    state = MissionState(tmp_path)
    state.update({"plan": plan, "started_at": 0.0})
    state.set_drone(X8, battery=100.0, armed=False, x=0.0, y=0.0)
    return state, Dispatcher(state, StripManager(state), Survivors(state))


def test_the_longest_lost_link_wait_ends_above_critical():
    settings, drones = load_mission_bundle()
    worst_wait_s = 3 * settings["landing_slot_s"] - SLOT_START_S
    assert worst_wait_s == 170
    extra = drones[X8]["battery_pct_per_min"] * (worst_wait_s - settings["x8_wait_allowance_s"]) / 60
    assert settings["battery_low_pct"] - extra > settings["battery_critical_pct"]


def test_dispatcher_reserves_the_wait_on_single_survivor_trip(tmp_path: Path):
    state, dispatcher = _big_state(tmp_path)
    settings = state.settings
    # 2623.64 m is the reach with 170 s of waiting. Every second less is 4 m further out and back at 8 m/s.
    reach = 2623.64 + 4 * (170 - settings["x8_wait_allowance_s"])
    assert dispatcher._fits(PAD, [{"id": "1-01", "x": 0.0, "y": reach - 2}], 0.0, kits=5)
    assert not dispatcher._fits(PAD, [{"id": "1-01", "x": 0.0, "y": reach + 2}], 0.0, kits=5)


def test_drone_early_return_reserves_the_same_wait():
    settings, drones = load_mission_bundle()
    ppm = drones[X8]["battery_pct_per_min"]
    wait_s = settings["x8_wait_allowance_s"]
    low_pct = settings["battery_low_pct"]
    threshold = low_pct + ppm * (wait_s + 30) / 60.0

    assert early_return(threshold - 0.1, low_pct, ppm, home_s=0.0, wait_s=wait_s, land_s=30.0)
    assert not early_return(threshold + 0.1, low_pct, ppm, home_s=0.0, wait_s=wait_s, land_s=30.0)


def test_x8_still_lands_first_and_holds_pad_when_close(tmp_path: Path):
    state, dispatcher = _big_state(tmp_path)
    pad = Pad(state, dispatcher.strips, dispatcher)
    for d, batt in (("1", 30), ("2", 25), ("3", 80)):
        wp = state.waiting_point(d)
        state.set_drone(
            d, state="WaitingToLand", armed=True, battery=batt,
            x=wp[0], y=wp[1], heard_at=10.0, list=[],
        )
    assert pad.next_to_land(10.0) == X8
    state.set_drone(X8, x=0.0, y=100.0)  # 100 m / 8 m/s + 3 s = 15.5 s < landing_max_s (50 s)
    assert pad._x8_is_close(10.0)
