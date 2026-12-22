"""The battery layer. It needs no Gazebo: python -m pytest sim/test_battery.py -q"""

import json
import socket
import struct
import threading
import time

import pytest

from sim.layers import battery
from sim.layers.battery import IRIS_HOVER, POWER, Battery, motor_watts

HOVER = [IRIS_HOVER] * 4


@pytest.mark.parametrize("drone, mah", [(1, 20000), (2, 20000), (3, 30000)])
def test_charge_that_leaves_the_pack_is_the_current_times_the_time(drone, mah):
    pack = Battery(POWER[drone], mah)
    used = 0.0
    for _ in range(600):
        pack.use(1.0, HOVER, 0.0)
        used += pack.amps / 3.6
    assert pack.charge_pct == pytest.approx(100 - used / mah * 100)
    assert pack.volts * pack.amps == pytest.approx(pack.watts)


@pytest.mark.parametrize("drone", POWER)
def test_bench_lines_come_back_and_more_thrust_needs_more_power(drone):
    bench = POWER[drone].bench
    for thrust, watts in bench:
        assert motor_watts(bench, thrust) == pytest.approx(watts)
    steps = [motor_watts(bench, g) for g in range(0, int(bench[-1][0]), 50)]
    assert steps == sorted(steps)


def test_an_empty_pack_gives_a_lower_voltage_and_stays_empty():
    full, low = Battery(POWER[3], 30000), Battery(POWER[3], 30000, 10)
    full.use(1, HOVER, 0), low.use(1, HOVER, 0)
    assert low.volts < full.volts and low.amps > full.amps
    low.use(1e6, HOVER, 0)
    assert low.empty and low.charge_pct == 0


def udp():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("127.0.0.1", 0))
    s.settimeout(3)
    return s


def test_between_the_pixhawk_and_gazebo():
    """Commands pass unchanged, the sensor data gets a battery, a new charge is told to the Pixhawk, an empty pack stops the motors."""
    gazebo, pixhawk, spare = udp(), udp(), udp()
    gazebo.settimeout(0.3)
    listen = spare.getsockname()[1]
    spare.close()
    charge, told = [100.0, 1], []
    threading.Thread(target=battery.run, daemon=True, args=(
        Battery(POWER[1], 20000), listen, gazebo.getsockname()[1], lambda: tuple(charge), told.append)).start()
    command = struct.pack("<HHI16H", 18458, 400, 1, *[1559] * 4, *[1500] * 12)

    def step(second):
        end = time.monotonic() + 3
        while True:
            pixhawk.sendto(command, ("127.0.0.1", listen))
            try:
                got, layer = gazebo.recvfrom(2048)
                break
            except OSError:  # Windows also reports here that the layer does not listen yet
                assert time.monotonic() < end
        gazebo.sendto(b'{"timestamp":%f,"velocity":[0,0,0]}\n' % second, layer)
        while True:
            try:
                return got, json.loads(pixhawk.recv(2048))
            except ConnectionResetError:
                pass

    got, state = step(1.0)
    assert got == command
    assert 20 < state["battery"]["voltage"] < 25.2 and state["battery"]["current"] > 5
    assert told == []
    charge[0] = 0.0
    for i in range(1, 120):
        got, state = step(1.0 + i / 400)
    assert struct.unpack_from("<4H", got, 8) == (1000,) * 4 and got[16:] == command[16:]
    assert state["battery"]["current"] < 2 and told == [0.0]
    charge[0] = 60.0
    for i in range(120, 240):
        got, state = step(1.0 + i / 400)
    used = state["battery"]["voltage"]
    charge[1] = 2  # another one with the same charge
    for i in range(240, 360):
        got, state = step(1.0 + i / 400)
    assert got == command and told == [0.0, 60.0, 60.0] and state["battery"]["voltage"] >= used


def test_crew_changes_only_used_batteries_before_a_mission():
    from pathlib import Path

    import yaml

    from sim.crew import FAULTS, used, with_new_batteries

    drones = {"1": {"armed": False, "battery": 99}, "2": {"armed": False, "battery": 60}, "3": {"armed": True, "battery": 50}}
    assert used({"stage": "Planned", "drones": drones}) == ["2"]
    assert used({"stage": "Running", "drones": drones}) == used({"stage": "Done", "drones": drones}) == []
    text = Path(FAULTS).read_text(encoding="utf-8")
    before, after = yaml.safe_load(text), yaml.safe_load(with_new_batteries(text, ["2"]))
    assert after["battery"].pop("number") == [a + b for a, b in zip(before["battery"].pop("number"), (0, 1, 0))]
    assert before == after
