"""The battery and the power use of our own motors, between Gazebo and the Pixhawk of one drone.

Gazebo flies every drone as a small Iris. This layer reads the motor commands of the Pixhawk, works out what our real motors
would need for the same share of their weight, and adds voltage and current to the sensor data. The Pixhawk then counts the
battery down by itself. Motor tables, weights and losses are from the three propulsion reports in Documents/report.
"""

import math
import re
import select
import socket
import struct
import threading
import time
from dataclasses import dataclass
from typing import Any, Callable

IRIS_HOVER = 0.574  # motor command of the Iris in a hover, 0 to 1. Measured in Gazebo
MOVING_MPS = 1.0
MISSION_FACTOR = 0.85  # the reports: climbs, turns and wind shorten the hover time to this
MIN_VOLTS = 12.0  # of an empty pack, so the numbers stay finite

# Open circuit volts of one Li-ion cell at each percentage, a typical curve. Not measured on our packs
CELL_VOLTS = ((0, 2.90), (5, 3.20), (10, 3.33), (20, 3.48), (30, 3.56), (40, 3.63), (50, 3.71), (60, 3.80), (70, 3.89),
              (80, 3.98), (90, 4.07), (100, 4.20))
CELLS = 6

VELOCITY = re.compile(rb'"velocity"\s*:\s*\[([^\]]+)\]')
TIMESTAMP = re.compile(rb'"timestamp"\s*:\s*([0-9.eE+-]+)')


@dataclass(frozen=True)
class Power:
    weight_g: float
    motors: int
    loss: float  # part of the bench thrust that is left on the airframe
    avionics_w: float
    pack_ohm: float  # assumed: 12 milliohm for each 5 Ah cell. The X8 then has the 19.8 V of its report in a hover at 20 %
    bench: tuple[tuple[float, float], ...]  # thrust of one motor in grams, its power in watts, at about 24 V


POWER = {
    # JRC 2812 900KV, HQ 9x5x3. Bench data of the Hobbywing 2812 900KV, because JRC publishes none
    1: Power(3300, 4, 0.95, 25, 0.018, ((705, 126), (1073, 220), (1483, 346), (1937, 508), (2435, 712), (2941, 955), (3355, 1191))),
    # iFlight XING 2806.5 1300KV, HQ 7x4x3
    2: Power(3300, 4, 0.95, 25, 0.018, ((872, 201.7), (1147, 332.2), (1438, 457.9), (1797, 642.4), (2078, 825.6), (2319, 991.4))),
    # T-Motor MN501-S KV360, P18x6.1, four pairs with 5 kits aboard. 0.80 is the loss of the lower propellers
    3: Power(11000, 8, 0.80, 30, 0.012, ((917, 94), (1450, 170), (1708, 223), (2003, 270), (2671, 395), (3276, 537), (3959, 716), (4644, 923))),
}


def between(x: float, table: tuple[tuple[float, float], ...]) -> float:
    for (x0, y0), (x1, y1) in zip(table, table[1:]):
        if x <= x1:
            return y0 + (y1 - y0) * (x - x0) / (x1 - x0)
    return table[-1][1]


def motor_watts(bench: tuple[tuple[float, float], ...], thrust_g: float) -> float:
    """From the bench table. Below its first line power falls with thrust to the power 1.5, above the last one it stays."""
    if thrust_g <= 0:
        return 0.0
    if thrust_g < bench[0][0]:
        return bench[0][1] * (thrust_g / bench[0][0]) ** 1.5
    return math.exp(between(math.log(thrust_g), tuple((math.log(t), math.log(w)) for t, w in bench)))


class Battery:
    def __init__(self, power: Power, mah: float, charge_pct: float = 100.0):
        self.power, self.mah, self.charge_pct = power, mah, charge_pct
        self.volts, self.amps, self.watts = 0.0, 0.0, 0.0
        self.use(0.0, [0.0] * 4, 0.0)

    def use(self, seconds: float, commands: list[float], speed_mps: float) -> None:
        """`commands` are the four motors of the Iris, 0 to 1. Its thrust grows with the square of them."""
        p = self.power
        hover_g = p.weight_g / p.motors / p.loss
        watts = p.avionics_w + sum(
            motor_watts(p.bench, hover_g * (c / IRIS_HOVER) ** 2) for c in commands) * p.motors / len(commands)
        if speed_mps > MOVING_MPS:
            watts /= MISSION_FACTOR
        rest = CELLS * between(max(0.0, self.charge_pct), CELL_VOLTS)
        # volts = rest - amps * ohm and watts = volts * amps
        self.volts = max(MIN_VOLTS, (rest + math.sqrt(max(0.0, rest ** 2 - 4 * p.pack_ohm * watts))) / 2)
        self.amps, self.watts = watts / self.volts, watts
        self.charge_pct = max(0.0, self.charge_pct - self.amps * seconds / 3.6 / self.mah * 100)

    @property
    def empty(self) -> bool:
        return self.charge_pct <= 0


def tell_pixhawk(port: int, charge_pct: float) -> None:
    """The Pixhawk only counts what was used, so somebody has to tell it about another battery, as in Mission Planner."""
    from pymavlink import mavutil

    end = time.monotonic() + 60
    while time.monotonic() < end:
        link = None
        try:
            link = mavutil.mavlink_connection(f"tcp:127.0.0.1:{port}", source_system=254, retries=1, autoreconnect=False)
            beat = link.wait_heartbeat(timeout=5)
            if beat:
                link.mav.command_long_send(link.target_system, link.target_component, mavutil.mavlink.MAV_CMD_BATTERY_RESET, 0,
                                           1, charge_pct, 0, 0, 0, 0, 0)
                ack = link.recv_match(type="COMMAND_ACK", blocking=True, timeout=3)
                if ack and ack.command == mavutil.mavlink.MAV_CMD_BATTERY_RESET and ack.result == 0:
                    print(f"The Pixhawk knows about the battery with {charge_pct:g} %", flush=True)
                    return
        except OSError:
            pass  # ArduCopter is not there yet
        finally:
            if link:
                link.close()
        time.sleep(1)
    print("The Pixhawk did not take the new charge", flush=True)


def with_battery(state: bytes, battery: Battery) -> bytes:
    """Gazebo's JSON line with the two values that ArduCopter reads."""
    at = state.rfind(b"}")
    return state[:at] + b',"battery":{"voltage":%.3f,"current":%.3f}' % (battery.volts, battery.amps) + state[at:]


def run(battery: Battery, listen: int, gazebo: int, charge: Callable[[], tuple[float, int]], tell: Callable[[float], Any]) -> None:
    """ArduCopter sends motor commands to `listen`, Gazebo waits for them on `gazebo` and answers with the sensor data.

    `charge` returns the charge of the battery and its number. Another charge or a higher number is another battery."""
    near, far = (socket.socket(socket.AF_INET, socket.SOCK_DGRAM) for _ in range(2))
    near.bind(("127.0.0.1", listen))
    far.connect(("127.0.0.1", gazebo))
    pixhawk, commands, last, steps, printed = None, [0.0] * 4, None, 0, -60.0
    told = 100.0  # what a Pixhawk assumes when it starts
    wanted, number = charge()
    battery.charge_pct = wanted
    while True:
        if steps % 100 == 0:
            now, count = charge()
            if now != wanted or count > number:
                battery.charge_pct = wanted = now
                told = None
            number = count
        if wanted != told:
            told = wanted
            threading.Thread(target=tell, args=(wanted,), daemon=True).start()
        for ready in select.select([near, far], [], [], 1.0)[0]:
            try:
                data, sender = ready.recvfrom(65536)
            except OSError:
                continue  # Gazebo is not there yet
            if ready is near:
                pixhawk = sender
                pwm = struct.unpack_from("<4H", data, 8)  # magic, frame rate, frame count, then the servos
                commands = [min(1.0, max(0.0, (x - 1100) / 800)) for x in pwm]
                if battery.empty:  # the motors stop
                    data = data[:8] + struct.pack("<4H", *[1000] * 4) + data[16:]
                    commands = [0.0] * 4
                try:
                    far.send(data)
                except OSError:
                    pass
            elif pixhawk:
                steps += 1
                stamp, velocity = TIMESTAMP.search(data), VELOCITY.search(data)
                second = float(stamp[1]) if stamp else 0.0
                speed = math.hypot(*map(float, velocity[1].split(b","))) if velocity else 0.0
                battery.use(second - last if last is not None and 0 < second - last < 1 else 0.0, commands, speed)
                last = second
                near.sendto(with_battery(data, battery), pixhawk)
                if not 0 <= second - printed < 10:
                    printed = second
                    print(f"{second:.0f} s  {battery.charge_pct:.1f} %  {battery.volts:.2f} V  {battery.amps:.1f} A  "
                          f"{battery.watts:.0f} W", flush=True)
