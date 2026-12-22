"""The Pixhawk of one drone: ArduCopter 4.6.3, flying an Iris in Gazebo.

    python -m sim.arducopter N         add "hard" for a GPS that is wrong by 1 to 2 m
"""

import os
import sys
from pathlib import Path

from gcs.mavlink_link import expected_pixhawk_params
from shared.geo import to_gps
from shared.settings import load_mission_bundle

HOME = "12.9693861,79.1641500,216,0"  # the origin of the Gazebo world, on the pad: VIT Vellore, 12°58'09.79"N 79°09'50.94"E. 216 m above sea level is approximate
# What the simulation needs on top of ArduPilot's own simulator settings in copter.parm
SIMULATOR = {
    "FRAME_CLASS": 1, "FRAME_TYPE": 1, "MOT_PWM_MIN": 1100, "MOT_PWM_MAX": 1900,  # the Iris
    "BATT_MONITOR": 4, "SIM_BATT_VOLTAGE": 25.2,
    "SCHED_LOOP_RATE": 200,  # Gazebo makes 400 steps a second, and ArduCopter wants its sensors 1.8 times faster than its loop
}
# The X8's flow sensor is connected to the Pixhawk. There is no rangefinder.
# Every receiver is wrong in another direction, so the X8 looks for a person beside the position that a scout gave. Metres east, north
GPS_WRONG_M = {1: (1.2, -0.8), 2: (-1.0, 1.1), 3: (0.6, 1.3)}
X8_SENSORS = {"FLOW_TYPE": 10, "SIM_FLOW_ENABLE": 1, "RNGFND1_TYPE": 0}


def settings(n: int, hard: bool = False) -> str:
    """The same Pixhawk settings that the GCS checks before a flight. Names of other versions are ignored."""
    mission, drones = load_mission_bundle()
    cfg = drones[str(n)]
    values = {**SIMULATOR, "BATT_CAPACITY": cfg["battery"]["mah"], **(X8_SENSORS if cfg["role"] == "carrier" else {})}
    if hard:
        lat, lon = map(float, HOME.split(",")[:2])
        wrong = to_gps(*GPS_WRONG_M[n], [lat, lon])
        values |= {"SIM_GPS_GLITCH_X": wrong[0] - lat, "SIM_GPS_GLITCH_Y": wrong[1] - lon, "SIM_GPS_NOISE": 0.5}
    for rule in expected_pixhawk_params(cfg, mission, cfg["pi_mavlink_id"]):
        for name, scale in rule["names"]:
            values[name] = 4 if name == "FENCE_TYPE" else rule["expected"] * scale
    return "".join(f"{name} {value:.8g}\n" for name, value in values.items())


def main() -> None:
    n = int(sys.argv[1])
    folder = Path.home() / f"nidar-sim/drone{n}/pixhawk"
    folder.mkdir(parents=True, exist_ok=True)
    standard = Path(__file__).with_name("copter.parm").read_text()
    (folder / "settings.parm").write_text(f"{standard}\n{settings(n, 'hard' in sys.argv)}")
    os.chdir(folder)
    program = str(Path.home() / "nidar-sim/bin/arducopter")
    os.execv(program, [program, "--model", "JSON", "--instance", str(n - 1), "--home", HOME, "--defaults", "settings.parm"])


if __name__ == "__main__":
    main()
