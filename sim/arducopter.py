"""The Pixhawk of one drone: ArduCopter 4.6.3, flying an Iris in Gazebo.

    python -m sim.arducopter N
"""

import os
import sys
from pathlib import Path

from gcs.mavlink_link import expected_pixhawk_params
from shared.settings import load_mission_bundle

HOME = "12.9693861,79.1641500,216,0"  # the origin of the Gazebo world, on the pad: VIT Vellore, 12°58'09.79"N 79°09'50.94"E. 216 m above sea level is approximate
# What the simulation needs on top of ArduPilot's own simulator settings in copter.parm
SIMULATOR = {
    "FRAME_CLASS": 1, "FRAME_TYPE": 1, "MOT_PWM_MIN": 1100, "MOT_PWM_MAX": 1900,  # the Iris
    "BATT_MONITOR": 4, "SIM_BATT_VOLTAGE": 25.2,
    "SCHED_LOOP_RATE": 200,  # Gazebo makes 400 steps a second, and ArduCopter wants its sensors 1.8 times faster than its loop
}
LANDING = {"PLND_ENABLED": 1, "PLND_TYPE": 1, "PLND_STRICT": 1, "PLND_RET_MAX": 2}  # DRONES.md, the GCS does not check these
# The X8's flow sensor is connected to the Pixhawk. There is no rangefinder.
X8_SENSORS = {"FLOW_TYPE": 10, "SIM_FLOW_ENABLE": 1, "RNGFND1_TYPE": 0}


def settings(n: int) -> str:
    """The same Pixhawk settings that the GCS checks before a flight. Names of other versions are ignored."""
    mission, drones = load_mission_bundle()
    cfg = drones[str(n)]
    values = {**SIMULATOR, **LANDING, "BATT_CAPACITY": cfg["battery"]["mah"], **(X8_SENSORS if cfg["role"] == "carrier" else {})}
    if cfg["role"] == "carrier":
        # ArduCopter 4.6 uses cm/s. Only change simulated horizontal transit.
        values["WPNAV_SPEED"] = 1200
    for rule in expected_pixhawk_params(cfg, mission, cfg["pi_mavlink_id"]):
        for name, scale in rule["names"]:
            values[name] = 4 if name == "FENCE_TYPE" else rule["expected"] * scale
    return "".join(f"{name} {value:g}\n" for name, value in values.items())


def main() -> None:
    n = int(sys.argv[1])
    folder = Path.home() / f"nidar-sim/drone{n}/pixhawk"
    folder.mkdir(parents=True, exist_ok=True)
    standard = Path(__file__).with_name("copter.parm").read_text()
    (folder / "settings.parm").write_text(f"{standard}\n{settings(n)}")
    os.chdir(folder)
    program = str(Path.home() / "nidar-sim/bin/arducopter")
    os.execv(program, [program, "--model", "JSON", "--instance", str(n - 1), "--home", HOME, "--defaults", "settings.parm"])


if __name__ == "__main__":
    main()
