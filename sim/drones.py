"""Puts three flying Iris drones into the world, as stand-ins until our own models are ready.

    python -m sim.drones         writes sim/world/flight.sdf from world.sdf
    python -m sim.drones hard    the same from hard.sdf, with wind on the drones and noise in the cameras

The Iris comes from the installed ardupilot_gazebo. It is a 1.5 kg quadcopter, so it flies and uses power differently
from our drones. The X8 is flown as an Iris too, because there is no open X8 model.
"""

import copy
import math
import os
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

from shared.settings import load_drones

WORLD = Path(__file__).parent / "world"
IRIS = Path(os.environ.get("ARDUPILOT_GAZEBO", Path.home() / "addc-sim/ardupilot_gazebo")) / "models/iris_with_ardupilot/model.sdf"
ON_THE_PAD = {1: (-1.2, -0.9), 2: (1.2, -0.9), 3: (0.0, 1.0)}
CAMERA_HZ = 8  # 15 makes the simulation run slower than real time


def camera(n: int, cfg: dict) -> ET.Element:
    """Looks straight down, the top of the image points ahead, with the view of the real camera."""
    c = cfg["camera"]
    fov = 2 * math.atan(c["width"] / 2 / c["focal_px"])
    return ET.fromstring(f"""<sensor name="camera" type="camera"><pose degrees="true">0 0 0 0 90 0</pose>
      <topic>/drone{n}/camera</topic><always_on>1</always_on><update_rate>{CAMERA_HZ}</update_rate>
      <camera><horizontal_fov>{fov:.5f}</horizontal_fov><image><anti_aliasing>1</anti_aliasing>
      <width>{c["width"] // 2}</width><height>{c["height"] // 2}</height>
      <format>R8G8B8</format></image><clip><near>0.05</near><far>70</far></clip></camera></sensor>""")


def drone(iris: ET.Element, n: int, cfg: dict, hard: bool) -> ET.Element:
    model = copy.deepcopy(iris)
    model.set("name", f"drone{n}")
    for link in model.findall("link"):  # coloured balls that show the forces on the blades
        for ball in link.findall("visual"):
            link.remove(ball)
    x, y = ON_THE_PAD[n]
    model.insert(0, ET.fromstring(f"<pose>{x} {y} 0.21 0 0 1.5708</pose>"))  # facing north, into the field
    below = ET.fromstring("""<link name="below"><pose>0 0 -0.08 0 0 0</pose><inertial><mass>0.01</mass><inertia>
      <ixx>1e-5</ixx><iyy>1e-5</iyy><izz>1e-5</izz></inertia></inertial></link>""")
    below.append(camera(n, cfg))
    if hard:
        below.insert(0, ET.fromstring("<enable_wind>true</enable_wind>"))
        below.find("sensor/camera").append(ET.fromstring("<noise><type>gaussian</type><mean>0</mean><stddev>0.02</stddev></noise>"))
    model.append(below)
    model.append(ET.fromstring("""<joint name="below_joint" type="fixed"><parent>iris_with_standoffs::base_link</parent>
      <child>below</child></joint>"""))
    plugin = model.find("plugin[@name='ArduPilotPlugin']")
    plugin.find("fdm_port_in").text = str(9102 + 10 * (n - 1))  # the battery layer is in between
    return model


def main() -> None:
    hard = sys.argv[1:] == ["hard"]
    tree = ET.parse(WORLD / ("hard.sdf" if hard else "world.sdf"))
    world, iris = tree.getroot().find("world"), ET.parse(IRIS).getroot().find("model")
    world.find("physics/max_step_size").text = "0.0025"  # 400 steps a second, the least ArduCopter takes. More is slower than real time
    # Avoid extra shadow passes on the software renderer.
    world.find("scene/shadows").text = "false"
    for light in world.iter("light"):
        if light.find("cast_shadows") is not None:
            light.find("cast_shadows").text = "false"
    world.insert(1, ET.fromstring('<plugin filename="gz-sim-imu-system" name="gz::sim::systems::Imu"/>'))
    for n, cfg in load_drones().items():
        world.append(drone(iris, int(n), cfg, hard))
    tree.write(WORLD / "flight.sdf", encoding="utf-8", xml_declaration=True)
    print("Wrote", WORLD / "flight.sdf")


if __name__ == "__main__":
    main()
