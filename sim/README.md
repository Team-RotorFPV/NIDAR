# Simulation

The desktop GCS, onboard Python programs and Rotor use their normal hardware interfaces. Everything that belongs only to the
simulation is in this folder. [simulation_dataflow.html](simulation_dataflow.html) shows how it fits together.

It runs in WSL (Ubuntu 24.04 with Gazebo Harmonic). Once:

    python3 -m venv --system-site-packages ~/nidar-sim/env
    ~/nidar-sim/env/bin/pip install --index-url https://download.pytorch.org/whl/cpu torch torchvision
    ~/nidar-sim/env/bin/pip install -r sim/requirements.txt
    mkdir -p ~/nidar-sim/models
    curl -fL "https://huggingface.co/alejp1998/AerialPerson-YOLO26/resolve/main/sweep/yolo26n/best.pt" \
        -o ~/nidar-sim/models/yolo26n-aerialperson.pt

The models are AerialPerson-YOLO26 (AGPL-3.0): YOLO26 trained only on people seen from drones (SARD, HERIDAL, LADD,
NOMAD). The virtual boards run `yolo26n-aerialperson.pt`. Choose the picture verifier in the desktop app.

Install Ubuntu Gazebo Harmonic and the ardupilot_gazebo models and plugin under
`~/addc-sim/ardupilot_gazebo/{models,build}`. Put Linux executables for ArduCopter SITL and Rotor in
`~/nidar-sim/bin/{arducopter,rotor}`. The WSL home directory stores dependencies, models and runtime state only.
The source tree is the same Windows checkout used to start the desktop app.

## Start and stop

From the NIDAR root in PowerShell, set up the [Windows desktop app](../README.md) first.
Close any previous GCS instance before starting. The launcher opens the normal desktop app with
[desktop.json](desktop.json) for this session. It uses a separate LAN configuration and a serial-over-TCP
adapter on localhost port 19100. The WSL Wi-Fi layer forwards drone traffic to the Windows host.
The operator starts the backend from the desktop window, selects `sim/field_vit.kml` and starts the mission.
Stopping the simulation leaves the desktop GCS and Mission Planner open.

    sim\start.ps1        # add -NoPlanner without Mission Planner, -NoWindow without the Gazebo window
    sim\stop.ps1

| Window | Tabs |
|---|---|
| Laptop | Wi-Fi and LoRa adapters in WSL, desktop GCS in Windows |
| 9-inch, 7-inch, X8 (each a Raspberry Pi with its Pixhawk) | Rotor with the drone program inside, ArduCopter, TELEM2, webcam, Wi-Fi and LoRa layers |
| Gazebo | The world with three Iris drones, from `sim/drones.py` |

Closing one drone's window is like that drone losing power.

Each Rotor has its own page. A browser keeps one sign-in per address, whatever the port, and Rotor accepts only
`localhost` and `127.0.0.1`. So open them like this, or each sign-in signs you out of the other pages:

| Rotor | Page |
|---|---|
| Drone 1 | http://localhost:8731 |
| Drone 2 | http://127.0.0.1:8732 |
| Drone 3 | http://localhost:8733 in a private window |

Stand-ins until our own models exist: the three drones are Iris quadcopters from ardupilot_gazebo, so they fly and use
power differently from ours. ArduCopter runs its loop at 200 Hz in the simulation (`sim/arducopter.py`), because Gazebo
makes 400 steps a second to stay in real time. `copter.parm` is ArduPilot's own simulator settings file (GPL 3).

## Sensors and timing

ArduCopter SITL supplies the X8's optical flow internally. GPS remains the primary horizontal velocity source.
There is no rangefinder. The Pi uses MAVLink GLOBAL_POSITION_INT.relative_alt, so the 3.5 m drop target is
relative to home. This assumes flat ground at the launch elevation.

The WSL launcher records one time origin per run. With sim/stub on PYTHONPATH, the virtual Pi processes
use that origin plus elapsed monotonic time so WSL wall-clock corrections do not expire healthy links.

Gazebo uses CPU rendering to avoid growing D3D12 memory use. The three cameras render at 640 x 360 and
8 Hz. The webcam layer scales each frame to the configured 1280 x 720 before JPEG encoding. This preserves
the field of view and pixel coordinates, with less detail than native 720p. Use -NoWindow to save GUI work.

## Translation layers

| Layer | Acts as | File |
|---|---|---|
| TELEM2 | The cable between the Pixhawk and the Pi. It is a network link, because Rotor refuses virtual serial ports | `layers/relay.py` |
| Webcam | The USB webcam, with the images of a Gazebo camera | `layers/webcam.py` |
| Wi-Fi | The Wi-Fi of every Pi and of the laptop | `layers/relay.py` |
| LoRa | The four Heltec boards and the air between them, with real air times, collisions and lost packets | `layers/lora.py` |
| Kit drop | The stepper motor of the spool. It prints that the spool turned, and no kit falls in Gazebo | `stub/nidar_release.py` |

The addresses that each program needs are at the top of `layers/__main__.py`.

**Failures:** change `faults.yaml` while the simulation runs to cut, slow down or disturb a link of one drone.

The simulator supplies a clock adapter and a kit motor in `sim/stub/`. Detection uses the installed Ultralytics package.
For boards on the LAN, `lan_bridge.py` forwards traffic to WSL. Use `--wsl-ip` with the current WSL address.
Run the bridge only on the intended network. A separate local desktop profile can be passed with
`npm --prefix desktop start -- --profile=../sim/desktop.local.json`.

**Tests of the layers:** `~/nidar-sim/env/bin/python -m pytest sim -q`
