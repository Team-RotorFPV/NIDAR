# NIDAR RescueSwarm

The Windows desktop GCS controls two scouts and one X8. The application uses
the same mission code with real boards and with simulated equipment.

## Hardware setup

Use Python 3.12, Node.js and npm. From the repository root in PowerShell run

```powershell
py -3.12 -m venv .venv
.venv\Scripts\python -m pip install -r requirements-gcs.txt
npm ci --prefix desktop
npm --prefix desktop start
```

The desktop launcher starts the Python backend in `gcs/main.py` and serves the
bundled UI from `gcs/screen/dist`. Select the physical LoRa COM port, check the
laptop network settings and choose a local picture verifier. The bundled mode
in development uses the local Ollama installation and qwen3.5:4b model.
Weights and device credentials are external to Git.

By default the hardware settings come from `config/`. Check the configured
addresses, camera calibration, battery estimates and payload limits against
your hardware. The onboard entry point is `python -m drone.main`. Use
`--help` to set each board's Rotor MAVLink endpoint, camera, LoRa port, YOLO
model and ground station address. The X8 needs its physical kit release driver.
See [the drone notes](Documents/DRONES.md) and [software layout](Documents/SOFTWARE.md).

## Kit inventory and retries

Enter the number physically on board in **Setup > Make the plan** before uploading.
The ten-kit mission stock includes the initial load. At the pad enter the number
added to the remaining load, then confirm once everyone is clear. The GCS waits
for the X8 to report the resulting total. Counts are operator declarations.
The software cannot measure spool occupancy or certify payload capacity.

Continue and individual retries keep the original deadline and completed deliveries.
After repeated release failures, inspect the mechanism before explicitly retrying
the X8. A whole-mission continuation leaves the affected node on hold.

## Development

The application suite runs with `.venv\Scripts\python -m pytest`. Install
Chromium once with `.venv\Scripts\python -m playwright install chromium` for
the screen test. To rebuild the UI, run `npm ci --prefix gcs/screen/ui` and
`npm run build --prefix gcs/screen/ui`. Desktop packaging uses
`desktop/build.ps1` and requires PyInstaller in the virtual environment.

## Optional simulation

[Simulation setup and tests](sim/README.md) cover Gazebo, SITL, Rotor, and the
camera, radio and network adapters. All simulator files are under `sim/`.
The Windows desktop app accepts an optional `--profile=path` JSON settings file.
Profile overrides apply for one session and leave saved hardware settings alone.
