# RescueSwarm software design

Version of 20 December 2026 (updated to match the code in this checkout). Points still open are at the end. The GCS, drone program, shared modules, desktop launcher and simulator are written; hardware, flight and post-change simulator testing remain to be done. What the mission must do is in [APPROACH.md](../APPROACH.md). Drone numbers and Pixhawk settings are in [DRONES.md](DRONES.md). State machines, control flow and data flow are in [DIAGRAMS.md](DIAGRAMS.md), or open `diagrams.html` to see them drawn.

The design has four parts:

1. Shared files and connections
2. GCS (laptop)
3. Drone (computer on each drone)
4. LoRa

After them, "How the parts work together" describes each behaviour from start to finish.

# Overview

## Programs

| Program | Runs on | Language | We write it? |
|---|---|---|---|
| GCS | Laptop | Python, with a browser screen in HTML and JavaScript | Yes |
| Drone program | Computer on each drone | Python | Yes |
| LoRa bridge | Each ESP32 LoRa board | C++ (Arduino) | Yes, small |
| mavlink-router | Computer on each drone (run by Rotor) | Ready-made | No, only settings |
| ArduPilot | Pixhawk | Ready-made | No, only settings |
| Mission Planner | Laptop | Ready-made | No |

All three drones run the same drone program. A settings file on each drone says whether it is a scout or the X8.

## File structure

```text
NIDAR/
├── APPROACH.md              the agreed mission steps
├── README.md                laptop and desktop setup
├── requirements-gcs.txt     pinned laptop packages
├── requirements-drone.txt   pinned Pi packages (copied from laptop, to confirm on Pi)
├── Documents/
│   ├── SOFTWARE.md          this design
│   ├── DIAGRAMS.md          state machines and flows
│   ├── diagrams.html        rendered diagrams
│   ├── DRONES.md            drone specifications and Pixhawk settings
│   ├── GCS_CODE.md          GCS and shared function reference
│   ├── GCS_REVIEW.md        GCS implementation review
│   └── REVIEW.md            historical design review
├── shared/                  one copy on the laptop and one on every drone
│   ├── messages.py
│   ├── geo.py
│   ├── camera_math.py
│   ├── links.py             sends our messages over both links
│   ├── lora_link.py
│   ├── settings.py
│   └── logger.py            writes everything to a log file
├── desktop/                 Electron launcher, backend supervision and packaging
├── gcs/                     laptop
│   ├── main.py
│   ├── kml_loader.py
│   ├── planner.py
│   ├── mavlink_link.py
│   ├── mission_control.py
│   ├── strip_manager.py
│   ├── image_receiver.py
│   ├── geotag.py
│   ├── survivors.py
│   ├── qwen_model.py        optional local Ollama picture model
│   ├── dispatcher.py
│   ├── pad.py               who may use the pad: launches, landings, loading
│   ├── mission_state.py
│   ├── radio_schedule.py
│   ├── mission_planner_bridge.py
│   └── screen/
│       ├── server.py
│       ├── ui/              React and Vite source (bundles Leaflet)
│       └── dist/            built UI served by server.py
├── drone/                   Pi on each drone
│   ├── main.py              starts by itself at power-on
│   ├── pixhawk.py
│   ├── camera.py
│   ├── vision.py            runs the camera, detector and landing comparison
│   ├── detector.py
│   ├── wifi_sender.py
│   ├── radio.py
│   ├── failsafe.py
│   ├── scout.py             scouts only
│   ├── carrier.py           X8 only
│   ├── kit_release.py       X8 release driver interface
│   └── landing.py
├── lora/lora_bridge/lora_bridge.ino
├── config/
│   ├── mission.yaml         heights, speeds, margins, limits
│   ├── drone_9inch.yaml
│   ├── drone_7inch.yaml
│   ├── drone_x8.yaml
│   └── map.yaml
├── sim/
│   ├── start.ps1            generates config_lan/, starts Gazebo, SITL, Rotor and GCS
│   ├── config_lan/          generated from config/ with wifi_ip: null (gitignored)
│   └── layers/              Wi-Fi, LoRa, TELEM2 and camera adapters
├── tests/
└── logs/                    one folder per run: log, state, pictures, report
```

## What goes where

| Folder | Laptop | Each drone |
|---|---|---|
| `shared/` | Full copy | Full copy |
| `gcs/` | Yes | No |
| `drone/` | No | Yes |
| `config/` | Yes | Yes |
| `requirements-gcs.txt` | Yes | No |
| `requirements-drone.txt` | No | Yes |
| `lora/` | Loaded onto the ESP32 boards | |

Models are kept outside Git. "Shared" means both sides use the same files, not that the files sit in one place. Each computer has its own copy and works without the other. The copies must be the same version, so at connection the GCS compares version numbers and the ready check fails if they differ.

## Who owns what

| Information | Owner |
|---|---|
| Area, strips, survivors, kits, landing order | GCS |
| Flying, fence, low battery | Pixhawk |
| Its own current orders, unsent reports, places already served, takeoff pictures | Drone program, saved to disk |

Only the owner changes a thing. Everyone else asks. This avoids two programs disagreeing.

## Libraries

Python 3.12 on the laptop. Python 3.12 or newer on the Pi.

| Library | Version | Laptop | Pi | Used for |
|---|---|---|---|---|
| pymavlink | 2.4.50 | Yes | Yes | Talking to the Pixhawk |
| shapely | 2.2.0 | Yes | | Geofence, sectors, strips |
| pyserial | 3.5 | Yes | Yes | LoRa board over USB |
| PyYAML | 6.0.5 | Yes | Yes | Settings files |
| numpy | 2.2.6 | Yes | Yes | Maths |
| OpenCV (`opencv-python`) | 4.12.0.88 | Yes | Yes | Camera, pictures, landing comparison |
| FastAPI and uvicorn | 0.168.3 / 0.58.0 | Yes | | GCS screen |
| websockets | 17.4 | Yes | Yes | Video and pictures over Wi-Fi |
| Ultralytics | 8.4.250 | Yes | Yes | Detection model on the Pi (`drone/detector.py`) and laptop YOLO verifier |
| ncnn | 1.0.20261020 | | Yes | Ultralytics runs the exported detection model with it, 5 to 7 times faster than the `.pt` file |
| pytest (plus httpx, playwright) | 9.2.0 | Yes | | Automatic tests |
| Leaflet | 1.9.4 | Yes | | Map in the browser (bundled from `gcs/screen/ui/package.json`) |

The drones run `yolo26s-aerialperson` as two ncnn exports, because an export has one fixed input size: 640 x 384 for the scouts and 256 x 160 for the X8. Both sizes fit a 16:9 camera only. On a computer with `ultralytics`, `ncnn` and `pnnx`:

    YOLO("yolo26s-aerialperson.pt").export(format="ncnn", imgsz=(384, 640))   # scouts, folder yolo26s-aerialperson-640_ncnn_model
    YOLO("yolo26s-aerialperson.pt").export(format="ncnn", imgsz=(160, 256))   # X8, folder yolo26s-aerialperson-256_ncnn_model

The export writes `yolo26s-aerialperson_ncnn_model` both times, so rename the first. The name must end in `_ncnn_model`. One picture takes 105 to 130 ms on a Pi 5 and 110 to 135 ms on the UNO Q. Those times use all four cores.

`OMP_NUM_THREADS` in the Rotor manifest sets how many cores the vision process may use. ncnn ignores that setting by itself, so `drone/vision.py` pins the process to that many cores. Keep it at 2 on a Pi 5: four busy cores can brown out a 3 A supply.

Laptop pins are in `requirements-gcs.txt`. The pins in `requirements-drone.txt` are copied from the laptop's versions (Windows `.venv`, Python 3.12.10) and still have to be confirmed on the Pi (ARM64 Linux), then kept identical on all three drones. Reading the KML needs no extra library.

# Part 1: Shared files and connections

## Shared files

Function-level details are in [GCS_CODE.md](GCS_CODE.md).

- `messages.py`: packs and unpacks compact binary messages with checksums for LoRa and Wi-Fi.
- `geo.py`: converts GPS to/from metres from the pad origin, measures distance, and checks that whole paths stay inside the fence.
- `links.py`: sends numbered messages over both links, deduplicates, repeats until confirmed, and tracks two-way link loss.
- `lora_link.py`: USB serial link to the LoRa board with COBS framing.
- `camera_math.py`: maps image pixels to ground metres (right, ahead) using height and tilt, for GCS geotags and X8 centring.
- `settings.py`: loads YAML mission and drone configuration files.
- `logger.py`: writes events and commands to a JSONL log file.

## Connections

| Device | Address |
|---|---|
| Access point | 192.168.10.1 |
| Laptop | 192.168.10.2 |
| 9-inch scout, MAVLink ID 1 | 192.168.10.11 |
| 7-inch scout, MAVLink ID 2 | 192.168.10.12 |
| X8, MAVLink ID 3 | 192.168.10.13 |

| From | To | Carries | How |
|---|---|---|---|
| Pixhawk | mavlink-router on the Pi | MAVLink | TELEM2 cable, 921600 baud |
| mavlink-router | Mission Planner | Full MAVLink copy, one way. The router drops anything it sends back | Wi-Fi, UDP port 14550 |
| mavlink-router | GCS | Full MAVLink, both ways | Wi-Fi, UDP ports 14561, 14562, 14563 |
| mavlink-router | Drone program | Full MAVLink, both ways | Inside the Pi, UDP port 14540 |
| Drone Wi-Fi sender | GCS | Video and pictures | Wi-Fi, WebSocket on port 8000 |
| GCS | Drone program | Short messages, both ways | USB, LoRa, USB |
| GCS | Drone program | The same short messages, both ways | Wi-Fi, WebSocket on port 8000, separate from the video connection |
| GCS | Browser screen | Live updates and buttons | http://localhost:8000 |

# Part 2: GCS

## How it runs

One program with several jobs running side by side:

| Job | How often |
|---|---|
| Read MAVLink from the three drones | All the time |
| LoRa schedule | All the time, 2 to 3 rounds a second |
| Mission logic: strips, survivors, X8, landing | At every change, and at least 5 times a second |
| Receive video and pictures | All the time |
| Serve the screen | All the time |
| Check pictures with the bigger model | Separate process, so it never slows the rest |

Every change goes through `mission_state.py`, which saves it to disk before anything acts on it.

Nothing in this loop may wait. "Wait for confirmation" means: queue the message, carry on, and act when the answer arrives.

Mission stages: Setup, Planned, Uploaded, Ready, Running, Finishing, Emergency, Done, and Recovering after a restart. Tracking drones, controlling the pad and saving results run in all of them.

The Pi asks the Pixhawk every second for `GLOBAL_POSITION_INT` and `ATTITUDE` at 20 Hz (`drone/pixhawk.py`, `POSE_INTERVAL_US = 50000`), so pictures are placed with a fresh position and the GCS's 2 Hz request cannot slow them down. Over Wi-Fi these messages also reach the GCS; they never go over LoRa.

## Files and modules

Function-level details for every GCS module are in [GCS_CODE.md](GCS_CODE.md).

- `desktop/main.js`: Electron launcher that starts `gcs/main.py` and restarts it after a crash.
- `main.py`: connects links, Pixhawks, screen, and picture model; runs the mission loop and recovers state after restart.
- `kml_loader.py`: reads and checks the KML boundary (closed, about 10 ha, contains the pad).
- `planner.py`: shrinks the boundary into the geofence, cuts equal sectors through the pad, builds 19 m lawnmower strips and Auto missions, and packages setup data with a checksum.
- `mavlink_link.py`: opens MAVLink 2 links, reads status, clears/uploads/reads back fence and mission, and checks Pixhawk parameters (including `PLND_*` on every drone and `WPNAV_SPEED` on the X8).
- `mission_state.py`: holds drones, strips, and survivors, saving atomically to disk before anything acts on a change.
- `mission_control.py`: runs ready checks (Start unlocks when at least one scout is ready), launches, late launch, retries, recovery, deadlines (26:00), and emergency commands.
- `radio_schedule.py`: polls each drone in turn over LoRa (aborts first).
- `strip_manager.py`: tracks strip states, sends numbered strip lists, confirms handovers only via the scout's reported plan number, frees strips of lost/landed scouts, and checks battery before assigning help.
- `image_receiver.py`: receives detection and proof pictures and streams live video over WebSocket.
- `geotag.py`: computes ground positions and centre-weighted sighting weights for scout reports.
- `survivors.py`: validates and merges reports (within 5 m, never two people from the same frame), tracks certainty and kit state, and runs the laptop picture model.
- `qwen_model.py`: local Ollama vision-language model option for checking reported spots. It says person only if three crops, 16 pixels apart, all show one.
- `dispatcher.py`: plans the X8's shortest fenced route, manages reload/hover decisions, checks battery and time, and sends Doubtful survivors last.
- `pad.py`: allows one user at a time (launching, landing with X8 first then lowest battery, loading), raises the alarm if a drone returns during loading, and reserves lost drones' landing minutes.
- `mission_planner_bridge.py`: forwards LoRa status to Mission Planner when Wi-Fi drops.
- `screen/server.py`: FastAPI server serving the built UI (`gcs/screen/dist/`), media streams, and actions.

## Starting and using it

| Program | How it starts | How we interact |
|---|---|---|
| GCS | `npm --prefix desktop start` on the laptop | Desktop GCS |
| Drone program | By itself when the drone is powered on | None. Everything comes from the GCS |
| LoRa boards | By themselves when powered | None |
| mavlink-router | By itself when the drone is powered on | None |
| Mission Planner | Opened by hand | Watching only |

If the drone program crashes, the Pi restarts it. If the GCS crashes, the desktop launcher restarts it, and it restores the mission from disk.

## Screen

**Not decided.** The team rejected the first mock-up. The look and the content of the screen will be designed later. The list below is only a starting point.

Setup page, followed from top to bottom:

1. Load KML: boundary appears on the map. Pad position is filled in from the drones' GPS.
2. Make plan: geofence, two sectors and numbered strips appear, with the estimated scan time.
3. Upload: sends to all drones and shows a tick when each one is verified.
4. Ready check: a list of green and red items for each drone, with the reason for each red one.
5. Start: unlocks when at least one scout is ready.

Settings, locked after Start: heights, speed, strip overlap, geofence margin, hover limit, battery reserve.

Flight page:

- Map: boundary, geofence, sectors, strips coloured by status, drones, survivors, and always the X8 route: the way it flies now or would fly next, and thinner everyone who waits for a later trip.
- Live video from all three drones, always visible.
- One card per drone: state, battery, height, mode, LoRa, Wi-Fi, current strip or target, kits left, last error.
- Survivor list: number, picture, status, position.
- Mission clock, area searched, survivors found, kits delivered.
- Message list: what happened and when.

Buttons during flight:

| Button | When it shows | What it does |
|---|---|---|
| Pause, Resume | Always, for one drone or all | It flies to its waiting point and hovers, then goes on with its work. The X8 finishes a delivery first. A paused drone lands when its battery is needed for the landing |
| Bring home | Always, for one drone | It lands and keeps out of the mission until Resume |
| Restart | Always, for one landed drone | A scout flies the strips it has left, or its whole sector again if none is. The X8 goes to everyone without a kit |
| Continue mission | Always, works after the end | The strips and people that are left. The mission clock keeps running |
| Restart mission | Always, works after the end, or when only a lost drone is missing and you see it on the ground | The same plan from the start with a new clock. The old report stays as `report-N.json` |
| Return all | Always | Every drone comes back and lands in turn |
| Land all now | Always, hold for 2 s | Every drone lands where it is. For emergencies only |
| Launch | Only on a drone that has been fixed | Late launch with countdown |
| Loaded, launch | Only after "Safe to load" | Sets kits to 5 and launches with countdown |

The screen says "Safe to approach" only when the drone itself reported that it is disarmed. If a drone has to come back while someone is loading, it shows "LEAVE THE PAD" in red with a sound.

A button that is not possible now stays on the screen and says why.

There is no button to move a drone, add a survivor, change a strip or drop a kit. Those would count as manual input.

Report page after landing: every survivor with position, picture, proof picture and delivery time, the mission time, and an export file.

# Part 3: Drone

## How it runs

Three processes, so slow image or Wi-Fi work can never delay a command:

| Process | What it does |
|---|---|
| Control (`main.py`) | Messages on both links, Pixhawk, failsafes, and the scout or X8 logic |
| Vision (`vision.py`) | Owns the camera. Runs the detector or the landing comparison, whichever control asks for |
| Sender (`wifi_sender.py`) | Video and pictures. Drops old video frames when Wi-Fi is slow |

Control tells vision which job to do: idle, save takeoff pictures, detect, centre, or landing. Vision sends results back. Control repeats the job every second, so a restarted vision process always gets the right one.

The drone states are in DIAGRAMS.md, 2.3 for scouts and 2.4 for the X8. The current state is part of every status message.

## Files and modules

- `main.py`: starts the scout or X8 role, infers initial state from the Pixhawk, runs the control loop, handles interrupts, and repeats the active vision job every second.
- `pixhawk.py`: connects through `mavlink-router`, keeps a 5 s history of poses (requesting `GLOBAL_POSITION_INT` and `ATTITUDE` at 20 Hz every second), reads GPS time from `SYSTEM_TIME`, latches pilot control on any armed mode outside Auto, Guided, RTL, Land and Smart RTL until disarm, and sends flight and landing commands.
- `camera.py`: reads the newest frame with its capture time and reopens the camera after 2 s of failed reads.
- `vision.py`: separate process owning the camera, checking that frame dimensions match config (wrong size sets camera health false), running takeoff/detect/centre/landing jobs, and reporting health.
- `detector.py`: runs YOLO via Ultralytics and tracks people across frames so each is reported after 2 sightings.
- `wifi_sender.py`: streams live video (dropping stale frames) and uploads saved pictures from a disk outbox.
- `radio.py`: handles GCS messages on both links and sends status on LoRa polls or periodically on Wi-Fi.
- `scout.py`: tracks strip lists, skips frames tilted past 15°, counts only frames taken over the strip (between its ends and within half the strip spacing), marks a strip covered at 80% of its 10% length slices, and persists the survivor counter.
- `carrier.py`: tracks the X8 target list, kits, and served spots (2 m guard), computes centring offsets, and saves each delivery before turning the spool.
- `kit_release.py`: wraps the separately installed `nidar_release.release_one()` stepper driver (no drop sensor feedback).
- `landing.py`: saves takeoff pictures from 1 m to 15 m each time height grows by 1.4 times, drops frames that fail to match the one below, estimates shift with ORB/RANSAC, and checks the drone's lost-link landing minute by GPS time.
- `failsafe.py`: checks two-way link loss and early battery return, and restarts a dead or hung vision process (10 s without a health message, or 90 s without the first one).

Low battery, geofence and loss of the Pi are handled by the Pixhawk itself, so they work even if our program crashes.

# Part 4: LoRa

## The bridge

| File | What it does |
|---|---|
| `lora_bridge.ino` | Passes bytes between USB and the radio. The same code runs on all four boards. |

The bridge makes no decisions. The GCS decides whose turn it is.

## How talking works

1. On LoRa, the GCS calls one drone at a time. A drone never speaks on LoRa unless it is called. Wi-Fi has no turns.
2. The call can carry one command. The answer carries the drone's status and can carry one report.
3. Every command and report has a number. It is repeated on the next turn until the other side confirms that number.
4. The same number arriving twice is done only once. This is also what makes sending over both links safe.
5. An abort goes to the front of the queue.

## Messages

Every message starts with six bytes for network, drone, type, session and a two-byte number. A two-byte checksum follows the payload. The table below contains early estimates. Use shared/messages.py for wire sizes. The session goes up by one at every program start and is saved, so old numbers never clash with new ones. Every call and status also says which number was last received, and whether the other side is heard.

| Message | From → to | Contains | Bytes | Time on air |
|---|---|---|---|---|
| Call | GCS → drone | Last number received, link state | 7 | 36 ms |
| Order: launch, go to waiting point, land, hold, return all, land all, send full state | GCS → drone | Which order | 7 | 36 ms |
| Kits loaded | GCS → X8 | Number of kits | 7 | 36 ms |
| Strip list | GCS → scout | Plan number, up to 12 strip numbers | 19 | 51 ms |
| Targets | GCS → X8 | List number, next 3 survivors with ID and position | 22 | 57 ms |
| Status | Drone → GCS | Position, height, battery, mode, state, strip or target, plan or list number, kits left, last error, health | 20 | 57 ms |
| Person found | Scout → GCS | ID, time, confidence, drone position, height, heading, tilt, place in image | 23 | 62 ms |
| Strip result | Scout → GCS | Strip, done or not covered, percent seen | 8 | 36 ms |
| Delivery result | X8 → GCS | Survivor ID, result, final position, kits left | 12 | 41 ms |
| Extra person | X8 → GCS | Number and position of someone who was not on the list | 10 | 41 ms |
| Full state | Drone → GCS | Plan number, strips done, places served, drop in progress, kits | 22 | 57 ms |
| Refused | Drone → GCS | Number and reason | 7 | 36 ms |

- Delivery results: delivered, already delivered, nobody found, out of time, release failed, centring failed, target lost.
- "Health" is one bit each for camera, GPS, Wi-Fi, LoRa, vision and Pixhawk-hears-Pi (alongside flags for armed, pilot in control, Pixhawk heard, heard LoRa and heard Wi-Fi).
- Launch progress, "waiting to land" and "landed" are drone states, so the status already carries them.
- Setup data (origin, strip table, settings) is large and goes over Wi-Fi only, on the ground. Each drone answers with its check code.

Times are calculated at spreading factor 7 and 125 kHz, not measured. A round of all three drones takes about 0.35 s when quiet and about 0.6 s when every message carries something. A report that needs three tries still arrives in about 2 s over LoRa, or at once over Wi-Fi.

Positions are sent as metres from the pad origin in steps of 0.1 m, which needs only 4 bytes. The origin is one point the GCS sets during setup and sends to every drone. It is not the drone's own home position.

If an order is refused, the GCS shows the reason, drops that order and plans again. It does not repeat it.

## When a link is lost

- Only LoRa lost: the mission continues over Wi-Fi. The screen shows a warning.
- Only Wi-Fi lost: the mission continues over LoRa, without video. Pictures are sent later.
- Both lost for about 3 s: the GCS marks the drone as "link weak".
- Both lost for 30 s: the drone goes to its waiting point and lands in its own minute (DIAGRAMS.md 6). It finishes its delivery first if it is over a person.
- A link counts as working only if messages get through both ways. Each message says whether the other side was heard, so a drone that can hear but not be heard also notices.
- The GCS then puts a lost scout's strips back to waiting.

# How the parts work together

## Launch

Ready check, all must be true for a drone before it can launch. Start unlocks when at least one scout is ready:

- GPS lock good, GPS time received from the Pixhawk's `SYSTEM_TIME` message (otherwise the drone says `"no GPS"`), and home position set
- Battery full
- Geofence loaded and verified, and for scouts the mission too
- Pixhawk settings verified: `PLND_ENABLED` 1, `PLND_TYPE` 1, `PLND_STRICT` 1, `PLND_RET_MAX` 2 on every drone, and on the X8 `WPNAV_SPEED` = `speed_mps` × 100 (alias `WP_SPD` in m/s; the upload writes it from the plan)
- Setup data and program version the same as on the GCS
- LoRa answering and Wi-Fi video arriving
- The Pixhawk hears the Pi's heartbeat
- Camera and detector running (wrong picture sizes are rejected and make the camera `"not working"`)
- No Pixhawk pre-arm errors
- X8 has 5 kits

Sequence:

1. The operator presses Start. `start_mission()` starts the 30-minute clock and saves the state.
2. `launch(9-inch)` takes the pad and sends the command.
3. On the drone, control tells vision to save takeoff pictures, then calls `start_saved_mission()`.
4. The Pixhawk arms, climbs straight up to 30 m and flies to strip 1 by itself.
5. The GCS waits for `has_left_pad(9-inch)`, about 18 s, then calls `launch(7-inch)`.
6. Detection starts once the scout reaches its search height.
7. The X8 stays disarmed. The dispatcher calls `launch(X8)` at the first confirmed survivor.

If a drone does not launch:

- The drone tries to arm twice, then reports that it is disarmed, with the Pixhawk's reason. The GCS locks it and launches the other scout.
- If the drone goes silent, nobody assumes it is disarmed. The pad stays blocked for 60 s. By then it has either flown away or disarmed itself.
- If it arms but is not clear of the pad after 40 s, it is told to land.
- The strips of a scout that is not flying belong to nobody, so the other scout gets them one at a time when its own are done.

Late launch, after the drone is fixed, with one button per drone on the GCS screen:

1. `late_launch(drone)` runs the ready check again for that drone only.
2. The GCS sends it the list of strips still left. The strips themselves are already stored on the drone.
3. It waits until the pad is free.
4. It gives a warning countdown of about 10 s so people can step away, then launches.

A scout that landed because of low battery is not launched again. ArduPilot refuses to arm after a battery failsafe until it is restarted, and the battery is empty anyway.

Climb speed is about 2.5 m/s, slow enough to save clear takeoff pictures. 30 m takes about 12 s.

Propellers stay off for every launch test on the table, because Start arms the drone by itself.

## Search

Normal flying:

1. The Pixhawk flies the strips by itself, in Auto.
2. The Pi sees which waypoint was reached, so it knows which strip is being flown.
3. At the end of each strip, `strip_was_covered()` checks whether at least 80% of the strip's 10% length slices saw a valid frame. A frame counts only when taken over the strip: between its ends and within half the strip spacing to the side.
4. The Pi sends the strip result. A strip that was not covered is flown once more by either scout. After a second failure it is marked `NotCovered`; only the operator can reopen it.

All strips are 19 m apart, so either scout can fly any strip at its own height with at least 20% overlap. They end 5 m inside the boundary. The camera sees at least 6.8 m ahead, so the edge is covered.

**Changing strips in the air.** Every scout has all strips of both sectors stored from the start. The GCS only sends a list of strip numbers with a plan number. At the end of a strip, the Pi tells the Pixhawk to jump to the next strip on the list. So nothing is uploaded in the air, the drone never leaves Auto, and a half-finished upload cannot happen.

Helping the other scout:

1. When a scout starts its last strip, or earlier if the other scout is on a long one, the GCS calls `help_other_scout()`.
2. It picks the farthest strip. Free strips come first. Otherwise it takes one from the other scout, if that scout has at least two left. `enough_battery()` must agree.
3. The GCS sends the other scout a new list without that strip.
4. When that scout's status shows the new plan number, the strip is free. Only then is it put on the helper's list.
5. If the helper runs out of strips first, it hovers at the end of its strip for up to 60 s.

If something fails:

- No answer: the GCS keeps sending the same list. It never guesses who has the strip. The plan number in the next status settles it.
- The first scout had already started that strip: its status shows that, and it keeps it.
- A scout landed or is lost: all its unfinished strips become free. A half-flown strip is flown again from the start.

When no strips are left, the Pi flies the scout to its waiting point and asks to land.

Going home early: each scout checks its battery all the time. `early_return()` sends it home while it can still wait 2 minutes for its turn. By the simulator this is not needed in a normal mission, even when one scout searches the whole area.

## Detect

Four parts run side by side on each scout's Pi:

| Part | Job |
|---|---|
| Camera | Keeps only the newest image, with its time |
| Pixhawk reader | Keeps the last few seconds of position, height, heading and tilt |
| Detector, its own process | Takes the newest image and finds people |
| Senders | Both links for reports, Wi-Fi for video and pictures |

For each image:

1. `newest_image()` gives the latest image.
2. `is_turning()` skips it if roll or pitch exceeds 15 degrees.
3. `find_people()` returns a box and confidence for each person.
4. `position_at(time)` finds where the drone was when that image was taken, not when detection finished.
5. The tracker links the same person across images.
6. At the second sighting, `report_person()` sends the report over both links, so the X8 can start early.
7. The Wi-Fi sender queues the picture over Wi-Fi.
8. If the person later appears closer to the image centre, a better sighting is sent with the same ID.

IDs are the drone number and a counter, for example 1-07, so two scouts never use the same ID.

Reports wait in a list on the Pi until the GCS confirms them.

To measure: the delay between the camera taking an image and the Pi receiving it. At 6 m/s, 0.1 s is 0.6 m of error.

## Confirm and geotag

When a report arrives, `add_report()` runs these in order:

1. If the ID is already known, it is a better sighting, so update that survivor.
2. `report_position()` works out the position.
3. `is_possible()` rejects anything outside the boundary or near the pad.
4. `find_match()` looks for a known survivor within about 5 m. If there is one, `merge()` joins them. Two people in the same image are never merged.
5. Otherwise a new survivor is created with status New.
6. `check_image()` runs the bigger model when the picture arrives.
7. The status is set, the state is saved, and the dispatcher is told.

An older or worse sighting never replaces a better one. A survivor closer to the boundary than the fence is kept, and the X8 drops from the nearest point inside the fence.

How the status is decided:

| Picture | Laptop's model | Status |
|---|---|---|
| Arrived | Sees a person | Confirmed |
| Arrived | Does not see a person | Doubtful, shown as "Rejected node 1" |
| Arrived | Failed, absent, or unanswered after `model_wait_s` (10 s) | Doubtful, shown as "Unconfirmed node 2" (never Confirmed automatically) |
| Not arrived after `picture_wait_s` (3 s) | Not run | Doubtful (never Confirmed automatically; a late picture showing a person can confirm it) |

How `report_position()` works, for a 1280 x 720 image:

1. Distance from the image centre in pixels, divided by the camera's focal length, about 1324 px for the Brio 100.
2. Correct for roll and pitch. 5 degrees of tilt at 25 m moves the point by about 2.2 m.
3. Multiply by the height to get metres right and ahead.
4. Rotate by the heading to get metres east and north.
5. Add to the drone's GPS.

It assumes flat ground. The focal length must be measured once for each camera with a printed checkerboard.

How `merge()` improves the position: a weighted average, where sightings nearer the image centre count more.

What each survivor record holds: ID, position, number of sightings, confidence, pictures, how sure we are, where the kit is, number of tries, which scout found them, delivery time and final position.

If two people close together were joined by mistake, the X8 can see both when it arrives. It reports the second one and `add_extra_person()` adds them as Doubtful.

A place marked NotFound is not added again unless the laptop's model sees a person there.

## Dispatch the X8

`decide()` runs when something it depends on has changed. It checks these in order and takes the first that applies:

1. X8 is busy with a delivery, landing, returning, lost, or under pilot control: leave it alone.
2. No kits left: return and reload (if flying), or cancel a queued launch (if on the pad).
3. Keep only survivors that pass `can_reach_and_return()`.
4. Confirmed ones left (first fewer than 2 failed tries, then 2 or more): call `best_route()` and send the targets. If the X8 is on the pad and ready, queue its launch. If it is on its way home with kits, turn it round.
5. If the scouts have finished and no `New` survivor is pending picture check, check Doubtful ones in reach (the ones the laptop did not reject first) and send targets if battery, kits and time allow.
6. Any Confirmed survivor still waiting out of reach, or scouts finished, or 1 or 2 kits left, or hover limit reached: return and reload (or land if nothing is left).
7. Scouts still searching, 3 or more kits left, and hover limit not reached: hover (or return if still over the pad).
8. No kits left at the base: rule 6 counts only for the scouts having finished. With a kit on board the X8 hovers where it is, and returns when its battery or the time no longer allows one more delivery right below it.

How `best_route()` works: it tries every possible order of the next stops, up to the number of kits on board, adds the trip back to the pad, and keeps the shortest. With 10 survivors and 5 kits that is about 30,000 orders, which a laptop checks almost at once.

`should_switch()` compares the new route with the current one. If the saving is below the limit (to be decided), the X8 keeps its current target.

`can_reach_and_return()` adds the battery needed to fly there, deliver, fly home, wait 60 s (`x8_wait_allowance_s` in `config/mission.yaml`) and land with 20% left. It also checks that the X8 is back at its waiting point by 26:00. The drain comes from `config/drone_x8.yaml` until a test flight replaces it.

On the X8:

1. "Launch" arrives. It saves takeoff pictures, arms, climbs to 20 m in Guided mode and starts flying to its target list.
2. Each target list has a number. The X8 always uses the newest and ignores older ones that arrive late.
3. It keeps the next 3 targets, so it can carry on through a short loss of both links.
4. It sends its stage to the GCS at every change.

Reload on the pad:

1. The X8 lands and disarms. The screen shows "Safe to load" only if no scout is due within 2 minutes.
2. The magazine is swapped.
3. "Loaded, launch" is pressed. `kits_loaded()` sends the new count of 5 to the X8, and the same countdown as a late launch runs.
4. While a scout is lost in the air, loading is never safe, and with an empty base there is nothing to load. If the X8 still has kits and can reach a confirmed person, it launches again by itself after a countdown, outside the minutes that are kept for the lost scout. It does not do that with a jammed release.
5. If a scout has to come back during loading, the screen shows "LEAVE THE PAD" with a sound, and the scout waits up to 2 minutes.

Kits are counted by the GCS and by the X8. If the two disagree, the lower number is used.

## Deliver

On the X8 (for a Doubtful survivor, it looks for a person first and only drops if it sees one; delivering makes the survivor Confirmed), with estimated times:

| # | Step | What happens | Time |
|---|---|---|---|
| 1 | `find_people()` | Looks from 20 m. If several people are visible, takes the one nearest the target. Skips anyone within 2 m of a place already served | 3 s |
| 2 | Search around | Only if nobody is visible. Flies a 10 m square around the spot | up to 20 s |
| 3 | Centre at 20 m | Until within 1.5 m | 8 s |
| 4 | Stage to 10 m | Down to 10 m, centre again to within 0.7 m | 10 s |
| 5 | Stage to 3.5 m | Down to 3.5 m, centre again to within 0.3 m | 12 s |
| 6 | Save position | Works out the person's position from the last centred picture. This is the final geotag | during 5 |
| 7 | Side step | Moves 0.5 m to the side | 3 s |
| 8 | `execute_drop()` | Saves the delivery, then turns the spool by one kit | 1 s |
| 9 | Proof pictures | Picture at 3.5 m, then at 8 m while climbing | 2 s |
| 10 | Climb and report | Climbs to 20 m and reports over both links. Pictures upload on the way | 7 s |

About 46 s in total without a search. The simulator shows that 35 s would make a big difference, see DRONES.md. The limits and times must be tuned in real flights.

Inside each centring step:

1. Wait until steady.
2. `newest_image()`, then `find_people()`.
3. `pixel_to_metres()` gives how far right and ahead the person is.
4. If within the limit, finish. Otherwise `move_by()` and repeat, up to 5 times.

Height near the ground comes from the sensor below the X8, not from GPS or air pressure, because 3.5 m needs to be accurate.

What can go wrong:

| Problem | Action |
|---|---|
| Person lost while coming down | Climb one stage and look again, twice at most |
| Nobody found after the search | Report nobody found, keep the kit |
| Not centred after 5 tries, but within about 2 m | Drop anyway |
| Motor does not answer | Keep the kit and report it, so the GCS can send the X8 again later |
| Kit is stuck on the spool | Nobody notices it in flight. It counts as delivered, and only the proof pictures show it |
| Delivery takes longer than about 90 s | Stop, climb and report it, so the GCS can try again later |
| Both links lost | Finish this delivery first |

The offset between the camera and the release point must be measured once and corrected for.

On the laptop: `set_final_position()` replaces the geotag, the survivor becomes Delivered, the proof pictures appear on the screen, and `decide()` picks the next action.

## Return and land

Three rules:

1. **Return early.** Our software sends a drone home while it can still wait for its turn. The Pixhawk's own low-battery return is only the last resort.
2. **One drone at a time.** The GCS controls the pad in every stage, including after Return all. A drone lands without permission only if both links are lost, and then only in its own minute.
3. **Load only when it is safe.** Nobody goes on the pad unless the screen says "Safe to load".

Getting permission to land:

1. Each drone has its own waiting point about 20 m from the pad, inside the fence, at its own height. The three points are on different sides of the pad.
2. The drone flies there and its status says "waiting to land".
3. When the pad is free, `next_to_land()` sends "land". The X8 goes first, because its battery is the limit, then the drone with the lowest battery.
4. Its Pi switches the Pixhawk to return-to-launch, which takes it to the exact spot it took off from.
5. After it disarms, the next drone is called.

There is no timer that ends the wait while a link works.

If a Pixhawk returns by itself, because of low battery, the fence or a dead Pi, nobody can stop it. So the GCS blocks the pad, warns anyone on it, and tells a drone that is landing but still above 10 m to go back to its waiting point.

If both links are lost, the drone lands in its own minute by GPS time read from the Pixhawk's `SYSTEM_TIME` message (not the Pi's own clock); without GPS time it keeps waiting. See DIAGRAMS.md 6.

`guide_landing()` on the drone:

1. Control switches vision from detecting to comparing.
2. The Pixhawk turns the drone to its takeoff heading by itself.
3. Takeoff pictures were saved from 1 m to 15 m each time the height grew by 1.4 times; any picture that could not be matched to the one below was dropped. From 15 m down, repeats: `newest_image()`, `pick_picture()`, `compare()`, then sends the offset and the distance to the Pixhawk.
4. Below about 1 m, stops correcting and lets it go straight down.

`guide_landing()` runs whenever the Pixhawk is returning or landing, for any reason. So a low-battery return also gets picture guidance.

How `compare()` works: it finds many small, distinct points in both pictures, matches them, and throws out the ones that disagree, such as a drone that has moved. What is left gives the shift and rotation. If too few points agree, the result is marked "not sure" and is not sent.

Retries belong to the Pixhawk, not to our program. With `PLND_STRICT` 1 it climbs and tries again at most twice, then lands on GPS alone. The Pi cannot order a climb while the Pixhawk is returning.

End of mission: when all drones are disarmed, `finish_mission()` stops the clock and saves a report with every survivor, position, delivery and picture.

To test early: how well `compare()` works on concrete, grass and a plain mat, and how many comparisons per second the Pi manages.

# Open

- The kit release. A stepper motor turns a spool, and each turn drops one kit. Nothing reports back whether the kit fell, so a turn counts as a delivery and is never repeated. The proof pictures show people what happened. The motor driver, `nidar_release.release_one()`, is written when the motor and its pins are known. Without it the X8 does not become ready.
- The X8's computer. The drone program assumes it runs Linux and Python. Both the Raspberry Pi and the Uno Q do, but the Uno Q needs its own USB and Wi-Fi testing.
- The GCS screen: look and content.
- The ArduPilot version, the same on all three drones.
- Whether the X8 battery may be swapped together with the kits, to be clarified. By the simulator it is only needed if deliveries stay at 46 s or a scout never launches. It restarts the Pi and the Pixhawk, so the X8 then goes through the whole ready check again.
- Getting one delivery down from 46 s to about 35 s.
