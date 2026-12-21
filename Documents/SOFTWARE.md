# RescueSwarm software design

Version of 20 December 2026. Points still open are at the end. Only the mission simulator is written so far. What the mission must do is in [APPROACH.md](APPROACH.md). Drone numbers and Pixhawk settings are in [DRONES.md](DRONES.md). State machines, control flow and data flow are in [DIAGRAMS.md](DIAGRAMS.md), or open `diagrams.html` to see them drawn.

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
| mavlink-router | Computer on each drone | Ready-made | No, only settings |
| ArduPilot | Pixhawk | Ready-made | No, only settings |
| Mission Planner | Laptop | Ready-made | No |

All three drones run the same drone program. A settings file on each drone says whether it is a scout or the X8.

## File structure

```text
NIDAR/
├── APPROACH.md              the agreed mission steps
├── SOFTWARE.md              this design
├── DIAGRAMS.md              state machines and flows
├── DRONES.md                drone specifications and Pixhawk settings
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
│   ├── dispatcher.py
│   ├── pad.py               who may use the pad: launches, landings, loading
│   ├── mission_state.py
│   ├── radio_schedule.py
│   ├── mission_planner_bridge.py
│   └── screen/
│       ├── server.py
│       ├── index.html
│       ├── app.js
│       ├── style.css
│       └── leaflet/         map library, stored locally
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
│   ├── mavlink-router.conf
│   └── pixhawk/             ArduPilot settings for each drone
├── models/                  trained detection models
├── sim/
│   ├── start.ps1            Gazebo, ArduCopter SITL, Rotor and desktop GCS
│   └── layers/              Wi-Fi, LoRa, TELEM2 and camera adapters
├── tests/
├── missions/                KML files
└── logs/                    one folder per run: log, state, pictures, report
```

## What goes where

| Folder | Laptop | Each drone |
|---|---|---|
| `shared/` | Full copy | Full copy |
| `gcs/` | Yes | No |
| `drone/` | No | Yes |
| `config/`, `models/` | Yes | Yes |
| `lora/` | Loaded onto the ESP32 boards | |

"Shared" means both sides use the same files, not that the files sit in one place. Each computer has its own copy and works without the other. The copies must be the same version, so at connection the GCS compares version numbers and the ready check fails if they differ.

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
| pymavlink | 2.4 | Yes | Yes | Talking to the Pixhawk |
| shapely | 2.x | Yes | | Geofence, sectors, strips |
| pyserial | 3.5 | Yes | Yes | LoRa board over USB |
| PyYAML | 6.0 | Yes | Yes | Settings files |
| numpy | 2.2 | Yes | Yes | Maths |
| OpenCV | 4.12 | Yes | Yes | Camera, pictures, landing comparison |
| FastAPI and uvicorn | current | Yes | | GCS screen |
| websockets | current | Yes | Yes | Video and pictures over Wi-Fi |
| Ultralytics | 8.4 or newer | Yes | | Bigger detection model, training, export |
| ncnn | current | | Yes | Running YOLO26n |
| pytest | current | Yes | | Automatic tests |
| Leaflet | 1.9.4 | Yes | | Map in the browser |

Exact versions are frozen in `requirements-gcs.txt` and `requirements-drone.txt` when coding starts, so every drone is identical. Reading the KML needs no extra library.

# Part 1: Shared files and connections

## Shared files

| File | Function | What it does |
|---|---|---|
| `messages.py` | `pack(message)` | Turns a message into a few bytes for LoRa |
| | `unpack(data)` | Turns the bytes back, and rejects damaged ones |
| `geo.py` | `to_metres(lat, lon)` | Converts GPS into metres from the pad |
| | `to_gps(x, y)` | Converts metres back into GPS |
| | `distance(a, b)` | Distance between two points |
| | `is_inside(path, fence)` | True if a whole path stays inside the fence. Used for every path we plan |
| `links.py` | `send(message)` | Sends the same numbered message over LoRa and Wi-Fi |
| | `receive()` | Returns each message once, whichever link brought it first |
| | `queue_until_confirmed(message)` | Repeats until the other side confirms on either link |
| | `both_lost()` | True only when neither link has worked for the time limit |
| `lora_link.py` | `send(message)` | Sends to the LoRa board over USB |
| | `receive()` | Returns any message that has arrived |
| `camera_math.py` | `pixel_to_metres(x, y, height, tilt)` | How far right and ahead a point in the image is. Used by the GCS for geotags and by the X8 for centring |
| `settings.py` | `load_settings(file)` | Reads heights, speeds, limits and drone numbers |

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

## Files and functions

| File | Function | What it does |
|---|---|---|
| `desktop/main.js` | `spawnBackend()` | Starts `main.py` and restarts it after a crash, so the operator does not have to |
| `main.py` | `main()` | Starts everything and runs the loop |
| | `recover()` | After a restart: asks every drone for its full state before giving any order |
| `kml_loader.py` | `load_kml(file)` | Reads the boundary points |
| | `check_boundary(boundary, pad)` | Checks it is closed, about 10 ha, and contains the pad |
| `planner.py` | `make_geofence(boundary)` | Shrinks the boundary by about 3 m |
| | `split_sectors(boundary, pad)` | Cuts the area into two equal halves through the pad |
| | `make_strips(sector)` | Makes numbered strips 19 m apart, at the best angle, ending 5 m inside the boundary |
| | `strips_to_mission(strips, height, speed)` | Builds one complete Auto mission: take off, set speed, this scout's strips, hover, then the other sector's strips. It is saved on the Pixhawk, which flies it without any link |
| | `setup_data()` | Pad origin, strip table, heights, limits and program version, with a check code. Sent to every Pi |
| `mavlink_link.py` | `connect(drone)` | Opens the Wi-Fi connection to one drone |
| | `read_status(drone)` | Position, battery, mode and errors |
| | `clear_old_plans(drone)` | Deletes the old fence and mission |
| | `upload_fence(drone, fence)` | Sends the geofence |
| | `upload_mission(drone, mission)` | Sends the strips |
| | `verify(drone, fence, mission)` | Reads both back and compares, and compares the check code of the setup data |
| | `check_settings(drone)` | Checks the Pixhawk settings in DRONES.md |
| `mission_state.py` | `update(change)` | Keeps the state of drones, strips and survivors |
| | `save()` and `load()` | Writes it to a new file and then swaps it in, so a crash never leaves half a file |
| `mission_control.py` | `ready_check()` | Checks every item for each drone. Unlocks Start when at least one scout is ready |
| | `start_mission()` | Starts the mission clock and launches the scouts in order |
| | `launch(drone)` | Sends "launch" and follows the drone through the launch states |
| | `has_left_pad(drone)` | True once the drone is at full height and at least 15 m from the pad |
| | `launch_result(drone)` | Clear, not launched, or unknown. Unknown blocks the pad for 60 s |
| | `late_launch(drone)` | Checks a fixed drone again, gives it the strips still left, and launches it |
| | `time_left(drone)` | Time until this drone must be at its waiting point, at 26:00 |
| | `finish_mission()` | Sends everyone home when the work is done |
| | `return_all()` and `land_all_now()` | The emergency commands |
| `radio_schedule.py` | `poll_drones()` | Asks each drone in turn over LoRa |
| | `check_lost(drone)` | Marks a drone as lost only when it answers on neither link |
| `strip_manager.py` | `mark_strip(number, status)` | Waiting, flying or done |
| | `help_other_scout(helper)` | Picks the farthest strip that is free or can be taken |
| | `send_list(scout)` | Sends a scout its complete list of strip numbers with a new plan number |
| | `check_plan(scout)` | Compares the plan number in the scout's status with the one sent, and only then changes who owns a strip |
| | `free_strips(drone)` | Frees all unfinished strips of a scout that landed or was lost |
| | `enough_battery(drone, strip)` | Checks it can fly the strip and still return |
| `image_receiver.py` | `receive_images()` | Saves detection and proof pictures |
| | `show_video(drone)` | Passes the live video to the screen |
| `geotag.py` | `report_position(report)` | Works out where the person is |
| `survivors.py` | `add_report(report)` | Main entry for every detection |
| | `is_possible(position)` | Rejects points outside the area or near the pad |
| | `check_image(image)` | Runs a bigger detection model |
| | `find_match(position)` | Finds a survivor already known within about 5 m |
| | `merge(survivor, report)` | Joins a repeat sighting and improves the position |
| | `set_status(id, status)` | How sure we are: New, Confirmed or Doubtful |
| | `set_job(id, job)` | Where the kit is: Open, Queued, Active, Delivered, NotFound or Unknown |
| | `add_extra_person(report)` | Adds someone the X8 saw who was not on the list |
| | `set_final_position(id, gps)` | Uses the X8's position once it is centred |
| `dispatcher.py` | `decide()` | Runs whenever something changes, and picks the X8's next action |
| | `send_targets(list)` | Sends the next 3 targets with a list number |
| | `kits_loaded()` | Called by the "Loaded, launch" button after a reload |
| | `best_route(x8, survivors)` | Shortest route, doubtful ones last |
| | `should_switch(old, new)` | Changes target only if it saves enough distance |
| | `needs_reload(kits, waiting)` | Decides when to go back to the pad |
| | `hover_or_return(waiting_time)` | Applies the hover limit |
| | `can_reach_and_return(target)` | Checks battery, kits and time. Runs for every target before it is sent |
| `pad.py` | `take(drone, why)` and `free()` | One user at a time: launching, landing or loading |
| | `next_to_land()` | X8 first, then lowest battery |
| | `safe_to_load()` | True if the X8 is disarmed and no scout is due within 2 minutes |
| | `block(drone)` | A Pixhawk is returning by itself: sounds the alarm if someone is loading, and tells a drone above 10 m to hold |
| | `lost_minute(drone)` | Keeps a lost drone's landing minute free |
| `mission_planner_bridge.py` | `forward(status)` | Feeds LoRa status to Mission Planner if Wi-Fi drops |
| `screen/server.py` | `run_screen()` | Serves the map, video and status page |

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

- Map: boundary, geofence, sectors, strips coloured by status, drones, survivors, X8 route.
- Live video from all three drones, always visible.
- One card per drone: state, battery, height, mode, LoRa, Wi-Fi, current strip or target, kits left, last error.
- Survivor list: number, picture, status, position.
- Mission clock, area searched, survivors found, kits delivered.
- Message list: what happened and when.

Buttons during flight:

| Button | When it shows | What it does |
|---|---|---|
| Return all | Always | Every drone comes back and lands in turn |
| Land all now | Always, hold for 2 s | Every drone lands where it is. For emergencies only |
| Launch | Only on a drone that has been fixed | Late launch with countdown |
| Loaded, launch | Only after "Safe to load" | Sets kits to 5 and launches with countdown |

The screen says "Safe to approach" only when the drone itself reported that it is disarmed. If a drone has to come back while someone is loading, it shows "LEAVE THE PAD" in red with a sound.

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

## Files and functions

| File | Function | What it does |
|---|---|---|
| `main.py` | `main()` | Reads the role and starts the scout or X8 part |
| | `find_state()` | At start, works out from the Pixhawk whether the drone is on the ground, searching, waiting or returning |
| | `choose_action()` | Picks what to do from the priority table, DIAGRAMS.md 2.9 |
| `pixhawk.py` | `connect()` | Connects through mavlink-router |
| | `position_at(time)` | GPS, height, heading and tilt when an image was taken |
| | `start_saved_mission()` | Arms in Auto mode, so the scout flies its saved mission |
| | `arm()`, `take_off(height)`, `return_home()` | Basic commands, used by the X8 in Guided mode |
| | `go_to(gps, height)` | Guided flight, mainly for the X8 |
| | `move_by(right, forward)` | Small corrections |
| | `jump_to_strip(number)` | Tells the Pixhawk which stored strip comes next |
| | `pilot_has_control()` | True once the safety pilot switched to Loiter, AltHold or Stabilize. Stays true until disarmed |
| `camera.py` | `newest_image()` | Latest image with its time, skipping old ones |
| `vision.py` | `run_vision()` | Runs the camera and the job control asks for, in its own process |
| `detector.py` | `find_people(image)` | Runs YOLO26n |
| | `seen_twice(people)` | Reports only people seen in at least 2 images |
| `wifi_sender.py` | `send_video(image)` | Live video to the GCS |
| | `send_image(id, image)` | Detection and proof pictures, saved if Wi-Fi is down |
| `radio.py` | `handle_message(message)` | Acts on each GCS command |
| | `send_status()` | Short status when asked |
| `scout.py` | `run_scout()` | Detects while the Pixhawk flies the strips |
| | `report_person(person)` | Sends the detection message at the second sighting |
| | `improve_report(person)` | Sends a better sighting of the same person, with the same ID |
| | `is_turning()` | True when tilted more than 15 degrees or turning fast, so the image is ignored |
| | `report_strip(number)` | Tells the GCS a strip is done or was missed |
| | `strip_was_covered(number)` | Marks the ground each used image showed, and checks that the whole strip was seen at least twice |
| | `set_strip_list(list, plan)` | Stores the new list. At the end of each strip, the next one on it is flown |
| | `save_counter()` | Keeps the survivor counter on disk, so a number is never used twice |
| `carrier.py` | `run_carrier()` | The X8's main loop |
| | `follow_targets()` | Flies to the first target on the newest list |
| | `report_stage(stage)` | Tells the GCS: flying, searching, descending, delivered, returning, landed |
| | `search_around(point)` | Small search if nobody is visible |
| | `deliver(target)` | Runs one whole delivery by calling the functions below |
| | `wait_until_steady()` | Waits for low speed and tilt before each picture |
| | `centre_over_person(limit)` | Hover, picture, calculate, move, repeat until within the limit |
| | `come_down_in_stages()` | 20 m, 10 m, then 3 to 4 m |
| | `side_step(box)` | Moves about 0.5 m beside the person, across the short side of the body |
| | `take_proof()` | Pictures at drop height and about 8 m |
| | `already_served(position)` | True within 2 m of a place that got a kit |
| | `execute_drop(id)` | Saves the delivery, then turns the spool, so a restart never causes a second kit |
| `kit_release.py` | `drop_kit()` | Turns the spool by one kit. There is no feedback from the mechanism |
| `landing.py` | `save_takeoff_pictures()` | Saves pictures while climbing |
| | `link_takeoff_pictures()` | Works out how far the drone drifted during the climb, so every picture points to the same spot |
| | `pick_picture(height)` | Chooses the saved picture nearest the current height |
| | `compare(live, saved)` | Finds how far off the drone is, and how sure it is |
| | `guide_landing()` | Sends the offset and distance to the Pixhawk, which does the landing and any retry |
| | `my_minute()` | True in the first 10 s of this drone's own landing minute, by GPS time |
| `failsafe.py` | `watch_gcs()` | Returns home only when both links have been silent for the time limit |
| | `early_return()` | True when the battery only just covers waiting, flying home and landing above 20% |
| | `watch_program()` | Restarts a part that stops working |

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

- Delivery results: delivered, already delivered, nobody found, out of time, release failed.
- "Health" is one bit each for armed, camera, GPS, Wi-Fi, LoRa, vision and pilot in control.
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

- GPS lock good and home position set
- Battery full
- Geofence loaded and verified, and for scouts the mission too
- Setup data and program version the same as on the GCS
- LoRa answering and Wi-Fi video arriving
- The Pixhawk hears the Pi's heartbeat
- Camera and detector running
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
3. At the end of each strip, `strip_was_covered()` checks that the ground of that strip was seen at least twice.
4. `report_strip()` sends the result. A strip that was not covered is flown once more. If it fails again, the screen shows it as not covered and the search moves on.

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
2. `is_turning()` skips it if the drone is tilted.
3. `find_people()` returns a box and confidence for each person.
4. `position_at(time)` finds where the drone was when that image was taken, not when detection finished.
5. `seen_twice()` links the same person across images.
6. At the second sighting, `report_person()` sends the report over both links, so the X8 can start early.
7. `send_image()` sends the picture over Wi-Fi.
8. If the person later appears closer to the image centre, `improve_report()` sends that better sighting with the same ID.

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
| Arrived | Does not see a person | Doubtful |
| Not arrived after about 3 s | Not run | Confirmed, the X8 will verify. Changed later if the picture arrives before the X8 is sent |

How `report_position()` works, for a 1280 x 720 image:

1. Distance from the image centre in pixels, divided by the camera's focal length, about 1324 px for the Brio 100.
2. Correct for roll and pitch. 5 degrees of tilt at 25 m moves the point by about 2.2 m.
3. Multiply by the height to get metres right and ahead.
4. Rotate by the heading to get metres east and north.
5. Add to the drone's GPS.

It assumes flat ground. The focal length must be measured once for each camera with a printed checkerboard.

How `merge()` improves the position: a weighted average, where sightings nearer the image centre count more.

What each survivor record holds: ID, position, number of sightings, confidence, pictures, how sure we are, where the kit is, number of tries, which scout found them, delivery time and final position.

If two people close together were joined by mistake, the X8 can see both when it arrives. It reports the second one and `add_extra_person()` adds them.

A place marked NotFound is not added again unless the laptop's model sees a person there.

## Dispatch the X8

`decide()` runs when a survivor is confirmed, a delivery ends, the X8 changes state, or a hover limit runs out. It checks these in order and takes the first that applies:

1. X8 is busy with a delivery: leave it alone.
2. No kits left: reload if anyone is waiting or the scouts are still searching, otherwise return and stay.
3. Keep only the survivors that pass `can_reach_and_return()`.
4. Confirmed ones left: call `best_route()` and send the targets. If the X8 is on the pad and ready, launch it first. If it is on its way home with kits, turn it round.
5. Someone is waiting but out of reach: return and reload.
6. The scouts have finished and there are doubtful ones in reach: visit those.
7. Scouts still searching, 1 or 2 kits left: return and reload.
8. Scouts still searching, 3 or more kits left: hover, then return when the hover limit runs out.
9. Nothing left to do: return and land.

How `best_route()` works: it tries every possible order of the next stops, up to the number of kits on board, adds the trip back to the pad, and keeps the shortest. With 10 survivors and 5 kits that is about 30,000 orders, which a laptop checks almost at once.

`should_switch()` compares the new route with the current one. If the saving is below the limit (to be decided), the X8 keeps its current target.

`can_reach_and_return()` adds the battery needed to fly there, deliver, fly home, wait 30 s and land with 20% left. It also checks that the X8 is back at its waiting point by 26:00. The drain comes from `config/drone_x8.yaml` until a test flight replaces it. The X8 repeats the battery check itself before it starts coming down.

On the X8:

1. "Launch" arrives. It saves takeoff pictures, arms, climbs to 20 m in Guided mode and starts `follow_targets()`.
2. Each target list has a number. The X8 always uses the newest and ignores older ones that arrive late.
3. It keeps the next 3 targets, so it can carry on through a short loss of both links.
4. It sends its stage to the GCS at every change.

Reload on the pad:

1. The X8 lands and disarms. The screen shows "Safe to load" only if no scout is due within 2 minutes.
2. The magazine is swapped.
3. "Loaded, launch" is pressed. `kits_loaded()` sends the new count of 5 to the X8, and the same countdown as a late launch runs.
4. If a scout has to come back during loading, the screen shows "LEAVE THE PAD" with a sound, and the scout waits up to 2 minutes.

Kits are counted by the GCS and by the X8. If the two disagree, the lower number is used.

## Deliver

`deliver(target)` on the X8, with estimated times:

| # | Function | What happens | Time |
|---|---|---|---|
| 1 | `find_people()` | Looks from 20 m. If several people are visible, takes the one nearest the target. Skips anyone within 2 m of a place already served | 3 s |
| 2 | `search_around()` | Only if nobody is visible. Flies a 10 m square around the spot | up to 20 s |
| 3 | `centre_over_person()` | At 20 m, until within 1.5 m | 8 s |
| 4 | `come_down_in_stages()` | Down to 10 m, centre again to within 0.7 m | 10 s |
| 5 | `come_down_in_stages()` | Down to 3.5 m, centre again to within 0.3 m | 12 s |
| 6 | | Averages its GPS while centred. This is the final geotag | during 5 |
| 7 | `side_step()` | Moves 0.5 m to the side | 3 s |
| 8 | `execute_drop()` | Saves the delivery, then turns the spool by one kit | 1 s |
| 9 | `take_proof()` | Picture at 3.5 m, then at 8 m while climbing | 2 s |
| 10 | | Climbs to 20 m and reports over both links. Pictures upload on the way | 7 s |

About 46 s in total without a search. The simulator shows that 35 s would make a big difference, see DRONES.md. The limits and times must be tuned in real flights.

Inside `centre_over_person()`:

1. `wait_until_steady()`.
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

If both links are lost, the drone lands in its own minute by GPS time. See DIAGRAMS.md 6.

`guide_landing()` on the drone:

1. Control switches vision from detecting to comparing.
2. The Pixhawk turns the drone to its takeoff heading by itself.
3. From about 15 m down, repeats: `newest_image()`, `pick_picture()`, `compare()`, then sends the offset and the distance to the Pixhawk.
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
