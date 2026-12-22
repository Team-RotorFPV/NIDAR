# GCS code reference

Every file and function of the GCS as it is written on 20 December 2026: 441 functions. Names starting with `_` are helpers used only inside their own file. The design is in [SOFTWARE.md](SOFTWARE.md), the review in [GCS_REVIEW.md](GCS_REVIEW.md).

## Differences from the design

| Design | Code | Why |
|---|---|---|
| `links.send(message)` | `due()` and `beat()` | LoRa drones speak only when called, Wi-Fi has no turns |
| `radio_schedule.check_lost(drone)` | Left out. `MissionControl._update_contact()` does it | A drone is lost only when both links are down, so one place decides |
| `geotag.pixel_to_gps()` | `report_position()` | The GCS works in metres and converts to GPS once, for the report |
| `screen/server.py` `run_screen()` | `create_app()`, started by `main.serve()` | The screen runs inside the GCS program |
| Messages of 7 to 23 bytes | 9 to 33 bytes, and more with confirmations | Checksum, larger numbers, finer image data. Air times have to be calculated again |
| A lost drone's minute keeps the pad free | A healthy drone may still land in the first 10 s of its own minute | Two lost drones would otherwise keep the third one in the air |
| Ready check | Also checks the Pixhawk settings and its GPS clock | Wrong settings or a wrong clock would break the failsafes and landing minutes |
| Settings can be changed freely before Start | Limits: heights 16 to 60 m and 5 m apart, strip overlap at least 20% | Catches typing errors |
| "About 10 ha" | Only 9 to 11 ha is accepted | To be decided, because it also refuses a smaller practice field |

## `gcs/dispatcher.py`, 330 lines

Decides what the X8 does next (DIAGRAMS.md 3.3).

| Function | What it does |
|---|---|
| `Dispatcher.decide(now)` | Runs in every loop, but only thinks again when something it depends on has changed. |
| `Dispatcher._choose(flying, searching, waited_long, now)` | Picks the X8's next action: reachable Confirmed first (fewer than 2 failed tries, then 2+), then Doubtful only after the scouts finish and no `New` survivor is pending, if battery and time allow. |
| `Dispatcher._go(route, flying, searching, now)` | Sends the targets, or queues the X8's launch if it is on the pad |
| `Dispatcher._goes_without_load(now)` | The X8 goes on with the kits it has, because the base is empty or a lost scout makes loading unsafe |
| `Dispatcher._next_route(searching, kits, now)` | The first group of survivors with a possible route |
| `Dispatcher.show_route(now)` | The route on the map, also while the X8 is on the pad |
| `Dispatcher._go_home(flying)` | Sends the X8 home, or cancels a launch that is no longer needed |
| `Dispatcher._forget_targets()` | Takes every queued survivor off the X8's list |
| `Dispatcher.needs_reload(kits, waiting)` | True with no kits, or with 1 or 2 kits and nobody waiting |
| `Dispatcher.hover_or_return(waiting_time)` | Hover until the hover limit, then return |
| `Dispatcher._can_serve_here(now)` | Battery and time for one more person right below the X8. With an empty base this alone decides between hovering and returning |
| `Dispatcher.kits()` | The lower of the GCS count and the X8's own count. |
| `Dispatcher.best_route(start, survivors, kits, first)` | Shortest way past as many survivors as there are kits, then back. Tries every order. Every line must be inside the fence. Returns (inf, []) if there is no such way. |
| `Dispatcher.should_switch(old, new)` | Change the target the X8 is flying to only if the whole route gets enough shorter. |
| `Dispatcher._route(survivors, kits, now)` | The shortest route past as many people as the kits, battery and time allow, keeping the current target unless switching saves enough |
| `Dispatcher._current(survivors)` | The first one on the newest list. The X8 may not have turned to it yet. |
| `Dispatcher.can_reach_and_return(target, now)` | Battery and time for this one target alone, and a straight way home inside the fence. |
| `Dispatcher._fits(start, route, now, kits)` | Checks battery and time for a whole route, including the way home |
| `Dispatcher.send_targets(targets, now)` | Send the next 3 targets with a list number. Nothing is sent if the X8 already has them. |
| `Dispatcher.targets_refused()` | The X8 refused the list, so plan again |
| `Dispatcher.observe(now)` | Follow which survivor the X8 says it is flying to. |
| `Dispatcher.lost()` | Nobody knows what the X8 does now. It follows the list it has, or goes home. |
| `Dispatcher.add_result(event, now)` | A delivery result. The same result arriving twice changes nothing the second time. |
| `Dispatcher._delivered(s, now, kits_left)` | Marks a kit as delivered, counts it once, and promotes a Doubtful survivor to Confirmed |
| `Dispatcher.restore(event, now)` | Full state of the X8: settles every survivor whose result is unknown. `served` lists the places that got a kit, with the survivor's ID if the X8 still knows it. |
| `Dispatcher.needs_loading(now)` | The X8 is on the pad after a flight, and new kits would help someone. |
| `Dispatcher._useful_with_full_load(now)` | True if a full load could still reach someone |
| `Dispatcher.kits_loaded(now)` | "Loaded, launch" was pressed. The X8 has to confirm the new count before it can launch. |
| `Dispatcher.finished(now)` | Nothing is left that the X8 could do, now or after another load. |

## `gcs/geotag.py`, 31 lines

Works out where a person in a scout's report is.

| Function | What it does |
|---|---|
| `report_position(report, focal_px)` | [x, y] metres from the origin. Raises ValueError if the report cannot be right. The report has the drone's x, y, height, heading, roll and pitch at image time, and the place in the image as px, py. |
| `sighting_weight(report)` | 1 in the middle of the image, 0.1 in a corner. |

## `gcs/image_receiver.py`, 204 lines

WebSocket media receiver and MJPEG streamer for live video and saved pictures.

| Function | What it does |
|---|---|
| `is_allowed_drone_client(drone, client_host)` | Allow only the expected drone IP (192.168.10.11/12/13) or loopback. |
| `_validate_image_bytes(data)` | Decode JPEG/PNG in a worker thread and enforce bounded image dimensions. |
| `_sanitize_id(raw_id)` | Rejects picture IDs that are not safe as a file name |
| `_read_description(text)` | Reads the description that comes before a picture |
| `ImageReceiver.latest_frame(drone)` | The newest video image of a drone |
| `ImageReceiver._wait_next_frame(drone, after_seq, timeout)` | Waits for a newer video image |
| `ImageReceiver._on_video_frame(drone, raw)` | Checks and keeps the newest video image |
| `ImageReceiver._on_picture(drone, meta, raw)` | Checks and saves one detection or proof picture |
| `ImageReceiver.receive_images(websocket, drone)` | Serve /ws/media/{drone}. A video frame is one binary message. A saved picture is a JSON message with type "picture", kind, id and image_time, then one binary message. Every picture gets an answer. |
| `ImageReceiver.show_video(drone, request)` | Stream live MJPEG frames for `drone` to the GCS screen. |

## `gcs/kml_loader.py`, 147 lines

KML boundary loader and validator for RescueSwarm.

| Function | What it does |
|---|---|
| `_local_tag(tag)` | KML tag name without its namespace |
| `_find_polygon_coordinates(root)` | Finds the one boundary in the KML |
| `load_kml(file)` | Parse a single-polygon KML outer boundary into [[lat, lon], ...] pairs. |
| `boundary_to_metres(boundary_gps, origin)` | Convert a GPS [[lat, lon], ...] boundary ring to local [x, y] metres. |
| `check_boundary(boundary, pad)` | Validate that `boundary` is closed, valid, ~10 ha (±10% default), and contains `pad` inside its fence. |

## `gcs/main.py`, 930 lines

The GCS program: connects the links, the Pixhawks, the screen and the picture model to MissionControl.

| Function | What it does |
|---|---|
| `Heard.recv_match()` | Passes a MAVLink message on and remembers it |
| `Heard.age(kind_of_message)` | Seconds since the last message of one type |
| `PixhawkWorker.prepare(plan, upload)` | Check the settings, upload the fence and mission if asked, and read both back. Only while disarmed. |
| `PixhawkWorker.stop()` | Stops the Pixhawk thread |
| `PixhawkWorker.run()` | Reads the Pixhawk all the time and does uploads in between |
| `PixhawkWorker._tell()` | Report only what the Pixhawk sent since the last time, never an old value again. |
| `PixhawkWorker._prepare(plan, upload)` | Uploads to the Pixhawks and Pis and reads everything back |
| `check_pictures(file, jobs, answers, load)` | The process of the bigger model. A picture that cannot be read gets no answer, never "nobody". |
| `PictureModel.check(report, path, image_time)` | Queues one picture for the bigger model |
| `PictureModel.answers()` | New answers. Starts the process again if it died, with the pictures it had not answered. |
| `PictureModel.close()` | Closes everything cleanly |
| `Runtime.state()` | The mission state |
| `Runtime.plan()` | The current plan |
| `Runtime.before_start()` | True until Start is pressed |
| `Runtime.now()` | UTC as the drones know it from GPS. The difference is fixed at Start. |
| `Runtime.start()` | Starts the Pixhawk threads, the mission loop and LoRa |
| `Runtime.recover()` | After a restart: read the boundary back, and ask every drone for its full state before any order. |
| `Runtime.close()` | Closes everything cleanly |
| `Runtime._run_task(work)` | Runs a background job. If it fails, the program stops and the desktop app restarts it |
| `Runtime._fail(problem)` | Stop the program. The desktop app starts it again, and it goes on from the state on disk. |
| `Runtime._guard(call)` | For calls from outside _run_task(). A wrong value is the caller's problem, anything else stops the program. |
| `Runtime._tick()` | The mission loop, 5 times a second |
| `Runtime._handle(event)` | Gives one event to MissionControl and sends the resulting orders |
| `Runtime._send(commands)` | Puts orders on both links and stops repeating cancelled ones |
| `Runtime._lora_packet(data)` | Returns the drone if this was its status, which ends its turn. |
| `Runtime._packet(d, data, link)` | Handle one packet. Returns its message, or None if nothing in it was new. |
| `Runtime.attach(app)` | Adds the Wi-Fi control connection for the Pis |
| `Runtime._serve_pi(ws, d)` | Receives from one Pi over Wi-Fi |
| `Runtime._send_wifi(ws, d)` | Sends messages, calls and setup data to one Pi over Wi-Fi |
| `Runtime._pi_said(d, text)` | Takes a Pi's answer about its setup data, version and session |
| `Runtime._pixhawk_said(d, fields, facts)` | Takes new data from a Pixhawk thread |
| `Runtime._hears_pixhawk(d)` | True if its heartbeat is at most 3 s old |
| `Runtime._checks(d)` | Only what is known right now. MissionControl counts everything that is missing as failed. |
| `Runtime._set_clock()` | Before Start the mission clock follows GPS time. Later a jump would move every time limit. |
| `Runtime._tell_verified(d)` | Tells MissionControl the result of the read-back |
| `Runtime._verify_again()` | Read back once more after the GCS or a Pixhawk restarted. Nothing is uploaded here. |
| `Runtime._on_ground(d)` | True if the drone is disarmed and not flying |
| `Runtime._prepare(drones, upload)` | Uploads to the Pixhawks and Pis and reads everything back |
| `Runtime._prepare_one(d, plan, upload)` | Prepares one drone: Pixhawk and Pi together |
| `Runtime._setup_pi(d, plan)` | Send the setup over Wi-Fi until the Pi answers with the same checksum. Returns the problem, if any. |
| `Runtime.snapshot()` | Everything the screen shows |
| `Runtime._not_ready(d, now)` | What stops this drone, with the Pixhawk's own words if it cannot arm. |
| `Runtime.report()` | The mission report, or nothing before Start |
| `Runtime.action(name, data)` | A button on the screen. ValueError with the reason if it is not possible. |
| `Runtime._need_setup_stage()` | Refuses changes after Start or during an upload |
| `Runtime._load_kml(data)` | Button: load the KML |
| `Runtime._find_origin()` | The pad: the middle of the drones that have GPS now and stand on the ground. Kept until the next plan. |
| `Runtime._make_plan(data)` | Button: make the plan |
| `Runtime._new_bridge()` | Points the Mission Planner bridge at the new pad position |
| `Runtime._upload(data)` | Before Start to every drone that is there. During the mission only to one that was not launched. |
| `Runtime._start(data)` | Button: start the mission |
| `Runtime._late_launch(data)` | Button: launch a fixed drone |
| `Runtime._kits_loaded(data)` | Button: Loaded, launch |
| `Runtime._pause(data)`, `_resume(data)` | Buttons: Pause, Resume and Bring home, for one drone or all |
| `Runtime._continue(data)` | Button: Continue mission |
| `Runtime._restart(data)` | Button: Restart, for one drone |
| `Runtime._new_mission(data)` | Button: Restart mission. Also uploads the plan again |
| `Runtime._blocked(now)` | What stops each of these buttons now |
| `Runtime._return_all(data)` | Button: Return all |
| `Runtime._land_all(data)` | Button: Land all now |
| `Runtime.video(drone)` | Notes that live video arrived, for the ready check |
| `Runtime.picture(drone, kind, id, path, image_time)` | `path` is relative to the folder of this run. |
| `Runtime._take_answers()` | Passes the bigger model's answers on |
| `checked_settings(settings, drones, data)` | The settings with the operator's changes. ValueError for anything unknown or unsafe. |
| `_content(m)` | A received message without the parts only the links need. |
| `_close(ws)` | Closes a connection that may already be closed |
| `serve(args)` | Starts the runtime and the web server, and closes both |
| `new_folder()` | A new log folder named after the time |
| `main(argv)` | Reads the command line options and runs the GCS |

## `gcs/mavlink_link.py`, 812 lines

Real MAVLink 2 interface for GCS -> Pixhawk communication.

| Function | What it does |
|---|---|
| `_ensure_mavlink2(conn, source_system, source_component)` | Guarantee the connection encodes MAVLink 2.0 without clobbering custom test transports. |
| `DroneLink.close()` | Closes the connection |
| `request_telemetry(drone, rate_hz)` | Request telemetry streams and message intervals (non-blocking; needed for stock SITL). |
| `connect(drone)` | Open a MAVLink 2 connection to one drone (or wrap an existing transport/peer). |
| `_process_message(drone, msg)` | Stores one MAVLink message in the drone's status |
| `read_status(drone, max_messages)` | Non-blocking drain of pending MAVLink messages; returns a status snapshot. |
| `wait_heartbeat(drone, timeout)` | Wait (blocking, for setup workers) until a fresh autopilot HEARTBEAT arrives. |
| `_ensure_disarmed(drone, timeout, max_hb_age_s)` | Require a fresh heartbeat confirming the drone is disarmed before clear/upload. |
| `_is_addressed_to_us(drone, msg)` | True if an answer is meant for this GCS |
| `_recv_matching(drone, types)` | Receive next message matching expected sysid, autopilot compid, addressing, and mission_type. |
| `_clear_mission_type(drone, mission_type, timeout)` | Deletes the mission or the fence and waits for the answer |
| `clear_old_plans(drone, timeout)` | Clear both existing Auto mission and geofence from the Pixhawk (fresh disarmed HB required). |
| `_build_fence_items(fence, origin)` | Turns the fence into MAVLink items |
| `_normalize_mission_items(mission, origin)` | Turns the mission into MAVLink items, with ArduPilot's home item first |
| `_upload_items(drone, items, mission_type, timeout)` | Sends the items one by one as the Pixhawk asks for them |
| `upload_fence(drone, fence, origin, timeout)` | Upload an inclusion polygon fence over MAVLink 2 (disarmed only). |
| `upload_mission(drone, mission, origin, timeout)` | Upload an Auto mission (with ArduPilot home slot 0) over MAVLink 2 (disarmed only). |
| `_download_items(drone, mission_type, timeout)` | Reads all items back |
| `_frames_equivalent(expected_frame, actual_frame, command)` | Treats ArduPilot's two names for the same height type as equal |
| `_verify_home_vs_pad(drone, actual_mission, orig, fence, max_pad_offset_m)` | Verify home separately vs pad origin and fence once EKF/GPS home is non-zero. |
| `verify(drone, fence, mission, origin, setup_checksum, timeout)` | Read back fence and mission from Pixhawk and verify items, ArduPilot equivalences, home, and checksum. |
| `_request_param(drone, name, timeout)` | Reads one Pixhawk setting |
| `write_carrier_speed(drone, speed_mps)` | Writes the plan speed to the X8's `WPNAV_SPEED` or `WP_SPD` while it is disarmed. The only Pixhawk setting the GCS writes. |
| `expected_pixhawk_params(drone_cfg, mission_cfg, pi_sysid)` | Build parameter rules from DRONES.md, including aliases, units, fence bits, explicit Pi SYSID, `PLND_*` on every drone, and `WPNAV_SPEED` (`speed_mps` × 100, alias `WP_SPD`) on the X8. |
| `check_settings(drone, drone_cfg, mission_cfg)` | Read and verify Pixhawk parameters against DRONES.md (aliases, units, fence bits, explicit Pi SYSID, `PLND_*`, and X8 `WPNAV_SPEED`). |

## `gcs/mission_control.py`, 722 lines

The mission loop (DIAGRAMS.md 2.1, 2.2 and 3.1). No networking, no waiting.

| Function | What it does |
|---|---|
| `MissionControl.stage()` | The current mission stage |
| `MissionControl.handle(event, now)` | Take in one event, then run the loop. A broken event is logged and ignored, the mission goes on. |
| `MissionControl.tick(now)` | One round of the loop. Returns the orders to send |
| `MissionControl._run(now)` | The loop during a mission: drones, strips, survivors, X8, pad, launches |
| `MissionControl._before_start(now)` | Moves between Planned, Uploaded and Ready |
| `MissionControl._is_verified(d)` | True if fence, mission and setup match the current plan |
| `MissionControl.ready_check(d, now)` | Everything that stops this drone from launching, for the operator. Empty means ready. Checked again at the moment of every launch. It never touches a drone that is flying. |
| `MissionControl._on_new_kml(event, now)` | Event: a new KML, back to Setup |
| `MissionControl._on_plan(event, now)` | Event: a new plan, so every drone has to be verified again |
| `MissionControl._is_locked(what, now)` | Refuses plan changes after Start |
| `MissionControl._on_start(event, now)` | Event: Start was pressed |
| `MissionControl.start_mission(now)` | Start the mission clock and queue every drone that is ready. The others stay locked. |
| `MissionControl._on_launch(event, now)` | Event: Launch was pressed on a fixed drone |
| `MissionControl.late_launch(d, now)` | Launch a drone that was fixed, after a countdown. Returns what stops it, empty if it was accepted. |
| `MissionControl.launch_problems(d, now)` | What stops a late launch of this drone right now. |
| `MissionControl._on_loaded(event, now)` | Event: "Loaded, launch" was pressed |
| `MissionControl._on_pause(event, now)`, `_on_resume` | Events: one drone or all to the waiting point or home, and back to work |
| `MissionControl._follow_pauses(now)` | Sends paused drones to wait, and lands them when the battery is needed for it |
| `MissionControl._on_continue(event, now)` | Event: go on after the end with the strips and people that are left |
| `MissionControl._on_restart(event, now)` | Event: a landed scout flies the strips it has left, or all if none is. The X8 goes to everyone without a kit |
| `MissionControl._on_new_mission(event, now)` | Event: everything from the start with the same plan, under a new mission ID |
| `MissionControl._on_return_all(event, now)` | Event: Return all was pressed |
| `MissionControl.return_all(now)` | Ends the mission and sends every drone home |
| `MissionControl._on_land_all(event, now)` | Event: Land all now was pressed |
| `MissionControl.land_all_now(now)` | Works in every stage. Before Start it goes to every drone that says it is armed. |
| `MissionControl._observe(d, now)` | Stores what a drone said about itself |
| `MissionControl._on_status(event, now)` | Event: status from a Pi |
| `MissionControl._on_contact(event, now)` | Event: a link works in both directions |
| `MissionControl._on_telemetry(event, now)` | Event: data from a Pixhawk |
| `MissionControl._on_checks(event, now)` | Event: new ready check results |
| `MissionControl._on_verified(event, now)` | Event: result of a read-back |
| `MissionControl._on_video(event, now)` | Event: live video arrived |
| `MissionControl._on_confirmed(event, now)` | Event: a drone received an order |
| `MissionControl._on_refused(event, now)` | Show the reason, drop the order and plan again. |
| `MissionControl._on_person(event, now)` | Event: a scout found a person |
| `MissionControl._on_strip_result(event, now)` | Event: a strip was covered or missed |
| `MissionControl._on_delivery(event, now)` | Event: the X8's delivery result |
| `MissionControl._on_extra_person(event, now)` | Event: the X8 saw someone who was not on the list |
| `MissionControl._too_early(event, now)` | Ignores reports from before the mission |
| `MissionControl._on_full_state(event, now)` | Event: a drone's full state after a restart |
| `MissionControl._on_restarted(event, now)` | Event: the program on a drone restarted |
| `MissionControl._on_picture(event, now)` | Event: a detection picture arrived |
| `MissionControl._on_picture_result(event, now)` | Event: the bigger model's answer |
| `MissionControl._on_proof(event, now)` | Event: a proof picture arrived |
| `MissionControl._update_contact(now)` | Lost means neither link got through both ways for 30 s. The drone counts the same 30 s. |
| `MissionControl.has_left_pad(d)` | At full height and at least 15 m from the pad. |
| `MissionControl.launch_result(d)` | Clear, NotLaunched or Unknown. None while it is not decided yet. |
| `MissionControl._launch_next(pad_unused, now)` | Launch the next drone that is waiting, or go on with a countdown. |
| `MissionControl._wait_until_ready(d, problems, now)` | Waits 10 s for a drone that is suddenly not ready, then skips it |
| `MissionControl._stop_countdown(d)` | Stops a launch countdown and frees the pad |
| `MissionControl.launch(d, now)` | Take the pad and ask for the launch. From here only the drone itself can say what happened. |
| `MissionControl._follow_launch(d, now)` | DIAGRAMS.md 2.2, driven only by what the drone says. Silence never means disarmed. |
| `MissionControl._set_launch(d, state, now)` | Changes the launch state of a drone |
| `MissionControl._not_launched(d, reason, now)` | Locked until it is fixed and Launch is pressed. |
| `MissionControl._landed(d, now)` | Resets a drone that landed and disarmed |
| `MissionControl.time_left(d, now)` | Seconds until this drone has to start flying to its waiting point, to be there at 26:00. |
| `MissionControl._update_stage(now)` | Moves between Recovering, Running, Finishing and Done |
| `MissionControl._finish(reason, now)` | Stop new work. Landings, results and tracking go on. |
| `MissionControl._stop_launches()` | Cancels launches that have not started |
| `MissionControl.finish_mission(now)` | Send every drone home that is not on its way. The X8 finishes its delivery first. |
| `MissionControl._send_home(now)` | Repeat the order that ends the mission until it is seen to happen. Also while Recovering. |
| `MissionControl.recover(now)` | Ask every drone for its full state. No new work until all answered, or 15 s passed. |
| `MissionControl._stop_countdown_if_waiting(d)` | Stops the countdown of a drone that still waits to launch |
| `MissionControl._recovered(now)` | Go on with the mission, and send again what the drones still miss. |
| `MissionControl.report()` | Every survivor with position, pictures and delivery, and how the mission went. |
| `MissionControl._save_report()` | Writes report.json |
| `_check(event)` | NaN or infinity anywhere would spread into positions and orders. |
| `_is_finite(value)` | True if a message holds only real numbers |

## `gcs/mission_planner_bridge.py`, 119 lines

One-way MAVLink 2 telemetry bridge to Mission Planner during Wi-Fi loss.

| Function | What it does |
|---|---|
| `_ByteSink.write(data)` | Passes the packed bytes on |
| `MissionPlannerBridge._encoder_for(sysid)` | The MAVLink packer for one drone ID |
| `MissionPlannerBridge.forward(status)` | Send one drone's LoRa status on while its Wi-Fi is down. `status` is the drone's entry in MissionState plus "drone". False if Wi-Fi works, or if the drone has not said its mode and whether it is armed. |
| `MissionPlannerBridge.close()` | Closes the connection |

## `gcs/mission_state.py`, 323 lines

Everything the GCS knows, saved to disk before anything acts on it.

| Function | What it does |
|---|---|
| `new_launch()` | An empty launch record |
| `new_drone()` | An empty drone record |
| `new_state()` | An empty mission state |
| `MissionState.drone(d)` | The record of one drone |
| `MissionState.settings()` | The mission settings of the plan |
| `MissionState.config(d)` | The settings of one drone |
| `MissionState.position(d)` | Where a drone is, or nothing if unknown |
| `MissionState.update(change)` | Change fields. {"drones": {"1": {"lost": True}}} or {"pad": {"user": None}} or {"stage": "Ready"}. |
| `MissionState.set_drone(d)` | Changes one drone's record |
| `MissionState.set_launch(d)` | Changes one drone's launch record |
| `MissionState.note(now, text)` | Add a line to the message list on the screen. |
| `MissionState.save()` | Write to a new file, then swap it in, so a crash never leaves half a file. |
| `MissionState.load()` | Read the last saved state. False if there is none. |
| `MissionState.release()` | Save, and only then hand over the commands that depend on what was saved. |
| `MissionState.order(d, kind, now)` | Ask a drone for something. The links repeat it until it is confirmed, so this is called once. False if the drone refused the same kind of order a moment ago. Then nothing is sent. |
| `MissionState.cancel(d)` | Stop repeating orders that were not confirmed yet. The drone may still have received them. |
| `MissionState._drop(d, kinds)` | Stops older orders that a new one replaces |
| `MissionState.ensure(d, kind, now)` | Order something unless it is already on its way. Asks again if it was confirmed but did not happen. |
| `MissionState.answer(d, number, status, now)` | Store "confirmed" or "refused" for an order. Returns its type, or None if it is no longer wanted. |
| `MissionState.order_status(d, kind)` | Requested, confirmed, refused or dropped |
| `MissionState.silent_s(d, now)` | Seconds since a drone was last heard |
| `MissionState.flying(d, now)` | True unless the drone is known to be down, or its battery must be empty by now. |
| `MissionState.empty_at(d)` | Latest moment the battery can last, counted at hover power with nothing kept in reserve. |
| `MissionState.watts(d, kits)` | Estimated power with this many kits |
| `MissionState.percent_for(d, seconds, kits)` | Estimated battery use for a time in the air |
| `MissionState.fly_s(d, a, b)` | Estimated flight time between two points |
| `MissionState.land_s(d)` | Estimated landing time |
| `MissionState.waiting_point(d)` | A drone's waiting point |
| `MissionState.home_s(d, start)` | Seconds to fly to the waiting point. |
| `MissionState.elapsed(now)` | Mission time in seconds |
| `MissionState.is_safe(path)` | True if a path stays inside the fence |
| `MissionState.nearest_inside(point)` | The point itself, or the nearest point inside the fence. |
| `write_file(path, text)` | Writes a file so that a crash never leaves half of it |

## `gcs/pad.py`, 212 lines

Who may use the pad: one drone or one person at a time (DIAGRAMS.md 2.7 and 3.5).

| Function | What it does |
|---|---|
| `Pad.user()` | Who is using the pad now |
| `Pad.status()` | Free, Launching, Landing, Loading or Blocked. |
| `Pad.alarm()` | LEAVE THE PAD, with a sound. |
| `Pad.take(d, why, now)` | Reserves the pad |
| `Pad.free()` | Frees the pad |
| `Pad.run(now, may_order)` | Blocking and freeing happen in every stage. New permissions only when orders are allowed. Returns True if nobody needs the pad, so the next drone can launch. |
| `Pad.block(now, may_order)` | Keep the pad blocked for every drone that comes without permission, and hold the one that is landing. |
| `Pad._blocks(d, now)` | Why a drone blocks the pad, if it does |
| `Pad.lost_minute(d, now)` | True if this minute or the next one belongs to this lost drone, so the pad is kept free for it. |
| `Pad._own_minute(d, now)` | True in the first 10 s of a drone's own landing minute |
| `Pad.next_to_land(now)` | X8 first, then the lowest battery. |
| `Pad._is_waiting(d, now)` | True if a drone is at its waiting point and wants to land |
| `Pad._wants_to_land(d, now)` | True if a drone says it waits to land and has no new work |
| `Pad._x8_is_close(now)` | The X8 still lands first (with both links lost it may wait up to 170 s for its slot), so the pad stays free when it arrives within one landing. |
| `Pad._follow_landing(now, may_order)` | Follows a landing until disarmed or sent back |
| `Pad.safe_to_approach(d, now)` | The drone itself says it is disarmed, right now, and nothing was asked that could arm it. |
| `Pad.safe_to_load(now)` | Safe to approach the X8, and no scout is due within 2 minutes. Checked all the time for the screen, also while someone is loading. |
| `Pad._watch_loading(now)` | Warn the person when a drone has to come back. It waits up to 2 minutes for them to leave. |

## `gcs/planner.py`, 744 lines

Mission area planner for RescueSwarm.

| Function | What it does |
|---|---|
| `_require_polygon(boundary)` | Checks the boundary is a usable shape |
| `_close_ring(coords)` | Makes the last point equal to the first |
| `_poly_to_ring(geom)` | Shape to a list of points |
| `_poly_len(pts)` | Length of a path |
| `make_geofence(boundary, margin_m, pad)` | Shrink `boundary` inward by `margin_m` and return a closed [x, y] fence ring. |
| `_split_at_angle(poly, pad, theta)` | Cuts the area with one line through the pad |
| `_equal_split_candidates(poly, pad)` | Finds the cuts that give two equal halves |
| `safe_route(start, end, fence, safety_inset_m)` | Return shortest polyline from `start` to `end` staying strictly inside `fence`. |
| `_iter_lines(geom)` | Goes through all lines of a shape |
| `_clip_strips(sector_poly, scan_clip, angle_deg, spacing_m, pad, fence_poly)` | Makes parallel strips and cuts them at the edge |
| `_footprint_wh(height_m, focal_px)` | Width and depth of ground in one image |
| `_swept_rect(start, end, footprint_w_m, footprint_h_m)` | Ground that the camera sees along one strip |
| `_unseen_area_m2(target_poly, strips, footprint_w_m, footprint_h_m)` | Ground that no strip sees |
| `_check_sector_strips(scan_clip, strips)` | Checks the strips fit their sector |
| `_estimate_time_s(strips, fence_poly, pad, height_m, speed_mps, climb_mps, turn_s)` | Estimated search time |
| `_candidate_angles(poly, step_deg)` | Strip angles to try |
| `make_strips(sector, angle_deg, spacing_m, end_margin_m, boundary, fence, pad, speed_mps, height_m, climb_mps)` | Generate clipped lawnmower strips inside `sector`, optimizing angle if `angle_deg` is None. |
| `make_waiting_points(fence, pad, radius_m, min_radius_m, drone_ids)` | Place separated waiting points inside `fence`, never closer than `min_radius_m` (15 m). |
| `strips_to_mission(strips, height, speed)` | Build ArduPilot Auto mission: home, takeoff, speed, own strips, gate, helper strips, end gate. |
| `_validate_connectors(mission, strips, own_sector, fence_poly, waiting_pt, pad_xy)` | Verify every flown mission connector and waiting return; report any non-direct dynamic jumps. |
| `_setup_payload(data)` | The fields that go into the setup data |
| `recompute_checksum(data)` | Deterministically compute the setup checksum over setup_data fields (excluding checksum). |
| `setup_data(plan)` | Extract the canonical setup bundle sent to every drone Pi, with verified checksum. |
| `make_plan(boundary, origin, settings, drones)` | Create a validated JSON-serializable mission plan from closed [x, y] boundary and configs. |

## `gcs/radio_schedule.py`, 49 lines

Whose turn it is on LoRa. A drone speaks on LoRa only after it was called.

| Function | What it does |
|---|---|
| `RadioSchedule.poll_drones()` | Calls one drone after the other, all the time. |
| `RadioSchedule._next()` | An abort that a drone did not get yet goes first, then the drone that waited longest. |
| `RadioSchedule.poll(d)` | One turn: at most one queued message, the call, then the drone's report and status. |

## `gcs/strip_manager.py`, 300 lines

Who flies which strip (DIAGRAMS.md 2.5).

| Function | What it does |
|---|---|
| `StripManager.all()` | All strips |
| `StripManager.make_table()` | Fresh strip table from the plan. A strip no scout can safely fly and come back from is not covered. |
| `StripManager.mark_strip(number, status, owner)` | Changes the status and owner of a strip |
| `StripManager.strip(number)` | The plan's data for one strip |
| `StripManager.owned(d)` | The strips that belong to a scout |
| `StripManager.finished()` | True when every strip is done or given up |
| `StripManager.settled(d)` | True when the scout's status showed the newest list. |
| `StripManager.send_list(d, numbers, now)` | Send a scout its complete list with a new plan number. |
| `StripManager.first_list(d, now)` | The list for a scout on the pad: its own strips that are left, or one free strip of the other sector. |
| `StripManager.work_list(d, now, again)` | The strips that fit in the battery and the time left. `again` includes its finished ones when none is left. |
| `StripManager.give_list(d, now, again)` | Sends that list |
| `StripManager.check_plan(d, now)` | The only place where a strip changes hands: the scout itself showed the new plan number. |
| `StripManager.list_refused(d)` | The scout still holds its old list. |
| `StripManager.free_strips(d)` | Free all unfinished strips of a scout that landed, is on its way home or was lost. |
| `StripManager.observe(now)` | Follows which strip each scout flies, and frees strips of lost ones |
| `StripManager._started(d, n)` | A scout started a strip |
| `StripManager.add_result(d, number, covered, percent, now)` | The scout's answer for one strip. Ground that was covered counts, whoever covered it. |
| `StripManager.restore(d, done, now)` | Full state of a scout: a strip it has left is either done or has to be flown again. |
| `StripManager.run(now)` | Keep the lists right and give work to a scout on its last strip. |
| `StripManager._give_work(d, now)` | Gives one scout its next work, or sends it home |
| `StripManager.help_other_scout(helper, now)` | Give the farthest strip that is free, or start taking one from the other scout. Returns that strip, or None if there is nothing for this scout. |
| `StripManager._free()` | Strips that nobody flies and that are on nobody's list. |
| `StripManager._pick(d, numbers, now)` | The strips this scout can fly, farthest first. |
| `StripManager._reachable(d, at, n)` | The scout flies straight to the strip and straight home, so both lines must be inside the fence. |
| `StripManager._current(d)` | The strip the scout is on, as a list of one or none. |
| `StripManager._next_free_place(d)` | Where the scout will be when it has flown everything it has. |
| `StripManager._work_s(d, longest)` | Seconds until the scout has flown everything it has. Its status does not say if it is already on the strip or still on the way to its start. `longest` assumes it is on the way. |
| `StripManager.enough_battery(d, number, now)` | It can finish its work, fly this strip too, wait its turn and land, and is back by 26:00. |
| `StripManager._can_work(d, now)` | In the air and listening. A scout at its waiting point can still go back to work. |
| `StripManager.searching(now)` | True while a scout is searching or about to launch. |
| `StripManager.due_in(d, now)` | Seconds until this scout may need the pad. 0 if it could come at any moment. |

## `gcs/survivors.py`, 215 lines

The survivor list: positions, how sure we are, and where the kit is (DIAGRAMS.md 2.6).

| Function | What it does |
|---|---|
| `load_model(file)` | The bigger detection model. Runs in its own process, see check_image(). |
| `check_image(image, model, min_confidence)` | Run the bigger model on one picture (a path or an array). Class 0 is a person. Raises if the picture cannot be read. That is not the same as seeing nobody. |
| `Survivors.all()` | All survivors |
| `Survivors.open(status)` | Survivors of this status that still need a kit and can be put on the X8's list. |
| `Survivors.delivered()` | Number of kits delivered |
| `Survivors.set_status(sid, status)` | New, Confirmed or Doubtful |
| `Survivors.set_job(sid, job)` | Open, Queued, Active, Delivered, NotFound or Unknown |
| `Survivors.add_report(report, now)` | Main entry for every detection. Returns the survivor's ID, or None if it was thrown away. report: id ("1-07"), drone, time, confidence, and the fields of geotag.report_position(). |
| `Survivors.is_possible(position)` | Rejects points outside the area or near the pad |
| `Survivors.find_match(position, report)` | Nearest known survivor within 5 m. Two people in the same image are never the same survivor. |
| `Survivors.merge(survivor, report_id, sighting)` | Join a sighting. Each report counts once, with its best sighting, the middle of the image counts most. |
| `Survivors._create(sid, position, now, status, drone)` | Adds a new survivor |
| `Survivors.add_picture(report_id, path, image_time, now)` | A picture arrived. It can be earlier than its report. |
| `Survivors.add_result(report_id, person, image_time, now)` | The bigger model's answer for a picture taken at image_time. |
| `Survivors.add_failure(report_id, image_time, now)` | Marks a failed picture check so it becomes Doubtful instead of confirming or waiting for timeout. |
| `Survivors.run(now)` | Marks survivors whose picture did not arrive in time as Doubtful (never Confirmed automatically). |
| `Survivors._judge(sid, now)` | Set New, Confirmed or Doubtful from the pictures of all its reports. A missing picture, failed or absent model, timed-out check, or "no person" answer becomes Doubtful. |
| `Survivors.add_extra_person(report, now)` | The X8 saw someone who was not on its list. It only knows 3 targets, so compare with all. New extra people start as Doubtful. |
| `Survivors.set_final_position(sid, position)` | Use the X8's own position once it was centred over the person. |
| `Survivors.drop_point(survivor)` | Where the X8 goes: the person, or the nearest point inside the fence. |

## `gcs/screen/server.py`, 154 lines

FastAPI GCS operator screen, media streaming, and action server.

| Function | What it does |
|---|---|
| `_is_loopback_request(request)` | True if the request comes from this laptop |
| `_is_allowed_origin(request)` | Rejects requests from other web pages |
| `create_app(runtime)` | Create the FastAPI GCS operator & media app and attach `runtime` synchronously. |

## `shared/camera_math.py`, 41 lines

Where a point in a straight-down camera image is on the ground. Used by the GCS and the X8.

| Function | What it does |
|---|---|
| `pixel_to_metres(x, y, height, tilt, focal_px)` | Metres (right, ahead) of the drone for image point (x, y), assuming flat ground. x grows to the right and y downwards, and the top of the image points ahead. tilt is (roll, pitch) in degrees, with ArduPilot signs: right side down and nose up are positive. Raises ValueError for anything that cannot be a real measurement. |

## `shared/geo.py`, 165 lines

Local tangent-plane geometry helpers for RescueSwarm (pure Python, no Shapely required).

| Function | What it does |
|---|---|
| `_radii_at_lat(lat_deg)` | Return (M, N * cos(lat)) in metres per radian at latitude `lat_deg`. |
| `to_metres(lat, lon, origin)` | Convert GPS [lat, lon] into local [x, y] metres (East, North) from `origin`. |
| `to_gps(x, y, origin)` | Convert local [x, y] metres (East, North) back into GPS [lat, lon]. |
| `distance(a, b)` | Euclidean 2D distance in metres between two [x, y] points. |
| `_extract_ring(fence)` | The fence as a list of points |
| `polygon_area_m2(ring)` | Return polygon area in square metres using the shoelace formula. |
| `_on_segment(px, py, ax, ay, bx, by)` | True if a point lies on a line |
| `_point_in_or_on(px, py, poly)` | True if a point lies inside or on the edge |
| `_segment_inside(ax, ay, bx, by, poly)` | True if a whole line stays inside |
| `is_inside(path, fence)` | Return True iff the entire `path` (points or polyline) lies inside or on `fence`. |

## `shared/links.py`, 200 lines

One side of the two links between the GCS and one drone. Used by both, no networking in here.

| Function | What it does |
|---|---|
| `next_session(file)` | One higher at every program start, and on disk before it is used, so old numbers never look new. |
| `is_newer(a, b, size)` | True if counter value a comes after b, also when the counter wrapped in between. |
| `Links._forget_peer(session)` | Starts fresh after the other side restarted |
| `Links.expect(session)` | The other side told its session during setup, for example after its counter was lost. |
| `Links.queue_until_confirmed(message, urgent)` | Returns the number of the message. ValueError if it can never be sent. |
| `Links._stamp(message)` | Adds drone, session and number |
| `Links.cancel(numbers)` | Stops repeating messages that are no longer wanted |
| `Links.waiting()` | Messages that were not confirmed yet, by number. |
| `Links.due(link, now, limit)` | Queued messages for this link, urgent ones first, then those that waited longest. |
| `Links.has_urgent(link)` | An urgent message that was never sent on this link. |
| `Links.beat(message, link, now)` | A call or status. It carries confirmations, and which links we hear the other side on. |
| `Links.receive(data, link, now)` | ValueError for damaged bytes or another drone's message. An old or repeated message returns nothing new. |
| `Links._beat_arrived(message, link, now)` | Handles a call or status |
| `Links._arrived(message, link, now)` | Handles every other message once |
| `Links.confirm(message)` | Call it when the message is stored safely. From then on it is never repeated. |
| `Links._confirm_again(number)` | Confirms a message a few more times |
| `Links.refuse(message, reason)` | Answers an order with "refused" and the reason |
| `Links.is_heard(link, now)` | True if something arrived on this link in the last 3 s |
| `Links.both_lost(now, limit_s)` | True only when neither link got through both ways for the time limit. |

## `shared/logger.py`, 21 lines

Writes everything to one log file per run, one JSON object per line.

| Function | What it does |
|---|---|
| `Logger.write(now, kind, data)` | Adds one line to the log |
| `Logger.close()` | Closes the log |

## `shared/lora_link.py`, 114 lines

The LoRa board on USB.

| Function | What it does |
|---|---|
| `encode(data)` | COBS: no zero bytes inside, so a zero always ends a packet. |
| `decode(frame)` | One frame without its closing zero. ValueError if bytes are missing. |
| `LoraLink.is_open()` | True if the board is connected |
| `LoraLink.send(data)` | False if the board is not there. |
| `LoraLink.receive()` | The next packet, or None. |
| `LoraLink.close()` | Closes the board |
| `LoraLink._drop(board)` | Lets go of a board that was unplugged |
| `LoraLink._read()` | Reads packets in its own thread |

## `shared/messages.py`, 345 lines

Our own messages as a few bytes. The same bytes go over LoRa and Wi-Fi.

| Function | What it does |
|---|---|
| `program_version()` | The same on two computers only if their shared/ files are the same. |
| `kind(message)` | What the rest of the program calls it: an order by its own name, anything else by its type. |
| `pack(message)` | Message to bytes. ValueError if something does not fit, so nothing is ever cut off silently. |
| `unpack(data)` | Bytes to message. ValueError for anything damaged, foreign or unknown. |
| `_Reader.take(form)` | Reads the next values from the bytes |
| `_metres(value)` | Metres to steps of 0.1 m |
| `_from_metres(value)` | Steps of 0.1 m to metres |
| `_or_none(value, none)` | A value, or the code for "unknown" |
| `_id(text)` | "1-07" in 2 bytes: 2 bits for the drone and 14 for its counter. |
| `_from_id(value)` | 2 bytes back to a survivor ID |
| `_choice(value, names)` | A code back to its name |
| `_pack_confirmed(m)` | The confirmed numbers inside a call or status |
| `_unpack_confirmed(r)` | The confirmed numbers inside a call or status |
| `_pack_call(m)` | Packs a "call" message |
| `_unpack_call(r, d)` | Bytes to "call" message |
| `_pack_order(m)` | Packs a "order" message |
| `_unpack_order(r, d)` | Bytes to "order" message |
| `_pack_kits(m)` | Packs a "kits" message |
| `_unpack_kits(r, d)` | Bytes to "kits" message |
| `_pack_strip_list(m)` | Packs a "strip list" message |
| `_unpack_strip_list(r, d)` | Bytes to "strip list" message |
| `_pack_targets(m)` | Packs a "targets" message |
| `_unpack_targets(r, d)` | Bytes to "targets" message |
| `_pack_status(m)` | `armed`, `mode`, position and battery are None when the Pi does not hear its Pixhawk. |
| `_unpack_status(r, d)` | Bytes to "status" message |
| `_pack_person(m)` | Packs a "person" message |
| `_unpack_person(r, d)` | Bytes to "person" message |
| `_pack_strip_result(m)` | Packs a "strip result" message |
| `_unpack_strip_result(r, d)` | Bytes to "strip result" message |
| `_pack_delivery(m)` | Packs a "delivery" message |
| `_unpack_delivery(r, d)` | Bytes to "delivery" message |
| `_pack_extra_person(m)` | Packs a "extra person" message |
| `_unpack_extra_person(r, d)` | Bytes to "extra person" message |
| `_pack_full_state(m)` | Packs a "full state" message |
| `_unpack_full_state(r, d)` | Bytes to "full state" message |
| `_pack_refused(m)` | Packs a "refused" message |
| `_unpack_refused(r, d)` | Bytes to "refused" message |
| `_reason(code)` | A code back to the reason text |

## `shared/settings.py`, 48 lines

Settings loader for RescueSwarm YAML configurations.

| Function | What it does |
|---|---|
| `load_settings(file)` | Load a YAML settings file and return its top-level mapping. |
| `load_drones(config_dir)` | Load all drone YAML configs keyed by string MAVLink system ID ('1', '2', '3'). |
| `load_mission_bundle(config_dir)` | Load (mission_settings, drones_by_id) from `config_dir`. |

## `gcs/screen/ui/src/`

The browser part, in React. `main.jsx` holds the pages and top bar, `Setup.jsx`, `Flight.jsx`, `Map.jsx` and `Report.jsx` the pages themselves, `gcs.js` the connection to the GCS and the survivor wording, and `style.css` the look. `npm run build` in `gcs/screen/ui` writes `gcs/screen/dist/`, which `server.py` serves.
