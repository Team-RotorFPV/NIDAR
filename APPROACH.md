# RescueSwarm approach

Agreed steps only. Each step is added once the team settles it.

## Fleet and links

- 2 scout quads, 1 X8 carrier, all with Pixhawks running ArduPilot. Specifications are in [DRONES.md](Documents/DRONES.md).
- Our own GCS software runs the mission. Mission Planner only monitors.
- Wi-Fi carries video and full MAVLink. Our own GCS messages go over LoRa and Wi-Fi at the same time.
- One link down: the mission continues on the other. A drone goes into lost-link failsafe only when both are down.
- Safety pilots use 2.4 GHz ExpressLRS.
- Wi-Fi runs on 2.4 GHz, decided by the team. It shares the band with ExpressLRS. Suggested: channel 1, 20 MHz wide.

## Step 1: Load the area and upload the plan (agreed)

Everything here happens over Wi-Fi, because the drones are next to the laptop.

1. Copy the KML to the laptop and load it into our GCS.
2. The GCS makes one geofence for the whole area, about 3 m inside the real boundary. The pad must still be inside it.
3. The GCS uploads that same geofence to all three Pixhawks.
4. The GCS splits the area into two equal sectors with a line through the pad.
5. The GCS cuts each sector into lawnmower strips, numbered from near the pad to far away.
6. Each scout gets its own strips first and the other sector's strips after them, saved on its Pixhawk as a mission for Auto mode.
7. The X8 gets the geofence but no strips. It flies in Guided mode, because its targets are not known yet.
8. The GCS clears old fences and missions before uploading, then reads the new ones back and compares them.

Sectors are work assignments, not geofences. A scout must be able to enter the other sector to help.

Strip rules:

- Use the strip angle with the shortest flight time, including turns.
- Space all strips 19 m apart, so either scout can fly any strip with at least 20% overlap.
- Put the first strip half a spacing from the edge.
- End strips 5 m before the boundary, so the camera still sees the edge.
- If a strip would cross outside the boundary, cut it in two.
- Every other path is checked against the fence too: between strips, to survivors and back home.

The 19 m comes from the 7-inch scout at 25 m. If the heights or the camera change, it changes too.

## Step 2: Launch (agreed)

Before Start:

- All three drones sit inside the 3.66 m pad. The X8 is in one corner, the scouts in the two corners next to it.
- The X8 carries 5 kits. The other 5 wait at the pad for a reload.
- Each Brio 100 has its exposure fixed. Its focus and viewing angle cannot be changed.
- Start stays locked until every drone reports ready: GPS, battery, LoRa, Wi-Fi video, geofence and mission.

After Start is pressed once:

1. The 9-inch scout takes off first, climbs to 30 m, then flies to its first strip.
2. The 7-inch scout takes off about 18 s later, once the GCS sees the first scout has left the pad area. It climbs to 25 m.
3. Both scouts fly their strips in Auto mode at 6 m/s, from near the pad outward.
4. The X8 waits on the pad, disarmed. At the first confirmed survivor the GCS arms it. It climbs to 20 m and flies in Guided mode.

| | 9-inch scout | 7-inch scout | X8 |
|---|---|---|---|
| Height (proposed, team to confirm) | 30 m | 25 m | 20 m |
| Ground width seen | 29 m | 24 m | Not decided |
| Strip spacing | 19 m | 19 m | None |
| Standing person from above, 1280 px image | 22 px | 26 px | Not decided |
| Scan time (simulated) | about 8.2 min | about 8.2 min | None |

The heights went up by 5 m when the camera changed from the Brio 4K to the Brio 100, which has a narrower view.

If a drone is not ready (agreed):

- The drones that are ready launch anyway. A working scout searches its own sector first.
- The other drone stays locked and disarmed while it is being fixed. It can launch later with one button on the GCS. The team treats this as starting the mission, not as manual control.
- When the working scout finishes its own sector, the GCS gives it the missing scout's strips one at a time, starting with the farthest. Nobody has to decide that the other scout is out for good.
- If the fixed scout launches later, it flies only the strips that are still left, starting near the pad.
- The same applies to the X8. Until it launches, survivors wait in the queue.

Assumptions to check:

- **Reloading is allowed.** The RescueSwarm brief bans adding payloads after the mission starts, and rule 4.35 allows reloading only "where permitted". The team chose to assume it is allowed. Ask the organisers.
- The webcam is a Logitech Brio 100: 1080p at 30 images per second, 58 degrees diagonal (about 52 x 30 degrees), fixed focus, 75 g without cable.
- Flight times are calculated, not flown: 9-inch 26.5 min, 7-inch 21.5 min, X8 15.3 min with 5 kits.
- Nothing on the field is taller than about 15 m. If it is, raise all three drones by the same amount.

## Step 3: Search (agreed)

1. Scouts fly their strips without stopping. When one sees a person, it reports them and keeps going.
2. The GCS marks every strip as waiting, flying, done or NotCovered. A strip picture counts only when taken over the strip (between its ends and within half the strip spacing to the side). A strip that was not covered is flown once more by either scout; after a second failure it is marked NotCovered, and only the operator can reopen it.
3. When a scout finishes early, the GCS gives it the farthest unflown strip from the other sector. This happens only if the other scout has at least two strips left and the helper has enough battery to fly the strip and return.
4. To avoid double work, the GCS removes the strip from the first scout, waits for confirmation, then gives it to the helper.
5. If a scout fails or returns early, the other scout gets its unfinished strips, as far as its battery allows.
6. If a scout runs low on battery, it returns home while it can still wait 2 minutes for its turn to land, even in the middle of a strip. The other scout flies that strip again from the start.
7. When nothing is left, each scout flies home at its own height and lands in its own corner.

ArduPilot settings this needs:

- Low-battery action set to return home (`BATT_FS_LOW_ACT`), with the trigger level set from a real flight test.
- Return height set per drone to its own flying height, so drones stay 5 m apart on the way back.

## Step 4: Detect (agreed)

On each scout's Pi 5, while it flies its strips:

1. The Brio 100 points straight down, wide side across the flight direction, 1280 x 720.
2. The Pi always takes the newest image and skips any it was too slow for. It needs at least 2 images per second.
3. For each image, the Pi saves the drone's GPS, height, heading and tilt at that moment.
4. YOLO26n looks for one class only, a person.
5. A person must appear in at least 2 images before the scout reports them.
6. Images taken while turning are ignored.
7. The Pi sends the detection over both links and repeats it until the GCS confirms.
8. The Pi sends the image over Wi-Fi.
9. The scout keeps flying its strip.

The Pi does not calculate the person's position. The GCS laptop does.

Detection message, about 20 bytes:

- ID, time, confidence
- Drone GPS, height, heading, tilt
- Where the person is in the image (x and y)

How the GCS gets the position:

1. Work out metres per pixel from the height. At 25 m this is about 1.9 cm.
2. Turn the person's distance from the image centre into metres right and forward.
3. Correct for tilt, rotate by the heading, and add the result to the drone's GPS.

These numbers go as their own message over both links, not only inside the image, so the geotag still works if Wi-Fi drops.

Training: public aerial datasets first (VisDrone, HERIDAL, SARD), then our own footage with people standing, sitting and lying at all angles.

Open: whether the Brio 100 allows manual exposure on Linux. To be checked later.

## Step 5: Confirm and geotag (agreed)

All on the GCS laptop, with no operator input:

1. Calculate the person's position for every report.
2. Throw out anything outside the boundary or around the pad.
3. Run a bigger detection model on the image the scout sent.
4. Merge reports within about 5 m of each other. Two people in the same image always stay separate.
5. Average repeat sightings, giving more weight to those near the middle of the image.
6. Show each survivor on the map with a number and image.
7. When the X8 is centred over the person, replace the geotag with the X8's own position.

Stages: New, Confirmed, Assigned to X8, Delivered. If the X8 finds nobody, the survivor is marked Not found and the kit is kept.

If Wi-Fi is down there is no image to check, so after 3 s the survivor becomes Doubtful (never Confirmed automatically), and the X8 checks it last after the scouts finish and no reachable Confirmed survivor is left.

Doubtful survivors (the scout says person, and the laptop disagrees, no picture arrives, or the picture model fails or is absent):

- Never deleted. The X8 visits them last, only after the scouts finish and no reachable Confirmed survivor is left, if battery and time allow. It looks for a person first and only drops if it sees one; a delivery makes the survivor Confirmed. The screen calls one "Rejected node" if the laptop sees no person in the picture, and "Unconfirmed node" if the laptop could not check it. They have their own numbers, so the confirmed nodes stay 1, 2, 3.
- The rules allow at most 10 survivors. If the total is above 10, some must be false. If it is 10 or below, the doubtful ones could still be real or false, so the X8 checks them.
- Once 10 kits have been delivered to people the X8 has seen, the mission is done and everyone returns.

## Step 6: Dispatch the X8 (agreed)

The GCS decides everything and sends targets over both links:

1. Launch at the first confirmed survivor.
2. Plan the shortest route through all confirmed survivors without a kit.
3. Re-plan whenever a new survivor is confirmed. Switch targets only if it saves enough distance. The exact distance is to be decided from testing.
4. Never interrupt a delivery once the X8 has started descending.
5. Send the next few targets, not just one, so a short loss of both links does not stop the X8.
6. Visit doubtful survivors last, only if battery and time allow.
7. Before each target, check that the X8 can reach it, deliver and return.

Reloading:

- The X8 returns to the launch pad next to the GCS, lands in its own corner and disarms. Then the magazine is swapped.
- It reloads when it has no kits left and survivors are waiting.
- It also reloads when it has 1 or 2 kits left and no survivor is waiting.

Waiting with 3 to 5 kits left and no survivor waiting (time limit proposed, team to confirm):

- Hover for up to about 60 s.
- After that, return to the pad, land, disarm and top up the kits.
- Reason: hovering uses about as much battery as flying, and going back and out again costs about 75 s of flying.

Simulated with 5 kits and one reload: the X8 is airborne for about 14 min with 10 survivors, and its battery lasts 15 to 17 min. In 20% of runs it cannot finish. Faster deliveries (35 s, X8 at 10 m/s) bring this to about 12 min and every run finishes. See DRONES.md.

## Step 7: Deliver (agreed)

The team has already designed the release mechanism. It is a free drop from 3 to 4 m.

1. The X8 arrives at 20 m above the calculated position.
2. It looks for the person. If nobody is there, it searches about 10 m around the spot. If there is still nobody, the survivor is marked Not found.
3. It centres by repeating one loop: hover, take a picture, calculate the distance to the person, move, hover again.
4. It comes down in stages, for example 20 m, 10 m, then 3 to 4 m, and repeats the loop at each stage. If it loses the person, it climbs and looks again.
5. Optical flow holds the hover steady between pictures.
6. It moves about 0.5 m to one side, so the kit does not hit the person, and saves its GPS position for the final geotag, adjusted for that move.
7. It drops one kit.
8. It takes a picture at drop height, then another at about 8 m while climbing, showing the kit near the person.
9. It climbs to 20 m, reports "delivered" over both links and leaves at once. The pictures go over Wi-Fi on the way.

If the picture shows the kit did not fall, the X8 tries the release again. If Wi-Fi is down, pictures are saved on the X8 and sent later.

If both links drop during a delivery, the X8 finishes that drop, then follows the plan it has or returns home.

Open:

- Optical flow from a dedicated sensor or from the camera.
- How far a 200 g kit bounces when dropped from 3 to 4 m.
- Which computer the X8 carries: Arduino Uno Q or Raspberry Pi.

## Step 8: Return and land (agreed)

Landing rules:

- **Return early.** Our software sends a drone home while it can still wait for its turn. The Pixhawk's low-battery return is the last resort.
- **One drone at a time.** The GCS controls the pad during the whole mission, also after "Return all".
- **Load only when it is safe.** The screen says "Safe to load" only if no scout is due within 2 minutes, and warns the person if one has to come back early.

No printed markers, because we do not know if they are allowed. Each drone lands by matching the ground to pictures it took at takeoff.

At takeoff:

1. The drone climbs straight up, with the camera pointing down.
2. It saves pictures from 1 m up to 15 m, each time the height grows by 1.4 times, and drops any picture that cannot be matched to the one below.

Coming back:

1. Scouts return when no strips are left, the X8 when no survivors are left or it needs kits.
2. Each drone flies back at its own height and waits about 20 m from the pad.
3. The GCS lets one drone land at a time: the X8 first, then the lowest battery.
4. GPS brings the drone over the pad, and it turns to its takeoff heading.
5. At each height it compares the live picture with the takeoff picture from the same height. The shift between them is how far off it is.
6. The computer sends that offset to the Pixhawk, which corrects the position while descending. Detection is switched off during landing.
7. The last metre is straight down, because the view is too close to match well.
8. It disarms, and the GCS lets the next drone land.

Matching rules:

- Match many small details, not the whole picture, because the other drones may have left or moved.
- Use the edges of the pad as an extra guide if they are visible.
- If the match is weak, the Pixhawk climbs a little and tries again, twice at most. After that it lands using GPS alone.

Problems:

- Both links lost: each drone lands in its own minute by GPS time, one drone per minute in turn.
- Very low battery: land at once, without waiting for a turn.

## Tests planned for later

**Detection speed on the Pi 5, using Gazebo footage**

1. Fly both scouts in Gazebo at 6 m/s, at 25 m and 30 m, with a straight-down camera matching the Brio 100: 1280 x 720, 30 images per second, horizontal view 51.6 degrees (0.900 rad).
2. Record the video together with time, position, height, heading and tilt, plus the true position of each person.
3. Play it on the Pi in real time, skipping any frames it cannot keep up with. Processing every frame slowly would hide a slow Pi.
4. Run for 15 minutes, with video forwarding on, and note images per second at the start and end.

Pass: at least 2 images per second at the end. If it fails, try a smaller model input, then 5 m/s.

This tests speed, timing and geotag maths. It does not prove detection accuracy, because simulated people, light and vibration are not realistic. That needs real aerial footage.

**Landing by picture matching**

Test on plain concrete, grass and a plain mat, in wind, and about 12 minutes after takeoff so shadows have moved. Also test with another drone missing from the pad.

**X8 downwash**

Check whether the X8 landing or taking off blows over a scout parked about 2 m away.

## Still open

Ask the organisers:

- Is reloading kits, and swapping the battery, allowed during the mission?
- How close must a geotag be to count as correct?
- Are safety pilots allowed in the final?

Decide or measure:

- Which computer the X8 carries: Arduino Uno Q or Raspberry Pi. It must handle centring, picture matching, LoRa and Wi-Fi.
- X8 flight time with 5 kits. Calculated as 15.3 min, to be flown.
- Scout flight time with everything fitted.
- The team's final word on the heights: 30 m, 25 m and 20 m.
- The X8 hover limit, proposed as 60 s.
- The distance saved that justifies switching targets.
- Wi-Fi range at about 350 m on 2.4 GHz with the TP-Link Archer T3U Plus adapter and the TP-Link EAP225-Outdoor access point.
- Whether ExpressLRS stays solid while Wi-Fi video runs at full load on the same band.
- Whether the Brio 100 allows manual exposure on Linux.
