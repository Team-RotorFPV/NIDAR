# RescueSwarm design review

Date: 20 December 2026. Reviewed by Claude Opus 5.5 and GPT-6.3 Astra, first separately, then Astra cross-examined the disputed points.

Reviewed: [APPROACH.md](../APPROACH.md), [SOFTWARE.md](SOFTWARE.md), [DIAGRAMS.md](DIAGRAMS.md), Rulebook 2.2, and ArduPilot documentation and source. This is a paper review. Nothing was simulated in SITL or flown, and the team has not yet picked an ArduPilot version.

References: A, S and D are APPROACH, SOFTWARE and DIAGRAMS, followed by the line number or section.

**The pattern behind most findings:** the design treats four different things as one: what the GCS asked for, what the drone acknowledged, what the Pixhawk is doing, and what physically happened. The normal mission works. The failures come when these four disagree.

## Team decisions, 20 December 2026

| Finding | Decision |
|---|---|
| 1. Reload and late launch | Accepted. The team assumes both are allowed and keeps the 5-kit reload. Not to be raised again unless the organisers rule on it. Since people will work on the pad, finding 3 has to be solved |
| 8. Kit may hit the person | Parked. The simple 0.5 m side step stays for now. Look at it again at drop testing, before flying over real people |
| 14. Overlap on handed-over strips | Decided. All strips are 19 m apart |
| 2, 3, 4. Landing | Decided. Return early, one drone at a time, load only when it is safe |
| 30. LoRa as a single point of failure | Decided. Messages go over both links, and the failsafe starts only when both are down. Written into all three documents |

## Status after the update of 20 December 2026

The line numbers below refer to the documents as they were before this update.

| Findings | Status |
|---|---|
| 2 to 7, 9 | Closed in the design |
| 10 to 23, 25, 27 to 36, 38, 39 | Closed in the design |
| 1 | Accepted by the team |
| 8 | Parked by the team |
| 24 (second kit) | Partly closed. A restart no longer causes one. A wrong picture check still can, until the mechanism has a switch |
| 26 (person cut off at 3.5 m) | Open, needs a camera test |
| 37 (15-minute bonus) | Open. The simulator reaches it in 14% of runs as written, and 66% with faster deliveries, see DRONES.md |
| Minor points | Closed, except that the sectors stay equal, because with 19 m strips both scouts now need the same time |

"Closed in the design" means the documents now describe it correctly. Nothing is proven until it runs in the ArduPilot simulator and in flight.

Two fixes differ from what the findings suggested, because a simpler way turned up:

- **17 and 18:** no mission is uploaded in the air at all. Every scout stores all strips, and the Pi only picks the next one.
- **11:** a scout whose Pi dies now returns home instead of finishing its strips. Without the Pi it has no detection, so those strips were wasted anyway.

## Critical: crash, injury, or losing the mission

### 1. The X8 plan depends on things the rules forbid (accepted by the team)

Where: A42, A161-173, S292, S448-455, S603-609.

- Brief section 3: no battery, payload or other component may be swapped, replaced or added after the mission starts. Rule 4.35 allows reloading only where the mission rules allow it, and these do not.
- Section 3 also says any operator action beyond file loading, mission start, abort or recall is manual intervention. "Loaded, launch" and the late "Launch" button are exactly that, at up to 50 points each.
- Section 6 allows no help from any other team member during troubleshooting or recovery. So nobody may swap the magazine or repair the scout.

APPROACH lists reloading as a question for the organisers, but the design has no fallback if the answer is no. With 5 kits and no reload, up to 100 points are gone.

**Fix:** make 10 kits on board the default. Keep reload as a setting that is off unless the organisers allow it in writing. Make late launch automatic when a drone's checks turn green, not a button. Recalculate X8 flight time and the 25 kg total with 2 kg of kits.

### 2. The fixed landing waits do not keep drones apart

Where: A227, S664, D 2.2, D 2.3, D 6 row 5.

Each wait starts when that drone reaches its waiting point, not at a shared time. The 9-inch scout 350 m away takes 58 s to return and waits 60 s, so it starts landing at 118 s. The 7-inch scout already near the pad waits 120 s and starts at 120 s. In a rough simulation of all three losing LoRa together, two drones shared the pad 55% of the time (assumed speeds, 48 s per landing).

The same timer also runs out when everything is healthy and the GCS is holding the drone on purpose because the pad is busy.

**Fix:** give each drone a landing window on the shared mission clock, for example T+3:00, T+4:30 and T+6:00 after link loss is detected, sized for the longest return. While the GCS is answering, the timer must keep being renewed.

### 3. A low-battery or fence return flies into an occupied pad

Where: S246, D 2.7, D 5, D 6 row 6.

"The GCS clears the pad" cannot work, because the GCS cannot stop a drone that is already landing or move a person. An X8 at 8 m still needs about 16 s to land. A scout 40 m away arrives in about 7 s.

**Fix:** add an earlier battery level, handled by our software, that sends the drone home while it can still wait its turn. The Pixhawk level then becomes the last resort. Nobody goes on the pad while any drone is flying.

### 4. "Return all" and the time limit switch off the landing queue

Where: D 3.1.

Both branches jump past "Landing queue and launches". So in the one phase when every drone needs permission to land, nobody gives it, and all three fall back to the faulty timers in finding 2.

**Fix:** recall and the time limit should stop new work only. The landing queue, drone tracking and result saving must run in every stage, including Finishing and Emergency.

### 5. The drone ignores emergency commands while the Pixhawk is returning

Where: D 3.2 against D 2.7 and S673.

If the Pixhawk is returning by itself, the loop goes straight to the heartbeat and never reads LoRa. "Land all now", the top priority in 2.7, is never seen. The same shortcut skips the landing guidance that S673 promises for low-battery returns. The LoRa-lost branch also skips "finish the delivery first".

**Fix:** every cycle, always read the Pixhawk, LoRa and vision first. Then one function picks the action from the 2.7 table.

### 6. The safety pilots are missing from the logic

Where: A10, D 2.7, D 3.2, S499-501.

If a pilot takes over by ExpressLRS, the Pi does not know. The next mode change, such as the switch back to Auto after a strip change, takes control away from the pilot.

**Fix:** any mode change the Pi did not ask for, or that the Pixhawk's failsafes do not explain, sets "pilot has control". The Pi then sends no flight or kit-release commands until it is cleared. Add it at the top of 2.7.

### 7. After a restart, real commands can be ignored

Where: D 3.2, S378-379, S533, S543.

Nothing says message numbers survive a restart.

- The GCS restarts and reuses number 12 for "Return all". The drone says "already handled", confirms it and does nothing.
- A scout's Pi restarts and calls its next person 1-01 again. The GCS treats it as a better sighting of the old 1-01, so one survivor is overwritten.
- One byte gives only 256 numbers. If every call uses one, they wrap in about 85 s.

**Fix:** add a session number that changes at every start, and save the counters to disk.

### 8. The kit can hit the person (parked by the team)

Where: A184, S350, S645, D 3.4.

Centring may be 0.3 m off and the side step is 0.5 m. Allowing 0.25 m for half a body and 0.1 m for half a kit, the worst case overlaps the person by 0.15 m. The kit lands at about 30 km/h. The rule "within about 2 m, drop anyway" is worse, because the fixed side step can move the X8 right over the person.

**Fix:** remove "drop anyway". Work out the release point from the last measured position of the person, about 0.7 to 0.8 m from the body centre, and require a low drift speed. Otherwise do not drop. Test on dummies only.

### 9. A launch with an unknown result is treated as safe

Where: S213-214, S442-446, D 2.2, D 4.1.

If a scout takes off but its replies are lost, the GCS can count it as a failed launch and mark it "locked, disarmed" while it is climbing. If it arms but never climbs, `has_left_pad()` never becomes true and the second scout never launches. `pad_is_clear()` can also stay false forever after a crash on the pad.

**Fix:** separate states for accepted, armed, climbing, clear of pad and unknown, each with a time limit. Never assume disarmed because there is silence.

## Major: points lost or behaviour broken

### Strips and search

| # | Where | Problem | Fix |
|---|---|---|---|
| 10 | D 2.4, S486-490 | No answer to "remove strip 9" is read as "not removed". If only the reply was lost, the GCS thinks the scout still has it and nobody flies it | Add an Unknown state. Ask the scout which strips it really holds |
| 11 | D 5, S416 | A scout with a dead Pi keeps flying its strips, while the GCS gives the same strips to the other scout | Track "no contact" separately from "not flying". Assume it flies its stored plan until seen landing |
| 12 | D 2.4, S481-484 | A scout that never launched cannot confirm a removal, and the "at least two strips left" rule blocks its last strip. Its sector may never be searched | Strips nobody is flying can be assigned directly, even the last one |
| 13 | S480-483 | The helper can finish a short last strip 40 s before the other scout may let go of one, then starts going home | Arrange the handover from predicted finish times, with a limited waiting state |
| 14 | A55, S483 | Strips spaced 23.2 m for the 9-inch scout leave the lower 7-inch scout only 1 m of overlap (4%, not 20%) | Simplest: space all strips at 19 m, so either scout can fly any strip. The 9-inch scan grows from about 7 to 8.5 min, the same as the 7-inch |
| 15 | A32 | Strips end 10 m before the boundary, but the camera sees only 6.8 to 8.2 m ahead. A 2 to 3 m band is never seen | Extend the strips, or add a pass along the edge |
| 16 | S475, S525 | Tilted images are skipped, and a gap over 1 s means "missed". Slowing at strip ends can cause a longer gap, so strips may be repeated with no limit. The limits are not defined. The check also misses sideways drift | Mark the ground each image really covered. Limit retries |
| 17 | S496-509 | ArduPilot resumes at the same item number in the new mission, which may be a different waypoint. Confirmed in its source | Set the next item explicitly and check it before going back to Auto |
| 18 | D 5, S499-501 | If the Pi dies during a strip change, the drone is in Guided and returns home. The table says it finishes its mission. The stored mission may be half written | Correct the table. Add a time limit, and never enter Auto on an unchecked mission |

### Boundary

| # | Where | Problem | Fix |
|---|---|---|---|
| 19 | A29-33, S349, S658 | Only strips are checked against the fence. Flights between strips, X8 routes, the 10 m search square, waiting points and straight returns are not. A dented boundary costs 20 points per crossing | One function checks every path. Look at ArduPilot's Dijkstra fence avoidance (`OA_TYPE` 2) |
| 20 | A17, S545 | A survivor within 3 m of the boundary is accepted, but the X8 cannot hover over them because the fence is 3 m inside | Keep the geotag and drop from the nearest point inside the fence if that is within 3 m |

### X8 and survivors

| # | Where | Problem | Fix |
|---|---|---|---|
| 21 | D 2.3 | Once returning, the X8 cannot accept a new survivor until it has landed | Allow Returning and Waiting to go back to Flying, except after a recall or failsafe |
| 22 | D 2.5 | If the X8's list changes from A, B, C to D, A, B, then C stays Assigned forever. A doubtful survivor that is given up becomes Confirmed and jumps the queue | Return dropped targets to their earlier status. Store confidence separately from assignment |
| 23 | D 3.3 | The battery, kit and time checks are not in the diagram that decides. There is no branch for "nobody is reachable" | Check every target before sending. The X8 checks again before descending |
| 24 | S351, S646, D 3.4 | If the picture check wrongly says the kit did not fall, a second kit drops. The same happens if the Pi dies between the drop and saving it | Save "about to drop" first. Use a sensor in the mechanism, not only the picture |
| 25 | A134, S617 | With about 2 m GPS error per axis, one person is listed twice about 20% of the time. The X8 serves "the nearest person", so two people 4 m apart can mean two kits for one and none for the other | Store the error with each report. The X8 ignores anyone within about 1.5 m of a spot it already served |
| 26 | S621 | At 3.5 m the picture is only 3.4 x 1.9 m (if the X8 also has a Brio), so a lying person is often cut off at the most important step | Add a stage at about 6 m, and test detection on partial bodies |

### Messages and links

| # | Where | Problem | Fix |
|---|---|---|---|
| 27 | S382-393 | These have no message: X8 stage, strip done or missed, strip change result, asking to land, release failed, already delivered, extra person, kits reloaded, real state after a restart. Over LoRa the GCS sees only "Guided" and cannot tell if the X8 is delivering | Write the message list from the state machines. Every change between machines needs a message |
| 28 | D 3.2 | "Check it is allowed" has no "refused" reply, so a refused command may repeat and hold up the queue | Add a refused reply with a reason, and limit retries |
| 29 | S142, S268, S410 | Positions are "metres from the pad", but no message fixes where that is. Each drone's home is a few metres different | The GCS sets one origin and sends it to all drones. The ready check compares it |
| 30 | S163-168, S415 | If LoRa drops, drones go home even if Wi-Fi works. One USB LoRa board on the laptop can end the whole mission | **Decided.** Same numbered messages on both links. Go home only if both are lost |
| 31 | D 5, D 6 row 10 | "Ask each drone its real state" after a GCS crash has no message, and the state machine has no Recovering stage | Add both. Hold new orders until every drone answers or times out |

### Restarts, landing and timing

| # | Where | Problem | Fix |
|---|---|---|---|
| 32 | D 2.6 | Vision restarts in Idle, with no path from Idle to Detect. A scout would fly on without looking. Centre to Landing is also missing | Control sends the job again after every restart |
| 33 | D 2.2 | A scout whose Pi restarts always goes to Searching, even if it was climbing or landing | Choose the state from the Pixhawk's mode, height and mission item |
| 34 | D 3.2 | The heartbeat can continue while the X8 logic is stuck, so the Pixhawk never notices | Send it only if the main logic is making progress |
| 35 | S661, S680 | The Pi cannot order a climb while the Pixhawk is in return mode | Use ArduPilot's own landing retries (`PLND_STRICT`, `PLND_RET_MAX`). Define the landing message fully, including distance |
| 36 | D 6 row 8 | From 26:00, a 90 s delivery, 300 m home, a 120 s wait and a landing ends at about 30:50 | Work out each drone's latest return time from its distance and place in the queue |
| 37 | Nowhere | The 50-point bonus for finishing within 15 minutes is not a goal anywhere. Our rough budget with a reload is 14.5 min with no retries | Set it as a goal and measure it in simulation |
| 38 | S455 | After a low-battery landing, ArduPilot normally refuses to arm, and the battery may not be swapped | A scout that lands on low battery is finished for the mission |
| 39 | S164-169 | Mission Planner "only monitors", but nothing stops it sending commands | Make its link one-way in mavlink-router. Fix the ArduPilot version, since parameter names differ |

## Minor

- A48 says the second scout leaves after about 10 s. A 30 m climb at 2.5 m/s plus 10 m of travel needs at least 14 s.
- Equal sectors do not suit unequal scouts (7 against 8.5 min). A 55/45 split finishes both at about 7.7 min.
- The pad counts as clear at 10 m in S213 but 15 m in D 6.
- A44 needs all drones ready before Start, while S422 and D 2.1 need only one scout. Rule 8.8 needs at least two drones.
- A late, worse sighting can overwrite a better one. Give each sighting a quality value.
- Rename `send_until_confirmed()` to `queue_until_confirmed()`, so nobody writes it as a blocking call.
- S302 says image work can never delay a command, but S306 puts Wi-Fi sending in the control process. Move it out. (Not cross-checked by Astra.)
- `RTL_ALT` is a minimum height. The 5 m bands hold in normal flight but not near the pad, where drones cross them.

## What is sound

- The GCS decides, and the drones can fly on their own. Scouts carry their whole mission.
- Separate control and vision processes, and using the drone's position at image time.
- Taking a strip away before giving it to the helper. Only the unknown case is missing.
- The LoRa airtimes, camera footprint, tilt error, scan times and route count were recalculated and are right.
- `AUTO_OPTIONS` 3, `FS_GCS_ENABLE` 1 and `FS_OPTIONS` 15 do what the documents say for the cases listed.

## Order to fix

1. Landing: shared clock, queue always running, early battery return, nobody on the pad unprotected (2, 3, 4, 36).
2. Launch states (9).
3. One priority function on the drone, including the safety pilot (5, 6).
4. Messages: session numbers, missing messages, shared origin (7, 27 to 29, 31).
5. One kit per person (24, 25).
6. Strip ownership and coverage (10 to 18).
7. Test every failure in SITL, alone and in pairs.
