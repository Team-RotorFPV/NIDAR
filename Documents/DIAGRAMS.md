# RescueSwarm diagrams

Version of 20 December 2026. These go with [SOFTWARE.md](SOFTWARE.md). Drone numbers and Pixhawk settings are in [DRONES.md](DRONES.md). If a diagram and the text disagree, the diagram is newer.

## 1. Data flow

### 1.1 Whole system

```mermaid
flowchart LR
  KML[KML file] --> GCS
  subgraph Laptop
    GCS[GCS program]
    MP[Mission Planner]
    SCR[Screen]
    DISK[(State on disk)]
    GCS <--> DISK
    GCS --> SCR
    SCR -->|buttons| GCS
  end
  subgraph Drone[Each drone]
    CTRL[Control process]
    VIS[Vision process]
    SEND[Wi-Fi sender process]
    ROUTER[mavlink-router]
    PIX[Pixhawk]
    CAM[Camera]
    SAVE[(Saved on the Pi)]
    CAM --> VIS
    CTRL -->|job to do| VIS
    VIS -->|results| CTRL
    VIS -->|video and pictures| SEND
    CTRL <--> SAVE
    CTRL <-->|MAVLink| ROUTER
    ROUTER <-->|cable| PIX
  end
  GCS <-->|LoRa and Wi-Fi: orders, status, reports| CTRL
  SEND -->|Wi-Fi: video and pictures| GCS
  ROUTER <-->|Wi-Fi: MAVLink| GCS
  ROUTER -->|Wi-Fi: MAVLink, one way| MP
```

### 1.2 From camera to kit

```mermaid
flowchart TD
  A[Camera image] --> B[find_people]
  P[Pixhawk position history] --> C[position_at image time]
  B --> D{Seen in 2 images?}
  D -- No --> A
  D -- Yes --> E[Person report]
  C --> E
  E -->|LoRa and Wi-Fi| F[report_position]
  A -->|picture over Wi-Fi| G[check_image]
  F --> H{Inside area, away from pad?}
  H -- No --> X[Throw away]
  H -- Yes --> I{Known survivor within 5 m?}
  I -- Yes --> J[Merge, improve position]
  I -- No --> K[New survivor]
  J --> L[Survivor list]
  K --> L
  G --> L
  L --> M[decide and best_route]
  M -->|Both links: next 3 targets| N[X8 delivers]
  N -->|Both links: result and final position| L
```

### 1.3 From KML to the drones

```mermaid
flowchart TD
  A[KML boundary] --> B[check_boundary]
  B --> C[make_geofence]
  B --> D[Split into two equal sectors]
  D --> E[make_strips, 19 m apart]
  E --> F[check every path is inside the fence]
  F --> M[strips_to_mission: all strips of both sectors]
  C -->|all three Pixhawks| G[Upload over Wi-Fi]
  M -->|each scout's Pixhawk, at its own height| G
  E -->|origin, strip table, settings| S[Setup data to all three Pis]
  G --> H[Read back]
  S --> H
  H --> I{Same as sent?}
  I -- Yes --> J[Drone marked Uploaded]
  I -- No --> G
```

## 2. State machines

### 2.1 Mission, on the GCS

```mermaid
stateDiagram-v2
  [*] --> Setup
  [*] --> Recovering: restarted during a mission
  Setup --> Planned: KML valid, plan made
  Planned --> Setup: new KML
  Planned --> Uploaded: every available drone verified
  Uploaded --> Planned: plan or settings changed
  Uploaded --> Ready: at least one scout ready
  Ready --> Uploaded: no scout ready
  Ready --> Running: Start pressed
  Recovering --> Running: every drone answered, or 15 s passed
  Running --> Finishing: all work done, time limit near, or Return all
  Running --> Emergency: Land all now
  Finishing --> Emergency: Land all now
  Finishing --> Done: every drone disarmed
  Emergency --> Done: every drone disarmed
  Done --> [*]
```

Finishing stops new work only. Tracking drones, controlling the pad and saving results run in every stage until Done.

Recovering gives no new orders. It asks each drone for its full state first. Return all and Land all now still work.

### 2.2 Launch of one drone, on the GCS

```mermaid
stateDiagram-v2
  [*] --> Waiting
  Waiting --> Sent: its turn and pad free
  Sent --> Arming: drone says so
  Sent --> NotLaunched: refused
  Arming --> Climbing: drone says so
  Arming --> NotLaunched: 2 tries failed, drone says disarmed
  Climbing --> Clear: full height and 15 m from the pad
  Climbing --> Aborting: not clear after 40 s, told to land
  Aborting --> NotLaunched: drone says disarmed
  Sent --> Unknown: no answer for 10 s
  Arming --> Unknown: no answer for 10 s
  Climbing --> Unknown: no answer for 10 s
  Unknown --> Climbing: heard again
  Unknown --> AssumedFlying: 60 s passed
  AssumedFlying --> Clear: heard again
  NotLaunched --> Waiting: fixed, Launch pressed
  Clear --> [*]
```

The pad stays blocked from Sent until Clear, NotLaunched or AssumedFlying. The drone does the 2 arming tries, the GCS does not repeat them. Silence never counts as disarmed. Only "Disarmed" from the drone itself makes the screen say it is safe to walk up to.

### 2.3 Scout

```mermaid
stateDiagram-v2
  [*] --> Starting
  Starting --> NotReady: on the ground
  Starting --> Searching: flying in Auto
  Starting --> WaitingToLand: flying in Guided
  Starting --> Returning: Pixhawk is returning
  NotReady --> Ready: all checks pass
  Ready --> NotReady: a check fails
  Ready --> TakingOff: Launch received
  TakingOff --> Locked: did not arm after 2 tries
  TakingOff --> Searching: at search height
  Searching --> NoStrips: own list is finished
  NoStrips --> Searching: new list received
  NoStrips --> WaitingToLand: no more work, or 60 s passed
  Searching --> WaitingToLand: told to return, early battery return, or links lost
  WaitingToLand --> Searching: new list received
  WaitingToLand --> Landing: permission, or its own minute if links are lost
  Landing --> WaitingToLand: told to hold, above 10 m
  Searching --> Returning: Pixhawk returns by itself
  Returning --> WaitingToLand: Pi is back and battery is fine
  Returning --> Landed: disarmed
  Landing --> Landed: disarmed
  Landed --> NotReady: late launch
  Locked --> NotReady: fixed
```

The interrupts in 2.9 apply in every flying state.

### 2.4 X8

```mermaid
stateDiagram-v2
  [*] --> Starting
  Starting --> NotReady: on the ground
  Starting --> WaitingToLand: flying in Guided
  Starting --> Returning: Pixhawk is returning
  NotReady --> Ready: checks pass and kits loaded
  Ready --> TakingOff: Launch received
  TakingOff --> Locked: did not arm after 2 tries
  TakingOff --> Flying: at 20 m
  Flying --> Delivering: at target
  Flying --> Hovering: target list empty
  Hovering --> Flying: new targets
  Hovering --> WaitingToLand: hover limit ended or told to return
  Delivering --> Flying: at 20 m, result sent
  Flying --> WaitingToLand: told to return, early battery return, or links lost
  WaitingToLand --> Flying: new targets, kits left and battery fine
  WaitingToLand --> Landing: permission, or its own minute if links are lost
  Landing --> WaitingToLand: told to hold, above 10 m
  Flying --> Returning: Pixhawk returns by itself
  Returning --> WaitingToLand: Pi is back and battery is fine
  Returning --> Landed: disarmed
  Landing --> Landed: disarmed
  Landed --> Loading: GCS says safe to load
  Loading --> Ready: Loaded, launch pressed and checks pass
  Locked --> NotReady: fixed
```

Delivering has its own steps:

```mermaid
stateDiagram-v2
  [*] --> Looking: at target
  Looking --> Centring: person found
  Looking --> Climbing: nobody found, or out of time
  Centring --> Looking: person lost
  Centring --> Dropping: centred at drop height
  Centring --> Climbing: out of time
  Dropping --> Climbing: released, or release failed
  Climbing --> [*]: at 20 m, result sent
```

WaitingToLand includes the flight to the waiting point. While Delivering, the X8 is "busy". New targets wait until the X8 is not busy. The interrupts in 2.9 apply in every flying state.

### 2.5 Strip

```mermaid
stateDiagram-v2
  [*] --> Waiting
  Waiting --> Assigned: scout's status shows the new plan number
  Assigned --> Flying: scout reached its start
  Flying --> Done: ground was covered
  Flying --> Waiting: not covered, first time
  Flying --> NotCovered: not covered, second time
  Assigned --> Removing: list without it sent
  Removing --> Waiting: scout's status shows the new plan number
  Removing --> Flying: scout had already started it
  Assigned --> Waiting: scout landed or lost
  Removing --> Waiting: scout landed or lost
  Flying --> Waiting: scout landed or lost
  Done --> [*]
  NotCovered --> Waiting: operator retries
```

A strip belongs to nobody until its scout is flying. So the strips of a scout that never launches are free from the start. A strip in Removing stays there until the scout's own status settles it. Silence never moves it.

### 2.6 Survivor

Two separate things are stored: how sure we are, and where the kit is.

```mermaid
stateDiagram-v2
  [*] --> New
  New --> Confirmed: laptop sees a person
  New --> Doubtful: laptop sees nobody, no picture after 3 s, model failed/absent, or timed out
  Confirmed --> Doubtful: late picture shows nobody
  Doubtful --> Confirmed: seen again and laptop agrees, or X8 delivers a kit
```

```mermaid
stateDiagram-v2
  [*] --> Open
  Open --> Queued: on the X8's list
  Queued --> Open: not on the newer list
  Queued --> Active: X8 is flying to it
  Active --> Open: switched, out of time, release failed, or X8 went home
  Active --> Delivered: kit dropped
  Active --> NotFound: X8 found nobody
  Active --> Unknown: X8 restarted around the drop
  Unknown --> Delivered: X8 had saved the delivery
  Unknown --> Open: X8 had not started the drop
  NotFound --> Open: seen again and laptop agrees
  Delivered --> [*]
```

After two failed tries a survivor goes to the end of the list. The X8 ignores anyone within 2 m of a place it already served, so one person never gets two kits.

### 2.7 Pad, on the GCS

```mermaid
stateDiagram-v2
  [*] --> Free
  Free --> Launching: launch started
  Launching --> Free: drone clear of the pad
  Free --> Landing: permission given
  Landing --> Free: disarmed, or sent back to its waiting point
  Free --> Loading: X8 disarmed and no scout due
  Loading --> Launching: Loaded, launch pressed
  Launching --> Blocked: no answer
  Landing --> Blocked: no answer
  Free --> Blocked: a Pixhawk returns by itself
  Landing --> Blocked: a Pixhawk returns by itself
  Loading --> Blocked: a Pixhawk returns by itself, alarm
  Blocked --> Free: that drone is disarmed, or its time is over
```

Only one drone, or one person, uses the pad at a time. "Time is over" means 60 s for a launch without an answer, and the moment its battery must be empty for a lost drone.

### 2.8 Vision job for each drone state

Control repeats the wanted job every second, so a restarted vision process always gets the right one.

| Drone state | Vision job |
|---|---|
| TakingOff | Save takeoff pictures |
| Searching | Detect |
| Looking, Centring, Dropping | Centre |
| Landing, Returning | Landing comparison |
| All others | Idle |

Live video is sent in every state.

### 2.9 Interrupts, in every flying state

Highest first. A higher one always wins.

| # | Interrupt | Who acts | What happens | During a kit drop |
|---|---|---|---|---|
| 1 | Safety pilot takes over (any mode other than Auto, Guided, RTL, Land or Smart RTL while armed) | Pilot | Pi sends no flight or drop orders until the drone has landed and disarmed | Stops the drop |
| 2 | Land all now | Drone program | Lands where it is | Stops the drop |
| 3 | Battery critical | Pixhawk | Lands where it is | Stops the drop |
| 4 | Battery low, or fence touched | Pixhawk | Returns and lands at once | Stops the drop |
| 5 | Pi heartbeat lost for 5 s | Pixhawk | Returns and lands at once | Stops the drop |
| 6 | Return all | Drone program | Goes to its waiting point | Finishes only if the kit is being released |
| 7 | Early battery return | Drone program | Goes to its waiting point | Finishes the delivery first |
| 8 | Both links lost for 30 s | Drone program | Goes to its waiting point, lands in its own minute (waits if no GPS time yet) | Finishes the delivery first |
| 9 | Time limit near | GCS | Same as Return all | Finishes the delivery first |

A drone below 10 m that is already landing keeps landing, except for 1 and 2.

## 3. Control flow

### 3.1 GCS mission loop

```mermaid
flowchart TD
  A[New message, or 0.2 s passed] --> B[Save new information]
  B --> C[Update every drone: state, links, last contact]
  C --> D{Return all, Land all now, or time limit near?}
  D -- Yes --> E[Put that order first, stop new work]
  D -- No --> F[Update strips, arrange help]
  F --> G[Update survivors]
  G --> H[decide for the X8]
  E --> I[Pad: launches, landings, loading]
  H --> I
  I --> J[Queue messages for both links]
  J --> K[Save state, update screen]
  K --> A
```

Results that arrive after the stop are still saved, because that happens at the top.

### 3.2 Drone control loop

```mermaid
flowchart TD
  A[Every 0.05 s] --> B[Read Pixhawk: mode, battery, position]
  B --> C[Read new messages from both links]
  C --> D{Already handled this number?}
  D -- Yes --> E[Confirm again, do nothing]
  D -- No --> F{Allowed in this state?}
  F -- No --> G[Answer refused, with the reason]
  F -- Yes --> H[Confirm and store the order]
  E --> I[Pick highest interrupt, table 2.9]
  G --> I
  H --> I
  I --> J[Do one step of that action]
  J --> K[Check vision answers, repeat its job]
  K --> L[Send heartbeat to the Pixhawk]
  L --> A
```

The heartbeat is the last step, so it stops if anything before it hangs. Every action also has its own time limit.

### 3.3 decide for the X8

```mermaid
flowchart TD
  A[decide] --> B{X8 busy with a delivery?}
  B -- Yes --> Z[Change nothing]
  B -- No --> C{Kits left?}
  C -- No --> D{Anyone waiting, or scouts still searching?}
  D -- Yes --> RL[Return and reload]
  D -- No --> R[Return and land]
  C -- Yes --> E[Keep only survivors it can reach, serve and still get home from in time]
  E --> F{Confirmed ones left?}
  F -- Yes --> G[best_route]
  G --> H{Saves enough to switch?}
  H -- Yes --> S[Send new targets]
  H -- No --> Z2[Change nothing]
  F -- No --> I{Confirmed ones out of reach?}
  I -- Yes --> RL3[Return and reload]
  I -- No --> J{Scouts finished and no New survivor?}
  J -- Yes --> K{Doubtful ones within reach?}
  K -- Yes --> S2[Send new targets]
  K -- No --> R2[Return and land]
  J -- No --> L{1 or 2 kits left, or hover limit ended?}
  L -- Yes --> RL2[Return and reload]
  L -- No --> HV[Hover]
```

"In time" means back at its waiting point by 26:00.

### 3.4 Centring and dropping

```mermaid
flowchart TD
  A[Arrive at 20 m] --> B[Take picture, find people, ignore places already served]
  B --> C{Person seen?}
  C -- No --> D{Search pattern done?}
  D -- No --> E[Next search point] --> B
  D -- Yes --> F[Report nobody found]
  C -- Yes --> G[Calculate distance]
  G --> H{Within the limit for this height?}
  H -- No --> I[Move, wait until steady] --> J[Take picture, find people]
  J --> K{Person seen?}
  K -- No --> L[Climb one stage] --> B
  K -- Yes --> G
  H -- Yes --> M{At drop height?}
  M -- No --> N[Come down one stage] --> J
  M -- Yes --> O[Save position, side step]
  O --> U[Save: delivered]
  U --> P[Turn the spool by one kit]
  P --> Q{Motor answered?}
  Q -- Yes --> S[Report delivered, take pictures]
  Q -- No --> T[Keep the kit, report release failed]
```

The whole delivery stops after about 90 s, and the target goes back to the GCS.

### 3.5 Who gets the pad

```mermaid
flowchart TD
  A[Pad check] --> B{Pixhawk returning by itself?}
  B -- Yes --> C[Pad Blocked, alarm if someone is loading]
  C --> D{Another drone landing, above 10 m?}
  D -- Yes --> E[Tell it to hold]
  D -- No --> Z[Wait]
  B -- No --> F{Pad Free?}
  F -- No --> Z
  F -- Yes --> G{Lost drone's minute, now or next?}
  G -- Yes --> Z
  G -- No --> H{Anyone waiting to land?}
  H -- Yes --> I[X8 first, then lowest battery]
  H -- No --> J{X8 waiting to be loaded?}
  J -- Yes --> K{Scout due within 2 min?}
  K -- No --> L[Show Safe to load]
  K -- Yes --> Z
  J -- No --> M[Next launch, if any]
```

## 4. Who says what, in order

Every message below goes over both links unless it says Wi-Fi.

### 4.1 Launch

```mermaid
sequenceDiagram
  participant O as Operator
  participant G as GCS
  participant S1 as 9-inch scout
  participant S2 as 7-inch scout
  O->>G: Start
  G->>G: Start clock, save state, pad Launching
  G->>S1: Launch
  S1-->>G: Confirmed
  S1-->>G: Status: arming
  S1->>S1: Arm, climb to 30 m, save takeoff pictures
  S1-->>G: Status: climbing
  S1-->>G: Status: searching, position
  G->>G: 9-inch is clear, pad Free
  G->>S2: Launch
  S2-->>G: Confirmed
  S2->>S2: Arm, climb to 25 m, save takeoff pictures
```

### 4.2 Moving a strip

```mermaid
sequenceDiagram
  participant A as Scout being helped
  participant G as GCS
  participant H as Helper scout
  H-->>G: Status: last strip
  G->>A: Strip list, plan 4, without strip 9
  A-->>G: Status: plan 4
  G->>G: Strip 9 is Waiting
  G->>H: Strip list, plan 2, with strip 9
  H-->>G: Status: plan 2
  H->>H: At the end of its strip, jump to strip 9
```

No mission is uploaded in the air. Every scout already has all strips stored, and the Pi only tells the Pixhawk which one is next.

### 4.3 From detection to delivery

```mermaid
sequenceDiagram
  participant S as Scout
  participant G as GCS
  participant X as X8
  S-->>G: Person 1-07
  S-->>G: Picture (Wi-Fi)
  G->>S: Confirmed
  G->>G: Position, merge, check picture
  G->>X: Launch, then target list 1
  X-->>G: Status: list 1
  X->>X: Fly, look, centre, come down, drop
  X-->>G: Delivered, final position, kits left
  G->>X: Confirmed
  X-->>G: Proof pictures (Wi-Fi)
  G->>X: Target list 2
```

### 4.4 Landing

```mermaid
sequenceDiagram
  participant D as Drone
  participant G as GCS
  participant P as Pixhawk
  D-->>G: Status: waiting to land
  G->>G: Pad free? X8 first, then lowest battery
  G->>D: Land
  D->>P: Return to launch
  loop While coming down
    D->>D: Compare live and saved picture
    D->>P: Offset and distance
  end
  P-->>D: Landed, disarmed
  D-->>G: Status: landed, disarmed
  G->>G: Pad Free
```

### 4.5 Reload

```mermaid
sequenceDiagram
  participant O as Operator
  participant G as GCS
  participant X as X8
  X-->>G: Status: landed, disarmed
  G->>G: No scout due within 2 min
  G->>O: Safe to load
  O->>O: Swap the magazine
  O->>G: Loaded, launch
  G->>X: Kits are 5
  X-->>G: Confirmed
  G->>O: 10 s countdown
  G->>X: Launch, then targets
```

## 5. When something fails

| Failure | Noticed by | What happens |
|---|---|---|
| Only Wi-Fi lost | Both sides | Mission continues over LoRa. Pictures are kept and sent later |
| Only LoRa lost | Both sides | Mission continues over Wi-Fi. The screen shows a warning |
| Both links lost, short | Both sides | Messages repeat until confirmed |
| Both links lost for 30 s | Drone and GCS | Drone goes to its waiting point and lands in its own minute (keeps waiting if no GPS time yet). GCS keeps that minute free and gives its strips away |
| GCS program crashes | Small starter program | Restarts it at once. Recovering asks every drone for its full state |
| Laptop dies | Drones | Same as both links lost for 30 s |
| Vision crashes or hangs | Control process | Restarted after exit, 10 s without a health message, or 90 s without the first one, and given its job again. Ground it missed counts as not covered |
| Control process or Pi crashes | Pixhawk | Returns home after 5 s without a heartbeat. If the Pi comes back in the air, it goes to its waiting point and can work again |
| Early battery level | Drone program | Goes home while it can still wait for its turn |
| Low battery or fence touched | Pixhawk | Returns and lands at once. Pad is Blocked, others hold |
| GPS poor | Pixhawk | Its own failsafe. GCS treats the drone as returning |
| Safety pilot takes over | Drone program | Pi stops giving orders. Pad is Blocked when it comes near |
| Drone silent during launch | GCS | Pad is Blocked for 60 s, then the next drone launches |
| 26:00 reached | GCS | Every drone is already at its waiting point, so three landings fit before 30:00 |

## 6. Landing without any link

- Each drone owns one minute in every three, by GPS time read from the Pixhawk's `SYSTEM_TIME` message (not the Pi's own clock): the X8 when the minute divides by 3, then the 9-inch, then the 7-inch.
- Without GPS time yet, a drone is not Ready (`"no GPS"`), and in the air with both links lost it keeps waiting.
- It starts its landing only in the first 10 s of its own minute. Landing takes 40 to 46 s by calculation, so it ends before the next minute. The X8 keeps reserve for 60 s of waiting (`x8_wait_allowance_s`). Its slot can be up to 170 s away. Then the Pixhawk lands it before its turn, on its low battery setting (20%).
- It does not retry the picture match, because a retry would run into the next drone's minute.
- GPS time is the same on every drone, so nothing has to be agreed first.
- The GCS knows these minutes too, and keeps a lost drone's minute free for the others.

If the real landing takes longer than 50 s in testing, all slots become 90 s.

## 7. To prove in the simulator before flying

1. Jumping to a strip in Auto, including from the last strip of the list.
2. Every row of table 2.9, alone and in pairs.
3. Restarting the GCS, the Pi and the vision process in every flying state.
4. Three drones losing both links together.
5. A low-battery return while the X8 is landing, and while it is being loaded.
6. Landing time of each drone from its waiting point.
