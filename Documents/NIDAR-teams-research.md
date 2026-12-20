# NIDAR teams research

Researched 19 December 2026 from public sources. Focus: RescueSwarm (PS1) and last year's equivalent, Disaster Management.

How far to trust this:

- **Official** means nidar.org.in or a government release.
- **Self-reported** means the team or its college said it. I did not verify it.
- **Simulated** means the team itself says it has not flown the result.

There is no public list of registered RescueSwarm teams. The current-team list below covers only teams that published something.

## Last year: NIDAR 2025-26, Disaster Management

### The mission

Finals were at Gautam Buddha University, Greater Noida, in January 2026. 93 teams reached the finale and 24 won prizes worth Rs 40 lakh in total (official, PIB).

| | Last year | This year (RescueSwarm) |
|---|---|---|
| Area | 30 hectares | Up to 10 hectares |
| Drones | Two | Two or more, 25 kg combined |
| Kit | 200 g, 5 x 10 x 20 cm | Same |
| Speaker to talk to survivors | Required | Not mentioned |
| Manual flying | Allowed with a penalty | 50-point penalty for each input |
| Mobile network | The winner used LTE | Banned |

### Official winners

| Award | Team | Institute |
|---|---|---|
| Overall 1 | Team Lakshya - Edhitha | Ramaiah Institute of Technology |
| Overall 2 | Team Maverick India | Pimpri Chinchwad College of Engineering |
| Overall 3 | Astra | Ajay Kumar Garg Engineering College |
| Design 1 | Latency Zero | Mar Athanasius College of Engineering |
| Design 2 | Shakti Group | Chitkara University |
| Business 1 | ASTRA | Chaitanya Bharathi Institute of Technology |
| Business 2 | ARSC | COEP Technological University |
| Ignite | Autodrag | KIET Group of Institutions |
| Ignite | Team Jatayu | Hindustan Institute of Technology & Science |
| Ignite | SARX | Gokaraju Rangaraju Institute of Engineering and Technology |
| Ignite | Aero Shield | Sri Eshwar College of Engineering |
| Ignite | ResQWings | IIT (BHU) Varanasi |

VIT link: PixelCrop, listed under Vellore Institute of Technology, came 2nd overall in Precision Agriculture. The campus is not confirmed.

### What they flew (self-reported)

**Edhitha, 1st**
- Rudra, scout and delivery: about 100 ft height, 15 m/s, lawnmower path from the KML, onboard detection, 2-3 m geotags from GPS and camera combined. After scanning it carried 4 kits itself.
- Barbarik, delivery: 6 kits, took off at the first confirmed survivor, re-centred by camera, lowered the kit on a line. Claims drops within 50 cm.
- Each target was claimed by one drone only, so nothing was delivered twice.
- Finished in under 15 of 30 minutes.
- Used LTE as the main link, and the operator could confirm or reject detections. LTE is banned this year, and operator tagging or re-tasking counts as manual input.
- Their page is inconsistent: 30 ha and 10 survivors in one place, 20 ha and 6 survivors in another.

**Maverick India, 2nd**
- Scout: fixed-wing VTOL quadplane. Delivery: hexacopter.

**Others**
- IvLabs, VNIT: identical drones that switch roles. Split area, lawnmower paths, pixel-to-GPS geotags, and idle drones take strips from busy ones. VNIT's reported prize was in Precision Agriculture.
- Tech Nakshatra, Techno India University: scout plus delivery drone, Raspberry Pi and Pixhawk, servo drop, 2 kg payload.
- I found no technical details for 3rd-placed Astra.

## This year: public RescueSwarm teams

| Team | Fleet | Hardware and approach | Stage |
|---|---|---|---|
| RescueSwarm (GitHub: tetraethylmethane) | 3 identical quads, 19.1 kg total | 18 in props, RTK, ArduPilot, sweep at 60 m and 8 m/s (40 m under review) | Simulated, no aircraft yet. README says no detector, but a later file documents a trained one |
| RakshakX (kartikeyyyyyaa, d-suyash) | 3 identical quads, 4 kits each, about 14 kg | Pixhawk 6X, Pi 5, Camera Module 3, 17 in props, drone-to-drone mesh | Simulated, parts list chosen |
| kalpeshbauskar repo | 2 quads, 5 kits each, 16.3 kg | Jetson Orin Nano Super, IMX477, ZED-F9P RTK, 22 in props, PX4, Rs 6.08 lakh parts list | "Final ordered" parts list, simulation |
| Adrods_X | 1 scout quad, 2 delivery hexacopters | Pi 5 with AI HAT+, YOLOv8n, 8 m/s at 25 m (README) or 12 m (design document), lidar, drop from 3 m, RFD868x | Ground station built, not flown |
| Kshizo repo | 2 drones, one sector each | Pi 5, PX4, lidar avoidance, 4 m/s | Simulation, offline processing of flight video |
| vishnukusi repo | 3 scouts, 3 delivery | PX4, ROS 2, Gazebo | Simulation |
| suvronilchatterjee7-create repo | Not settled publicly | Local video link, survivor auction, aerial pose dataset | Simulation |
| JASNIDAR | Not stated | YOLO11s, multi-frame confirmation, pixel-to-GPS geotags | Detector training |
| naseef-kn repo | Scout plus delivery | Pixel-to-GPS engine with tilt correction | Software tests |
| Nitzachon, KCG College of Technology | Scout plus delivery | YOLOv8, asked NVIDIA for a Jetson Orin Nano and was declined | Planning, as of September |
| Rescue Raptors, Shah & Anchor Kutchhi | Not stated | Custom QGroundControl, "AURA" CAD frame | Not stated |
| AARG, AISSMS IOIT Pune | Not stated | Sponsored by Orbtronics | Not stated |
| Team Vyom, BVM | Not stated | Not stated | Listed on a college page |

Nitzachon says it finished 5th nationally last year. KCG is not in the official Disaster Management winners list.

Adrods_X's README has the operator click "Confirm & Dispatch" for each survivor. Under this year's rules that looks like manual input.

## Detection models

| Team | Model | Runs on | Reported result |
|---|---|---|---|
| RescueSwarm (tetraethylmethane) | YOLO11s, trained on HERIDAL, then SeaDronesSee, then 196 AI-generated muddy-water dummies | Hailo planned | 87% recall on SeaDronesSee. About 100% on synthetic images, which the team says is not real recall |
| RakshakX | YOLO26n or 26s | Pi 5. Hailo export exists, but the accelerator is not confirmed | 30% recall on their synthetic flood video, after a short 4-epoch training run |
| Adrods_X | YOLOv8n | Pi 5 with Hailo-8, on the scout only | Not trained on their own data yet |
| kalpeshbauskar | Custom YOLO, v8/v11 or MobileNet-SSD options | Jetson Orin Nano Super | 64% recall, 73% mAP50 in the training log |
| Kshizo | YOLO26, trained on VisDrone, C2A, SARD, HERIDAL | Laptop, after landing. The simulation finds red objects by colour | Not stated |
| JASNIDAR | YOLO11s, trained on VisDrone, HERIDAL, SARD | Not stated | Results table still empty |
| jathniel-07 (mission not stated) | YOLO11n-P2 taught by a larger YOLO11x | Pi 5 | Large model: 50% recall on VisDrone aerial images |
| Edhitha, last year's winner | Not named | Onboard | Not published |
| Aman-Sheoran24, last year | YOLOv7-tiny, person only | Jetson Orin Nano | Not checked |

These results use different test sets, so they cannot be ranked against each other.

RakshakX estimates a Pi 5 without an accelerator runs at about 0.9 fps with 15 tiles, or 1.5 fps on one large frame. They need about 1 fps at 10 m/s.

## Communication

| Team | Commands and telemetry | Video | Drone to drone? |
|---|---|---|---|
| Adrods_X | RFD868x, 865-867 MHz, MAVLink 2, one ground node and three drones | Separate 5.8 GHz analog channel per drone | No. The ground station commands the delivery drones |
| RakshakX | Ground laptop runs the planner. Wi-Fi assumed, radio undecided | Over the same Wi-Fi (assumed) | README describes a mesh. The real-flight design goes through the laptop |
| RescueSwarm (tetraethylmethane) | 5.8 GHz batman-adv mesh, plus a separate 868 MHz link for abort and recall | Over the mesh | Yes, planned. Mesh not built |
| kalpeshbauskar | Private Wi-Fi mesh (802.11s, ALFA adapters), separate 2.4 GHz safety-pilot controllers | Not stated | Yes, planned |
| Edhitha, last year | LTE for shared mission state, RFD radios for telemetry | Over LTE web interface | Through shared state. LTE is banned this year |
| IvLabs VNIT, last year | Drones exchange detections and strip progress | Not stated | Yes. Radio not stated |

Adrods_X notes that 865-867 MHz radios need a device-specific WPC approval check.

## Findings that affect our design

1. **Our fleet did badly in RakshakX's simulation.** They compared six ways to split three drones:

   | Fleet | Average time | All 10 kits delivered |
   |---|---|---|
   | 3 drones that search and deliver | 7:08 | 100% of runs |
   | 2 search-and-deliver, 1 delivery | 8:13 | 100% |
   | 1 scout, 2 delivery | 8:56 | 85% |
   | 2 scouts, 1 delivery (our plan) | 5:47 | 0%, average 4 kits |

   The single delivery drone ran out of battery. They assumed a 15-minute battery and extra drain from 12 kits, so a carrier built for the job could do better. Simulated, not flown.

2. **One team rejected the X8 layout.** The tetraethylmethane team calculated 59-119% more hover power and 34-50% more fleet weight than a quad. That is for their design.

3. **Geotagging matters twice.** A bad geotag costs detection points and spoils the delivery. Every team that documents its method converts pixels to GPS.

4. **Common choices:** lawnmower search, 25-60 m height, YOLO with multi-frame confirmation, ArduPilot or PX4, Pi 5 or Jetson Orin Nano.

5. **Shared-pad landings are risky.** In the tetraethylmethane simulation, drones landing in a row came within 0.83 m of each other. They now use the pad corners, with 60 s between landings.

## Organiser answers reported by another team

From the tetraethylmethane repo. Second-hand, so confirm before relying on them:

- A team-owned local RTK base is allowed, but it must be set up inside the 5 minutes.
- Onboard computers may not be booted before setup starts.
- Survivors will be human-looking dummies.
- Drop distance is measured from the survivor, not from our geotag.
- There is no maximum wind limit.

Still open in their notes: the geotag tolerance, and which point on the dummy is measured.

## Gaps

- LinkedIn needs a login, so I only saw search previews, not full posts.
- I could not open last year's full rulebook. The archived copy is cut off, so last year's scoring is not covered.

## Sources

- https://www.nidar.org.in/about/nidar-2025-2026 (official winners)
- https://pib.gov.in/PressReleasePage.aspx?PRID=2284236
- https://cse.noticebard.com/general/national-innovation-challenge-for-drone-application-research-2025/ (last year's mission text)
- https://www.edhitha.com/nidar
- https://computer.pccoepune.com/assets/images/CESA/magazine/2025-2026_compressed.pdf (Maverick India)
- https://github.com/RajasiDeshmukh/Multiagent-Disaster-Rescue-Drones
- https://ivlabs.in/nidar-competition-2026/
- https://technotimes.info/?p=35528
- https://github.com/tetraethylmethane/NIDAR-RescueSwarm
- https://github.com/kartikeyyyyyaa/Rakshak and https://github.com/d-suyash/rakshak-ml
- https://github.com/kalpeshbauskar/nidar_rescueswarm
- https://github.com/Nithyaprakashb/rescueswarm
- https://github.com/Kshizo/nidar-rescueswarm
- https://github.com/vishnukusi/NIDAR_rescueswarm
- https://github.com/suvronilchatterjee7-create/Nidar-video-transmission
- https://github.com/shreyansdeshp/JASNIDAR
- https://github.com/naseef-kn/nidar-geolocation-engine
- https://github.com/SwaroopParwadi/NIDAR-Team-Repo
- https://forums.developer.nvidia.com/t/nvidia-hardware-sponsorship-request-nidar-2026-27-rescueswarm-challenge/382000
- https://www.linkedin.com/in/keeghan-patrick/ (AARG sponsorship, search preview only)
- https://trs-bvm.netlify.app/events/event-1789339079932/ (Team Vyom, search preview only)
