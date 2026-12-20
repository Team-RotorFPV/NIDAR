# GCS implementation review

This review covers the laptop program and its shared interfaces. The reference is [SOFTWARE.md](SOFTWARE.md), with [DIAGRAMS.md](DIAGRAMS.md) for transitions and failure handling, [DRONES.md](DRONES.md) for airframes, and the [mission settings](../config/mission.yaml) for timings. The Pi applications and USB radio firmware are separate deliverables.

## What was checked

| Decision | Evidence |
|---|---|
| KML → plan → upload | [Acceptance tests](../tests/test_gcs_acceptance.py) recompute the setup checksum from received JSON. They verify that neither scout can run directly into the helper mission or automatic landing. Both wait at a `NAV_LOITER_UNLIM` boundary for the Pi. |
| Controller readback | [SITL checks](../tests/sitl_gcs.py) used three separate, disarmed ArduCopter 4.6.3 simulations. They checked the fence and parameters, uploaded and read back both scout missions, rejected a five-metre altitude mismatch, and checked the empty X8 mission. This used a local simulator with the expected parameters preloaded. |
| Start and launch | A waiting scout with 9% battery and failed checks originally got a launch order. The controller now checks again before release. A separate X8 case withholds launch through stale checks and low battery, then restores readiness. A new takeoff requires both links and video. An airborne aircraft can continue on either link. |
| Search and reassignment | [Mission scenarios](../tests/test_core_mission.py) exercise failed arming, late launch, missed strips, loss of a scout, recovery, X8 uncertainty around a drop, restart, return, emergency and the 26-minute deadline. They use simulated peers and a virtual clock. |
| Survivor to delivery | Checked pixel bounds, tilt, duplicate handling and report timing. The independent route check enumerated all 30,240 ordered choices of five stops from ten, including return to the waiting point. Five seeded comparisons matched the shortest distance. |
| Landing and reporting | The acceptance mission followed both scouts, first confirmation, X8 delivery, recall and three disarms. X8 landed first, then the lower-battery scout. A failed save must release no orders. The mission clock freezes at completion. |
| Operator screen | [Headless Chromium](../tests/test_screen_browser.py) used the real reference plan with a test runtime. It covered both maps, status, video panels, settings lock, short and sustained emergency presses and stale connection handling. The original page had an empty map despite passing API tests. The second review found three more faults that tests with invented data had hidden: LoRa and Wi-Fi badges stayed green after a link dropped, verified drones showed as not uploaded, and the report page used names that the real report does not have. The browser test now uses the real report and the real state format. |
| Lossy links | 832 simulated missions that lost 60% of messages, over 8 Python hash orders. All delivered 5 of 5 kits and covered every strip. An earlier run with no kits came from the test pressing Start before the X8 was ready. |
| Mission Planner fallback | [Bridge tests](../tests/test_mavlink.py) exercise LoRa fallback and reject reports without identity, arming state or a recognized mode. The bridge cannot infer that an aircraft is disarmed. |

Readback treats the integer and non-integer relative-altitude frame codes as equivalent for the same coordinates and datum. It still checks the actual coordinates, height, commands and sequence. See the [MAVLink frame definitions](https://mavlink.io/en/messages/common.html#MAV_FRAME) and [mission transfer protocol](https://mavlink.io/en/services/mission.html).

## Limits that affect a mission

- If the X8 is not ready when Start is pressed, it stays locked and delivers nothing until someone presses Launch on it. This is the agreed rule, so check the X8 before Start.
- The look and content of the screen are still undecided in SOFTWARE.md. The current page is a working version, not an approved design.
- The [reference field](../tests/data/reference.kml) is a synthetic 400 × 250 m rectangle. With the default camera geometry and heights, a separate sweep of oriented image footprints found no uncovered area on the reference, rotated, centred or L-shaped fields. The skew, trapezoid and U-shaped examples left 0.13, 0.99 and 685.99 m² respectively. Inspect `estimate.unseen_area_m2` and `unsafe_direct_jumps` before using a field. A footprint calculation cannot establish detection success.
- A stock YOLO26s model detected people in the packaged bus photograph and rejected a blank image. That only checks model loading and inference. Aerial accuracy, optics and calibration still need representative ground truth.
- The controller can end tracking a silent aircraft when the estimated battery is exhausted. The final report identifies aircraft whose disarm was never observed in `never_seen_disarmed`. A completed report in that situation leaves their physical state unknown.
- The 11 kg X8 includes its five kits. Reload remains part of the design and battery swaps remain disabled. The agreed reserve, charge model and timings need measured flight data.
- Provisional thresholds include 95% for a full battery, 1.5 m altitude tolerance for pad clearance, 2 s arming-state stability, 40 m for a pilot-controlled aircraft near the pad, 5 m for a detection near the pad and 30 m saved before changing a target. These are implementation choices, not measured aircraft limits.
