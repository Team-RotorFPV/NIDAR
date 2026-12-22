# Drone specifications

Taken from the three propulsion reports in this folder (16 and 20 December 2026). All of it is calculated from motor bench data, not flown. The same numbers are in `config/`, where the GCS, the drones and the simulator read them.

## Summary

| | 9-inch scout | 7-inch scout | X8 carrier |
|---|---|---|---|
| Weight, battery included | 3.3 kg | 3.3 kg | 11.0 kg with 5 kits |
| Motor | JRC 2812 900KV | iFlight XING 2806.5 1300KV | T-Motor MN501-S KV360, 8 of them |
| Propeller | HQ 9x5x3 | HQ 7x4x3 | T-Motor P18x6.1 |
| Battery (6S Li-ion) | 20 Ah, 444 Wh | 20 Ah, 444 Wh | 30 Ah, 666 Wh |
| Hover power | 683 W | 844 W | 1,778 W |
| Hover throttle | 48% | 55% | 60% |
| Thrust to weight, nominal / late | 3.3 / 2.6 | 2.4 / 1.9 | 2.3 / 1.85 |
| Flight time, 20% left | 26.5 min | 21.5 min | 15.3 min with 5 kits, 17.4 min empty |
| Highest recommended weight | 5.45 kg | 3.96 kg | 12.8 kg |
| Search or travel height | 30 m | 25 m | 20 m |
| 2 minutes of waiting costs | 6% | 7.5% | 9 to 10.5% |
| Landing from its waiting point | about 46 s | about 43 s | about 40 s |

Together the drones weigh 17.6 kg with 5 kits loaded. The limit is 25 kg.

## What the numbers mean for the mission

- **The scouts have plenty of battery.** They finish the search with about 69% and 59% left. Waiting 2 minutes to land is cheap. One scout alone can also search the whole area, in about 17 min.
- **The X8 is the limit.** With 10 survivors it needs 12 to 14 min in the air and has 15 to 17 min. It must not waste time hovering, so it always lands first.

## Simulation results

Historical estimates from the retired timing simulator, 300 random layouts each, on the 400 x 250 m reference arena. Perfect detection and no wind, so real results will be worse. The X8 speed of 8 m/s, the 45 s kit swap and the 90 s battery swap are assumptions.

| Plan, 10 survivors | All kits delivered | Average end | Under 15 min |
|---|---|---|---|
| As written: 46 s per delivery, X8 at 8 m/s | 80% of runs | 16.3 min | 14% |
| As written, battery swapped with the kits when needed | 100% | 16.9 min | 14% |
| Delivery in 35 s, X8 at 10 m/s | 100% | 14.5 min | 66% |
| Same, one scout never launches | about 60% | 20 min | 0% |
| Same, one scout never launches, battery swapped when needed | 100% | 20.9 min | 0% |

So faster deliveries remove the need for a battery swap, unless a scout is missing. With faster deliveries and only 6 survivors, every kit is delivered and the average end is 12.3 min.

## Battery levels

| Level | Scouts | X8 | Who acts | What happens |
|---|---|---|---|---|
| Early return | 20% + way home + 2 min of waiting + landing | 20% + way home + 60 s of waiting + landing | Our software | Goes to the waiting point and lands in turn |
| Low | 20% (4,000 mAh) | 20% (6,000 mAh) | Pixhawk | Returns and lands at once |
| Critical | 10% (2,000 mAh) | 10% (3,000 mAh) | Pixhawk | Lands where it is |

The Pixhawk also uses the voltages in the reports as a backup: 19.5 V low, 18.0 V critical. The percentages need a calibrated current sensor and a full battery at the start.

## Pixhawk settings

| Setting | 9-inch | 7-inch | X8 | Why |
|---|---|---|---|---|
| `MAV_SYSID` | 1 | 2 | 3 | One ID per drone |
| `MAV_GCS_SYSID` | the Pi's ID | the Pi's ID | the Pi's ID | Only the Pi's heartbeat counts |
| `FS_GCS_ENABLE` | 1 | 1 | 1 | Return home if the Pi's heartbeat stops for 5 s |
| `FS_OPTIONS` | 13 | 13 | 13 | Carry on in Auto and Guided if only RC is lost, and never interrupt a landing |
| `AUTO_OPTIONS` | 3 | 3 | not used | Arm and take off in Auto |
| Return height (`RTL_ALT`) | 30 m | 25 m | 20 m | Keeps the height bands |
| Final return height (`RTL_ALT_FINAL`) | 0 | 0 | 0 | Land, do not hover |
| `BATT_LOW_MAH` / `BATT_CRT_MAH` | 4000 / 2000 | 4000 / 2000 | 6000 / 3000 | Levels above |
| `BATT_LOW_VOLT` / `BATT_CRT_VOLT` | 19.5 / 18.0 | 19.5 / 18.0 | 19.5 / 18.0 | Backup |
| `BATT_FS_LOW_ACT` / `BATT_FS_CRT_ACT` | 2 / 1 | 2 / 1 | 2 / 1 | Return / land |
| `FENCE_ACTION` | 1 | 1 | 1 | Return |
| `PLND_ENABLED`, `PLND_TYPE` | 1, 1 | 1, 1 | 1, 1 | Landing corrections from the Pi (checked at upload) |
| `PLND_STRICT`, `PLND_RET_MAX` | 1, 2 | 1, 2 | 1, 2 | The Pixhawk retries twice, then lands normally (checked at upload) |
| `WPNAV_SPEED` | not checked | not checked | `speed_mps` × 100 (800 at 8 m/s) | Written from the plan at upload on the X8 (alias `WP_SPD` in m/s), then checked. The only setting that the GCS writes |
| `MOT_SPIN_MAX` | 0.90 | 0.90 | default | Keeps the current inside the ESC and motor limits |
| `MOT_THST_HOVER`, starting value | 0.48 | 0.55 | 0.60 | Learned in flight |
| `MOT_BAT_VOLT_MAX` / `MIN` | 25.2 / 18.0 | 25.2 / 18.0 | 25.2 / 18.0 | Steady thrust as the battery drains |

All three drones use the same ArduPilot version, chosen when bench testing starts. Some names differ between versions, for example `SYSID_THISMAV`, `SYSID_MYGCS` and `RTL_ALT` in older ones.

## To confirm

- The 9-inch numbers come from a similar Hobbywing motor, because JRC publishes no data. One motor needs a thrust test.
- The real X8 coaxial loss. At 0.75 instead of 0.80 it hovers 1.5 min less.
- Whether the X8 battery may be swapped together with the kits.
- Real hover current of all three drones. It replaces the estimates in `config/`.
