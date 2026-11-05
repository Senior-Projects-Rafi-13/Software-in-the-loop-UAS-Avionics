# HITL bench test: real Pixhawk 6C + real Pi 5 + real Wi-Fi

Status: **plan, not implemented yet.** Branch `hitl-bench`. The SIL on `main` is unchanged.

## Goal

Run the same scenarios as the SIL, but with the real avionics on a desk:

| Part | SIL (`main`) | HITL bench |
|---|---|---|
| PX4 v1.15.4 flight code | real, on a PC | **real, on the Pixhawk 6C** |
| 6C processor, timing, scheduler | not tested | **tested** |
| Pi 5 running the mission program | PC | **real Pi 5** |
| Pixhawk ↔ Pi serial (TELEM2, 921600) | UDP on localhost | **real UART**, through `pi-bridge` |
| Pi ↔ ground station | none | **real Wi-Fi**: GCS map, telemetry, Hold / Return / Land |
| Physics, IMU, baro, mag | PX4 SIH on the PC | PX4 SIH **on the Pixhawk** |
| GPS | SIL GPS model → `HIL_GPS` | same SIL GPS model → `HIL_GPS` |
| Motors / ESCs | none | none (PX4 drives a simulated output, real PWM is off) |
| Real F9P / RTK | none | none (PX4 disables the real GPS in HITL; see "RTK test" below) |

Uncovered by both: motors, ESCs, airframe, real sensors and the real GPS. Those need a tethered or real flight.

## Safety

- **Props off** for every HITL session, even though PX4 does not drive the real outputs in HITL.
- After the bench session, set the airframe back to the real quad and **re-check `SYS_HITL = 0`** before any flight. A Pixhawk left in HITL ignores its real sensors.

## Setup

```
Pixhawk 6C  (PX4 v1.15.4, airframe 1100 SIH quad X, SYS_HITL = 2)
   │ TELEM2, 921600
Pi 5  ── pi-bridge ──┬─ udpout 127.0.0.1:14540  → mission program (Pi API)
                     ├─ udpout 127.0.0.1:14030  → ELRS pilot model (sticks / mode switches)
                     ├─ udpout 127.0.0.1:14560  → GPS feed + ground truth (new)
                     └─ udpout <laptop>:14550   → ground station (Wi-Fi)
                        tcp  <laptop>:2101      ← RTCM (unused in HITL)
Laptop: ground station on udpin:0.0.0.0:14550
```

`run_sim.py` runs **on the Pi**, so the GPS, camera, Wi-Fi and rover models run next to the mission program, as they would in flight. Everything reaches the Pixhawk through `pi-bridge` (`../pi-software`), which owns the UART.

## Pixhawk setup (once, ~20 min)

1. Flash stock PX4 **v1.15.4** for `px4_fmu-v6c`. It already contains SIH (`CONFIG_MODULES_SIMULATION_SIMULATOR_SIH=y` in `boards/px4/fmu-v6c/default.px4board`).
2. Set `SYS_AUTOSTART = 1100` (SIH quad X) and reboot. The airframe sets `SYS_HITL = 2`, which starts `simulator_sih`, `sensor_baro_sim`, `sensor_mag_sim` and `sensor_gps_sim`, and sets `GPS_1_CONFIG = 0` (rcS, `SYS_HITL` block).
3. Set the TELEM2 link for the Pi: `MAV_1_CONFIG = 102`, `MAV_1_MODE = 2` (Onboard), reboot, then `SER_TEL2_BAUD = 921600`, `MAV_1_RATE = 0`.
4. Keep the `SIL-ONLY` lines of `px4_sil.params` as they are (`COM_RC_IN_MODE = 1`: sticks arrive as MAVLink `MANUAL_CONTROL`; `SYS_FAILURE_EN = 1`). The runner uploads the file at the start of every run.

## Code changes (~half a day)

1. **Target switch** (`config/sil_config.yaml`): add `sim.target: sitl | hitl` and a `hitl:` block with the three local URLs above. `hitl` implies `px4_autostart: false` (already supported in `core/runner.py`).
2. **GPS feed URL** (`core/runner.py`, `components/gnss/px4_gps_feed.py`): the runner builds `Px4GpsFeed(cfg, gps)` with the hard-coded default `udpout:127.0.0.1:18570`. Pass the URL from config; in HITL use `udpin:0.0.0.0:14560`.
3. **Stop PX4's own simulated GPS on the Pixhawk.** In SITL the launcher runs `sensor_gps_sim stop` through the PX4 shell (`core/px4_launcher.py`). On the Pixhawk send the same command over the MAVLink shell (`SERIAL_CONTROL`, device `SERIAL_CONTROL_DEV_SHELL`). Otherwise PX4 gets two GPS sources.
4. **SIH environment params** (`core/runner.py`, `sih_environment_params`): `SIH_ACC_NOISE`, `SIH_GYR_NOISE` and `SIH_WIND_*` only exist in the patched SITL build. On stock firmware the upload fails, and the runner counts that as a failure. In HITL, skip them and log that IMU noise and wind are PX4 SIH defaults. Wind and vibration scenarios become SITL-only unless the patched firmware is flashed to the 6C.
5. **`pi-bridge` endpoints:** start with `--local udpout:127.0.0.1:14540 --local udpout:127.0.0.1:14030 --local udpout:127.0.0.1:14560`. No code change; check that the GPS feed's `HIL_GPS` and `SET_MESSAGE_INTERVAL` reach the Pixhawk and its `HIL_STATE_QUATERNION` comes back.
6. **Pi environment:** Python venv on the Pi with `requirements.txt` (Raspberry Pi OS 64-bit). `matplotlib` is only needed for the plots; the run itself is MAVLink plus numpy.

## Test sequence

| # | Test | Pass when | Time |
|---|---|---|---|
| 1 | Link: `pi-bridge` on the Pi, GCS on the laptop | GCS shows "PX4 vehicle 1", green link, position at the SIH home, Pi row shows CPU temperature | 15 min |
| 2 | GCS commands, props off, SIH flying | Arm and take off from QGC or the mission's takeoff, then Hold / Return home / Land from the GCS are each "accepted" and the mode changes | 15 min |
| 3 | GPS feed through `pi-bridge` | `sensor_gps_sim` stopped; GCS GPS row shows RTK fixed from `HIL_GPS`; feed log "GPS feed to PX4 running" | 30 min |
| 4 | `run_sim.py --scenario nominal` on the Pi | `OVERALL: PASS`, results comparable to the SITL run (marker < 30 cm, landing < 1 m) | 15 min |
| 5 | Failsafes on real hardware: `companion_crash`, `elrs_link_loss`, `override_*` | Same outcomes as SITL; compare the PX4 response times to the SITL numbers | 45 min |
| 6 | Wi-Fi to the GCS: walk the laptop away or block it | GCS shows "Link lost" within 3 s; the mission is not affected (the mission does not depend on the GCS) | 10 min |

Compare each HITL run against the SITL run of the same scenario and seed. The differences show what the 6C's timing and the real UART change.

## Open questions (check during test 1–3)

- `HIL_STATE_QUATERNION` and `HIGHRES_IMU` streaming from the 6C on request (`SET_MESSAGE_INTERVAL`) over TELEM2 at 50 Hz / 10 Hz, together with the mission traffic. Estimated load ~10 kB/s of ~92 kB/s available at 921600.
- `HIL_GPS` is accepted with `MAV_USEHILGPS = 1` while SIH runs on the Pixhawk and `sensor_gps_sim` is stopped (the param exists in v1.15.4; not run yet).
- CPU load on the 6C with SIH (`top` in the MAVLink shell).
- Whether the MAVLink shell (`SERIAL_CONTROL`) works through `pi-bridge`. It should: `pi-bridge` forwards everything.

## RTK test (separate, no simulation)

HITL disables the real GPS, so RTK is tested on its own:

1. Real airframe params (`SYS_HITL = 0`), F9P on GPS1 (`GPS_1_CONFIG = 201`, `GPS_1_PROTOCOL = 1`), antenna with sky view.
2. GCS: start RTK corrections (caster within ~20 km). `pi-bridge`: `--gcs-ip <laptop>`.
3. Pass when the GCS GPS row turns **RTK fixed** (green) and the Pi row shows an RTCM age under 2 s.

Before this test, add pacing to `pi-bridge`'s `GPS_RTCM_DATA` fragments. PX4 queues only 8 `gps_inject_data` messages (`msg/GpsInjectData.msg`, `ORB_QUEUE_LENGTH = 8`), and one RTCM burst can be more than 8 fragments.
