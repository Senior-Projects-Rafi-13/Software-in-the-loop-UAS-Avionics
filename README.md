# UAS Avionics Software-in-the-Loop (SIL)

ASEN 4018 AY26-27, UAS + Rover project (Avionics sub-team).

This package flies the drone's real flight software (**PX4 v1.15.4, the firmware the Pixhawk 6C runs**) and the Raspberry Pi mission code against simple sensor models, so you can see how the Pixhawk itself reacts to each flight condition. The mission flies on a 30 x 30 m outdoor field:

1. Take off.
2. Fly to the 5 x 5 m area of interest.
3. Search until the marker is inside the camera's field of view.
4. Average the marker fixes and send them to the rover over Wi-Fi.
5. Fly home and land.

Each run is scored automatically against the RFP requirements.

## Components

| Component | In the simulation | Folder |
|---|---|---|
| **Pixhawk 6C** (PX4) | **Standard: the real PX4 v1.15.4 flight software** (SITL) with PX4's built-in SIH physics (`px4_sih`). A fresh PX4 is started for every run. Its estimator, controllers, modes and failsafes are PX4's own. Option: Gazebo physics (`px4_gz`). There is no stand-in model: every run is real PX4. | `components/flight_controller/` |
| **Raspberry Pi 5** | **The code running on the Pi is one file:** `components/onboard_computer/programs/marker_search.py` (the standard mission). Add your own companion code as another file in `programs/` and pick it at run time. | `components/onboard_computer/` |
| **GPS** (H-RTK F9P) | Reading = true position + random error (1-sigma `gps.sigma_h_m` / `gps.sigma_v_m`), 10 Hz. On PX4 runs these readings are sent to PX4 as its GPS receiver, so PX4's EKF2 flies on them. | `components/gnss/` |
| **IMU** (on the Pixhawk) | Reading = true acceleration / rates + random error (`imu.*`). On PX4 runs this sets the noise on PX4's simulated IMU. | `components/imu/` |
| **Wind** | Steady wind + random gusts pushing on the drone (`wind.*`, PX4 runs) | `config/sil_config.yaml` |
| **Camera** (Module 3 Wide) | Field of view only (102° x 67°, pointing down): is the marker inside the ground footprint? | `components/camera/` |
| **Wi-Fi** | Communication is possible when within `wifi.range_m` of the base station and no outage; every message is logged | `components/wifi/` |
| **ELRS receiver** | Safety pilot: stick stream, takeovers, mode switches, link loss | `components/elrs_receiver/` |
| Rover / base station | Mock receiver that ACKs the marker report | `components/rover/` |

A marker fix is the Pi's position (from PX4's estimate) plus the camera's offset to the marker, so the marker error follows the GPS error.

**What is real PX4 and what is simulated (PX4 runs):** the flight software is PX4's own code: EKF2 estimator, position/attitude control, flight modes, offboard handling, failsafes, geofence, RTL, with the parameters in `px4_sil.params`. What is simulated is everything outside the Pixhawk's software: the physics (PX4's SIH quad model), the sensor readings (GPS from the SIL's GPS model; IMU, barometer and magnetometer from SIH), the pilot's sticks (MAVLink MANUAL_CONTROL instead of the ELRS serial input), and the motors. It is built for a PC, not the 6C's processor, so CPU timing and the board's sensor drivers are not tested (that needs hardware-in-the-loop).

## Writing and testing your own Raspberry Pi code

1. Copy `components/onboard_computer/programs/template_square.py` to a new file in the same folder.
2. Write `async def main(pi)` using the Pi API. `components/onboard_computer/pi_api.py` lists every call: state, arm/takeoff, `fly_to`, `set_position`, land/RTL, camera, `send_to_rover`, `record`, `set_phase`.
3. Run `python3 run_sim.py` and pick your program (or pass `--program NAME`).

You get the same replay, dashboard, plots and checks as the standard mission. Anything you `pi.record()` shows up as its own data stream. See `components/onboard_computer/README.md` for details.

## Folder layout

```
SIL/
├── run_sim.py            run scenarios / Monte Carlo
├── inspect_run.py        browse a finished run's data streams, make a replay GIF
├── components/           one folder per component (each has a README)
├── core/                 config, clock, interfaces, recorder, runner
├── analysis/             requirement checks, figures, dashboard, replay
├── config/sil_config.yaml   every setting (one block per component)
├── scenarios/            test scenarios (YAML)
├── scripts/              one-time PX4 setup (Windows -> WSL2 Ubuntu, or Ubuntu)
└── tests/                self-checks
```

## Setup (one time)

PX4 only runs on Linux. On Windows it runs inside WSL2 (Ubuntu), and `run_sim.py` hands each PX4 run to WSL for you. You keep typing `py run_sim.py` in this folder.

- **Windows:** in PowerShell, in this folder:
  `powershell -ExecutionPolicy Bypass -File scripts\setup_windows.ps1`.
  If WSL isn't installed yet it tells you how. The first time it installs Ubuntu 22.04 and asks you to create an Ubuntu user. Run it again after that. It then builds PX4 (20-40 min).
- **Ubuntu 22.04:** `./scripts/setup_ubuntu.sh`

The setup installs PX4 v1.15.4 in `~/PX4-Autopilot` (in Ubuntu) and applies a small patch to PX4's *simulator* (not the flight code), so the IMU noise and wind settings reach PX4. It also installs the Python packages.

## Running

```bash
py run_sim.py                                   # asks which scenario and which Pi program, flies them on real PX4
py run_sim.py --scenario nominal                # one scenario on real PX4 (~3-5 min, PX4 runs in real time)
py run_sim.py --all                             # every scenario on real PX4 (~1 h)
py run_sim.py --list                            # list the scenarios
py run_sim.py --list-programs                   # list the Pi programs
py run_sim.py --program template_square         # run other Pi code
py run_sim.py --scenario nominal --set gps.sigma_h_m=0.5   # change any setting
py tests/run_tests.py --quick                   # model self-checks (seconds, no PX4)
python3 tests/run_tests.py                      # + nominal mission on real PX4 (in Ubuntu / WSL)
```

Use `python3` instead of `py` on Linux. On Windows use the python.org Python (`py`), not MSYS2's.

The Pi code reaches PX4 through pymavlink by default (the transport verified on real PX4). `--set sim.transport=mavsdk` switches to MAVSDK-Python. Your Pi programs don't change either way, because they only use the Pi API.

Every PX4 run starts its own fresh PX4 and stops it afterwards. PX4's console output (`px4.log`) and PX4's own flight log (`px4_flight_log.ulg`) are saved in the run folder. Open the `.ulg` in https://review.px4.io or PlotJuggler to see every internal PX4 signal.

## Scenarios (`scenarios/*.yaml`)

| Scenario | What it shows |
|---|---|
| `nominal` | Full mission meets UAS-2 / UAS-3 / UAS-4 |
| `gps_large_error` | Non-RTK GPS (1.5 m error). Expected to miss 30 cm and the 1 m return (marked XFAIL); this is the case for RTK. |
| `override_transit` / `override_search` / `override_return` | UAS-5: a stick takeover in each phase gives PX4 Position mode within 200 ms, the Pi stops commanding, and the pilot then flips RTL or LAND |
| `companion_crash` | The Pi hangs; PX4's offboard-loss failsafe holds position by itself |
| `elrs_link_loss` | The ELRS link drops; PX4's RC-loss failsafe triggers Return |
| `wifi_outage` | Wi-Fi is down for 15 s at report time; the Pi keeps re-sending until the rover ACKs |
| `wifi_out_of_range` | Base station 78 m from home, so the search area is out of Wi-Fi range; the report gets through on the way home |
| `gps_loss` | The GPS receiver stops mid-search; PX4's own GPS-loss failsafe acts and the Pi yields |
| `wind_gusts` | 3 m/s wind from the west with 1 m/s gusts; PX4 must hold the track and the speed limit |
| `imu_vibration` | IMU noise 20x the standard (bad mounting / props); how PX4's estimator and the limits cope |

Events are triggered at a mission phase plus a delay. For example:

```yaml
events:
  - {at_phase: SEARCH, delay_s: 2, action: stick_override, axis: pitch, duration: 1.5}
  - {at_phase: PILOT_CONTROL, delay_s: 3, action: mode_switch, mode: LAND}
```

The available actions are `stick_override`, `mode_switch`, `elrs_link_loss`, `companion_crash`, `gps_failure` and `wifi_outage`.

## Outputs (`runs/<time>_<scenario>_<backend>/`)

Open `replay.html` or `dashboard.html` in any browser; both work offline.

| File | What's in it |
|---|---|
| `replay.html` | **Interactive flight replay.** Scrub or play the flight. The view shows the drone, its camera footprint, setpoints, marker fixes, and the reported vs true marker, plus altitude and speed strips. Readouts cover phase, FC mode, position, Wi-Fi distance, sticks, last setpoint and last Wi-Fi message, with a clickable event log. Keys: Space, ← →. |
| `dashboard.html` | Requirement checks, a table of every data stream between components, a message inspector, and all figures |
| `flight.png` | Overview: top view, altitude and speed against the limits |
| `plots/02_position_vs_time.png` | North, East and altitude: truth, Pi's estimate, setpoints |
| `plots/03_tracking_and_sensor_error.png` | Setpoint tracking, GPS random error, IMU random error |
| `plots/04_velocity_attitude.png` | Velocity, speed vs 0.5 m/s, roll/pitch/yaw |
| `plots/05_path_3d.png` | 3-D path coloured by mission phase |
| `plots/06_data_streams.png` | Message rate of every stream over time, plus Pi phase and FC mode timelines |
| `plots/07_wifi_link.png` | Was communication possible, distance to the base station vs range, data delivered by message type |
| `plots/08_camera_fov.png` | Marker in / out of view per frame, marker-fix error, fixes around the true marker |
| `plots/09_elrs_override.png` | ELRS sticks as delivered to the FC, mode switches, packet gaps |
| `plots/10_px4_estimate_vs_truth.png` | PX4 runs: PX4's EKF2 position error, and true vs PX4-estimated altitude |
| `px4.log`, `px4_flight_log.ulg` | PX4 runs: PX4's console output and its own flight log |
| `streams/*.csv` | Every data stream at full rate (list below) |
| `report.md`, `result.json`, `telemetry.csv`, `streams_summary.csv` | Text report, all results, truth + estimate, per-stream summary |
| `replay.gif` | Animated replay (only with `--video`, or `python3 inspect_run.py --video` later) |

The recorded data streams:

| Stream | From → To | Contents |
|---|---|---|
| `pi_to_fc.setpoint` | Pi → Pixhawk | Offboard position setpoints |
| `pi_to_fc.command` | Pi → Pixhawk | Arm, takeoff, offboard start, land, and whether PX4 accepted them |
| `fc_to_pi.telemetry` | Pixhawk → Pi | Position, velocity and mode as the Pi sees them |
| `fc.mode` | Pixhawk | Every flight-mode change |
| `gps` | GPS → Pixhawk | GPS readings sent to PX4 and their error |
| `imu` | IMU → Pixhawk | PX4's attitude estimate and its error, raw IMU accel / gyro |
| `camera.fov` | Camera → Pi | Per frame: marker in view, and the offset when it is |
| `pi.marker_fix` | Pi | Marker position computed from each in-view frame |
| `elrs_to_fc.sticks` / `elrs_to_fc.switch` | ELRS → Pixhawk | Stick packets, mode-switch flips |
| `wifi.link` | Pi ↔ Rover | Every message: type, bytes, delivered or blocked (`out_of_range` / `outage`), distance |
| `truth.vehicle` | Physics | True state (PX4 runs: PX4's simulation ground truth) and the Pixhawk's estimate |
| `scenario.event` | Scenario | Injected events |

```bash
python3 inspect_run.py                                       # latest run: stream table + columns
python3 inspect_run.py --stream wifi.link --head 20
python3 inspect_run.py --stream gps --plot err_n,err_e,err_d
python3 inspect_run.py --video                               # replay.gif for the latest run
```

**Requirement checks:**
- UAS-4: altitude ≤ 2 m and speed ≤ 0.5 m/s
- Stays inside the field
- UAS-3.3: marker within 30 cm
- UAS-3.4: report ACKed by the rover
- UAS-3.5: lands within 1 m of the start
- UAS-2: total time of flight vs 15 min
- UAS-5: override response ≤ 200 ms
- Failsafe timing
- Wi-Fi messages delivered / blocked

## Results on the real PX4 (October 29, 2026)

Every scenario was flown on PX4 v1.15.4 SITL (SIH physics), scored on the true position from PX4's physics.

| Scenario | Result | What PX4 did |
|---|---|---|
| `nominal` | PASS | Marker 2.5 cm, landed 0.17 m from start, 3.0 min flight, max 1.59 m / 0.45 m/s. PX4's position estimate stayed within ~0.15 m of the truth. |
| `override_transit` / `_search` / `_return` | PASS | Stick takeover → Position mode in 41-69 ms (limit 200 ms); RTL/LAND switch executed in 50-64 ms |
| `companion_crash` | PASS | Offboard loss detected, Position mode after 1.05 s |
| `elrs_link_loss` | PASS | PX4 holds 0.7 s after the loss, then **waits COM_FAIL_ACT_T = 5 s** before Return (5.8 s total) |
| `gps_loss` | PASS | Altitude mode after 5.2 s (no position hold). **PX4 refuses the LAND switch without GPS**, so the pilot lands by hand |
| `wifi_outage`, `wifi_out_of_range` | PASS | Report re-sent until the rover ACKed |
| `gps_large_error` (standard 1.5 m GPS) | expected fails | PX4 follows the wandering GPS: marker not found, left the field, 0.67 m/s, landed 3 m off. RTK is needed. |
| `imu_vibration` | expected fails | Altitude 2.36 m and 0.84 m/s: PX4's estimator can't hold the limits with heavy vibration |
| `wind_gusts` (3 m/s + 1 m/s gusts) | **FAIL** | Mission completes, marker 5.6 cm, but gusts push the ground speed to 1.18 m/s (over 0.5 m/s ~60 % of transit) and it landed 1.2 m from start |

## PX4 findings

- **`RTL_CONE_ANG = 0`** (earlier finding): with the default (45), RTL climbs to 4 m above home and breaks the 2 m limit.
- **Failsafe delay (`COM_FAIL_ACT_T`, default 5 s):** on ELRS loss PX4 holds position for 5 s before starting Return. It is now listed explicitly in `px4_sil.params`. Lower it if Return should start sooner.
- **GPS loss:** with the ELRS link up, PX4 drops to Altitude mode (the drone drifts with the wind), and the LAND switch is rejected without a position estimate. The pilot must land by hand with the throttle. Brief the safety pilot on this.
- **Wind:** the 0.5 m/s limit is ground speed. In gusty wind PX4's position controller lets the drone be pushed over it. Options: lower `MPC_XY_VEL_MAX` / cruise speed further, tune the position-controller gains, or fly only in calm conditions.
- **IMU quality matters:** with PX4's stock SIH IMU noise (20-100x a 6C), the height estimate wandered by 1.5 m. Mount the Pixhawk on vibration dampers and check PX4's vibration metrics on the first real flights.

## Limitations

- **Not covered by SIL (needs hardware-in-the-loop):** the 6C's processor and timing, its sensor drivers, the ELRS receiver on the RC port (SIL sends MAVLink MANUAL_CONTROL, hence `COM_RC_IN_MODE=1`), and the motors/ESCs.
- **The airframe is PX4's generic SIH quad** (1 kg). Set the team frame's mass, inertia and thrust (`SIH_*` parameters) once it is chosen.
- **The sensors are deliberately simple.** GPS is white or slowly wandering random error. IMU is white noise. The barometer and magnetometer are SIH's own models. The camera checks the field of view only, not detectability. Wi-Fi is range plus outages only, with no latency or loss.

## Moving to hardware

- **On the Pi 5:** use `companion.mavlink_url_hw` (`serial:///dev/ttyAMA0:921600`), with PX4 `MAV_1_CONFIG=TELEM2` and `SER_TEL2_BAUD=921600`.
- **Parameters:** load `components/flight_controller/px4_sil.params`, after changing the `SIL-ONLY` lines.
- **Camera and Wi-Fi:** replace the camera reading with real marker detection, and point the Wi-Fi link at the rover.

## Related repos

| Repo | What it is |
|---|---|
| [UAS-GCS-Software](https://github.com/Senior-Projects-Rafi-13/UAS-GCS-Software) | Ground station (laptop): map, telemetry, Hold / Return / Land, NTRIP relay |
| [UAS-Pi-Software](https://github.com/Senior-Projects-Rafi-13/UAS-Pi-Software) | `pi-bridge` on the Pi 5: MAVLink router, RTCM injection, Pi health. GCS ↔ Pi contract in `PROTOCOL.md` |
| [Software-in-the-loop-UAS-Avionics](https://github.com/Senior-Projects-Rafi-13/Software-in-the-loop-UAS-Avionics) | PX4 SIL of the avionics and the Pi mission code. HITL bench plan on branch `hitl-bench` (`docs/HITL_BENCH.md`) |
