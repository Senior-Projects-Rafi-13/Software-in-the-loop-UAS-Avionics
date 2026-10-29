# Flight controller: Holybro Pixhawk 6C (PX4 v1.15.4)

**Standard runs fly the real PX4 flight software.** `core/px4_launcher.py` starts a fresh PX4 SITL for every run (PX4's SIH physics), the SIL uploads `px4_sil.params`, and the Pi code talks to PX4 over MAVLink exactly as it will on the drone. PX4's own EKF2, controllers, modes and failsafes decide how the drone reacts.

| File | Role |
|---|---|
| `px4_mavsdk.py` | Talks to PX4 through MAVSDK. This is the transport the Pi will use. SITL connects over UDP 14540; hardware over serial TELEM2. Also contains the ELRS-side MANUAL_CONTROL sender. |
| `px4_pymavlink.py` | The same behaviour on raw MAVLink, as an alternative transport (`--set sim.transport=pymavlink`) |
| `state_estimate.py` | What the Pi reads from the FC: PX4's own estimate, unchanged. Truth from PX4's physics is kept separately, for scoring only. |
| `px4_sil.params` | PX4 parameters uploaded at the start of every PX4 run. Copy the `HW` lines to the real Pixhawk. |
| `px4_params.py` | Reads `px4_sil.params` |
| `px4_patches/` | Patch for PX4's **simulator** (SIH), not the flight code: adds `SIH_ACC_NOISE` / `SIH_GYR_NOISE` (IMU noise from `imu.*`) and `SIH_WIND_*` (wind from `wind.*`). Applied by the setup scripts. |

## Why the IMU noise patch matters

PX4's stock SIH simulator adds very large IMU noise (0.5-1.7 m/s² accel, up to 8 °/s gyro per sample, roughly 20-100x a Pixhawk 6C's ICM-42688-P). With it, PX4's height estimate wandered by up to 1.5 m and the true altitude reached 3 m while PX4 believed it was at 1.5 m. With the 6C-class noise from `imu.*`, PX4's position estimate stays within ~0.15 m of the truth. The `imu_vibration` scenario puts the large noise back on purpose.

## What is not covered (needs hardware-in-the-loop)

The 6C's processor and NuttX timing, its sensor drivers, the ELRS receiver on the RC port (SIL sends MAVLink MANUAL_CONTROL, hence `COM_RC_IN_MODE 1`), motor outputs/ESCs, and your actual frame (SIH flies a generic 1 kg quad).
