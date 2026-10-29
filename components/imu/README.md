# IMU (on the Pixhawk 6C)

PX4 runs on its own simulated Pixhawk IMU. The SIL sets that IMU's noise: every
sample = true value + Gaussian random error.

| Setting | What it sets |
|---|---|
| `imu.sigma_accel_m_s2` | Noise on every accelerometer sample (PX4 parameter `SIH_ACC_NOISE`, SIL patch) |
| `imu.sigma_gyro_deg_s` | Noise on every gyro sample (`SIH_GYR_NOISE`) |

The `imu` data stream logs PX4's attitude estimate, its error against the truth,
and the raw IMU (HIGHRES_IMU). Scenario `imu_vibration` raises the noise 20x.
