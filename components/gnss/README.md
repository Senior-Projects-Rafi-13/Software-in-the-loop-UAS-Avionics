# GPS: Holybro H-RTK F9P Helical

`gnss_model.py`: reading = true position + Gaussian random error, drawn fresh for every reading.

`px4_gps_feed.py` (PX4 runs): **these readings are the Pixhawk's GPS.** PX4's own simulated GPS is switched off and the SIL sends PX4 the readings at `gps.rate_hz` as MAVLink HIL_GPS (RTK-fixed when sigma ≤ 0.1 m, otherwise a 3D fix, with eph/epv from the sigmas). PX4's EKF2 fuses them like the real receiver. A `gps_failure` event stops the messages, like the receiver dropping out. The same link reads PX4's simulation ground truth for scoring.

| Setting | Meaning |
|---|---|
| `gps.sigma_h_m` | North and East error, 1-sigma. 0.02 m is RTK-fixed class; about 1.5 m is a standard fix. |
| `gps.sigma_v_m` | Down error, 1-sigma |
| `gps.rate_hz` | Readings per second (F9P: 10) |

Scenario `gps_large_error` uses 1.5 m to show what a non-RTK GPS does to the marker and return accuracy.
