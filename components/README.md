# Components

There is one folder per avionics component. The Pixhawk and Raspberry Pi run the real flight and mission logic. The sensors are deliberately simple models:

| Folder | Component | What the simulation does |
|---|---|---|
| `flight_controller/` | Pixhawk 6C (PX4) | **Standard: the real PX4 flight software** (SITL, fresh per run). Also holds `px4_sil.params` and the SIH simulator patch. |
| `onboard_computer/` | Raspberry Pi 5 | **The Pi code is a program file in `programs/`** (standard: `marker_search.py`; template: `template_square.py`). It uses the Pi API in `pi_api.py`. |
| `gnss/` | GPS (H-RTK F9P) | Reading = true position + a random error (`gps.sigma_h_m`, `gps.sigma_v_m`). On PX4 runs these readings are PX4's GPS. |
| `imu/` | IMU (on the Pixhawk) | Reading = true value + a random error (`imu.*`). On PX4 runs this sets the noise of PX4's simulated IMU. |
| `camera/` | Camera Module 3 Wide | Field of view only: is the marker inside the camera's ground footprint? |
| `wifi/` | Wi-Fi to the rover | Communication is possible when within `wifi.range_m` of the base station and no outage. Every message is logged. |
| `rover/` | Rover / base station (mock) | Receives the marker report and ACKs it |
| `elrs_receiver/` | ELRS receiver + safety pilot | Stick stream, takeovers, mode switches, link loss (manual override) |

Components only connect through `core/interfaces.py`.
