# Wi-Fi link (drone <-> rover / base station)

`wifi_link.py` answers two questions:

1. **Is communication possible?** Yes when the drone is within `wifi.range_m` (90 m) of `wifi.base_station_ned` and no outage is active. Outages are added by scenarios.
2. **What was transferred?** Every message is logged to the `wifi.link` data stream: time, direction, type, size, and whether it was delivered or blocked (`out_of_range` / `outage`).

Delivery is instant when possible. Latency and packet loss are not modelled.
