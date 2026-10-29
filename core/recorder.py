"""Data-stream recorder: every message that crosses a component boundary.

Each stream is a list of dict rows with a sim-time ``t``. The runner writes
them to ``streams/<name>.csv`` and the dashboard lets you browse them.

Stream catalogue (source -> destination : what)
"""
from __future__ import annotations

from collections import defaultdict

from core.clock import SimClock
from core.interfaces import FlightBackend

STREAMS = {
    "pi_to_fc.setpoint":   ("Pi 5", "Pixhawk", "Offboard position setpoints (SET_POSITION_TARGET_LOCAL_NED)"),
    "pi_to_fc.command":    ("Pi 5", "Pixhawk", "Commands: arm, takeoff, offboard start/stop, land, RTL, hold"),
    "fc_to_pi.telemetry":  ("Pixhawk", "Pi 5", "Position/velocity/mode the Pi reads (10 Hz sample)"),
    "fc.mode":             ("Pixhawk", "-", "Flight-mode changes (incl. failsafes and pilot takeovers)"),
    "gps":                 ("GPS", "Pixhawk", "GPS readings: position + random error"),
    "imu":                 ("IMU", "Pixhawk", "IMU readings: attitude / accel / gyro + random error"),
    "camera.fov":          ("Camera", "Pi 5", "Each frame: is the marker inside the field of view?"),
    "pi.marker_fix":       ("Pi 5", "-", "Marker position computed when it is in view (GPS position + camera offset)"),
    "elrs_to_fc.sticks":   ("ELRS Tx/Rx", "Pixhawk", "Stick packets as delivered to the FC"),
    "elrs_to_fc.switch":   ("ELRS Tx/Rx", "Pixhawk", "Transmitter mode-switch commands"),
    "wifi.link":           ("Pi 5 / Rover", "Rover / Pi 5", "Every Wi-Fi message: type, size, delivered or blocked (range / outage)"),
    "truth.vehicle":       ("Physics", "-", "True vehicle state"),
    "scenario.event":      ("Scenario", "-", "Injected events (overrides, failures, outages)"),
}


class Recorder:
    def __init__(self, clock: SimClock):
        self.clock = clock
        self.streams: dict[str, list[dict]] = defaultdict(list)

    def rec(self, stream: str, **fields) -> None:
        row = {"t": round(self.clock.now(), 4)}
        row.update(fields)
        self.streams[stream].append(row)


class RecordingFlight(FlightBackend):
    """Sits between the Pi mission and the FC; records every call across the link."""

    def __init__(self, inner: FlightBackend, rec: Recorder, telemetry_hz: float = 10.0):
        self.inner = inner
        self.rec = rec
        self.name = inner.name
        self._period = 1.0 / telemetry_hz
        self._last_tel = -1e9

    def __getattr__(self, item):          # truth(), local_offset(), b0 ... pass through
        return getattr(self.inner, item)

    def state(self):
        s = self.inner.state()
        if s.t - self._last_tel >= self._period:
            self._last_tel = s.t
            self.rec.rec("fc_to_pi.telemetry", n=round(float(s.pos[0]), 4), e=round(float(s.pos[1]), 4),
                         d=round(float(s.pos[2]), 4), vn=round(float(s.vel[0]), 4), ve=round(float(s.vel[1]), 4),
                         vd=round(float(s.vel[2]), 4), mode=s.mode, armed=s.armed, in_air=s.in_air,
                         gps_ok=s.gps_ok)
        return s

    async def _cmd(self, name, coro, **kw):
        try:
            await coro
            self.rec.rec("pi_to_fc.command", command=name, result="ok", **kw)
        except Exception as exc:
            self.rec.rec("pi_to_fc.command", command=name, result=f"rejected: {exc}", **kw)
            raise

    async def connect(self):
        await self.inner.connect()

    async def wait_ready(self, timeout_s: float = 120.0):
        await self.inner.wait_ready(timeout_s)

    async def apply_params(self, params):
        return await self.inner.apply_params(params)

    async def arm(self):
        await self._cmd("arm", self.inner.arm())

    async def takeoff(self, alt_m):
        await self._cmd("takeoff", self.inner.takeoff(alt_m), alt_m=alt_m)

    async def land(self):
        await self._cmd("land", self.inner.land())

    async def return_to_launch(self):
        await self._cmd("rtl", self.inner.return_to_launch())

    async def hold(self):
        await self._cmd("hold", self.inner.hold())

    async def start_offboard(self, n, e, d, yaw_deg):
        await self._cmd("offboard_start", self.inner.start_offboard(n, e, d, yaw_deg))

    async def set_position_ned(self, n, e, d, yaw_deg):
        await self.inner.set_position_ned(n, e, d, yaw_deg)
        self.rec.rec("pi_to_fc.setpoint", n=round(float(n), 4), e=round(float(e), 4), d=round(float(d), 4),
                     yaw_deg=round(float(yaw_deg), 2))

    async def stop_offboard(self):
        await self._cmd("offboard_stop", self.inner.stop_offboard())

    async def inject_gps_failure(self):
        await self.inner.inject_gps_failure()

    async def close(self):
        await self.inner.close()
