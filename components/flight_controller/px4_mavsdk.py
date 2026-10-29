"""PX4 (SITL or the real Pixhawk 6C) through MAVSDK-Python.

The same class is used on the real Raspberry Pi 5: only the MAVLink URL
changes (``serial:///dev/ttyAMA0:921600`` instead of ``udpin://0.0.0.0:14540``).
"""
from __future__ import annotations

import asyncio
import logging

import numpy as np

from core.clock import SimClock
from core.interfaces import FlightBackend, PilotBackend, VehicleState, wait_until_settled

log = logging.getLogger("sil.px4")


class Px4Flight(FlightBackend):
    name = "px4"

    def __init__(self, url: str, server_port: int, clock: SimClock):
        self.url = url
        self.server_port = server_port
        self.clock = clock
        self.drone = None
        self._s = VehicleState()
        self._tasks: list[asyncio.Task] = []
        self._health = None
        self._home_ok = False

    # ---------------------------------------------------------------- connect
    async def connect(self) -> None:
        from mavsdk import System
        self.drone = System(port=self.server_port)
        log.info("connecting to PX4 at %s", self.url)
        await self.drone.connect(system_address=self.url)
        async for st in self.drone.core.connection_state():
            if st.is_connected:
                break
        log.info("PX4 connected")
        tel = self.drone.telemetry
        for setter_name, hz in (("set_rate_position_velocity_ned", 30), ("set_rate_attitude_quaternion", 30),
                                ("set_rate_position", 10)):
            try:
                await getattr(tel, setter_name)(hz)
            except Exception as exc:  # some rates are not settable on every link
                log.debug("rate set failed: %s", exc)
        self._tasks = [asyncio.create_task(c) for c in (
            self._pv(), self._att(), self._mode(), self._armed(), self._in_air(),
            self._health_loop(), self._home())]

    async def _pv(self):
        async for pv in self.drone.telemetry.position_velocity_ned():
            p, v = pv.position, pv.velocity
            self._s.pos = np.array([p.north_m, p.east_m, p.down_m])
            self._s.vel = np.array([v.north_m_s, v.east_m_s, v.down_m_s])
            self._s.t = self.clock.now()

    async def _att(self):
        async for q in self.drone.telemetry.attitude_quaternion():
            self._s.q = (q.w, q.x, q.y, q.z)

    async def _mode(self):
        async for m in self.drone.telemetry.flight_mode():
            self._s.mode = m.name

    async def _armed(self):
        async for a in self.drone.telemetry.armed():
            self._s.armed = bool(a)

    async def _in_air(self):
        async for a in self.drone.telemetry.in_air():
            self._s.in_air = bool(a)

    async def _health_loop(self):
        async for h in self.drone.telemetry.health():
            self._health = h
            self._s.gps_ok = bool(h.is_global_position_ok)

    async def _home(self):
        async for h in self.drone.telemetry.home():
            self._s.home_lat, self._s.home_lon = h.latitude_deg, h.longitude_deg
            self._home_ok = True

    async def wait_ready(self, timeout_s: float = 120.0) -> None:
        def ok():
            h = self._health
            return bool(h and h.is_global_position_ok and h.is_home_position_ok and h.is_local_position_ok
                        and getattr(h, "is_armable", True))
        await wait_until_settled(ok, lambda: self._s.vel, timeout_s, "position estimate + home (EKF not ready)")

    def state(self) -> VehicleState:
        s = self._s.copy()
        s.t = self.clock.now()
        return s

    # --------------------------------------------------------------- commands
    async def apply_params(self, params):
        failures = []
        for name, value, typ in params:
            try:
                if typ == "int":
                    await self.drone.param.set_param_int(name, int(value))
                else:
                    await self.drone.param.set_param_float(name, float(value))
            except Exception as exc:
                failures.append(f"{name}: {exc}")
        return failures

    async def arm(self) -> None:
        await self.drone.action.arm()

    async def takeoff(self, alt_m: float) -> None:
        await self.drone.action.set_takeoff_altitude(alt_m)
        await self.drone.action.takeoff()

    async def land(self) -> None:
        await self.drone.action.land()

    async def return_to_launch(self) -> None:
        await self.drone.action.return_to_launch()

    async def hold(self) -> None:
        await self.drone.action.hold()

    async def start_offboard(self, n, e, d, yaw_deg) -> None:
        await self.set_position_ned(n, e, d, yaw_deg)   # PX4 needs a setpoint before start
        await self.drone.offboard.start()

    async def set_position_ned(self, n, e, d, yaw_deg) -> None:
        from mavsdk.offboard import PositionNedYaw
        await self.drone.offboard.set_position_ned(PositionNedYaw(float(n), float(e), float(d), float(yaw_deg)))

    async def stop_offboard(self) -> None:
        try:
            await self.drone.offboard.stop()
        except Exception as exc:
            log.debug("offboard stop: %s", exc)

    async def inject_gps_failure(self) -> None:
        from mavsdk.failure import FailureType, FailureUnit
        await self.drone.failure.inject(FailureUnit.SENSOR_GPS, FailureType.OFF, 0)

    async def close(self) -> None:
        for t in self._tasks:
            t.cancel()


class Px4Pilot(PilotBackend):
    """Safety pilot's ELRS transmitter, emulated as MAVLink MANUAL_CONTROL.

    Uses PX4 SITL's second onboard MAVLink port (14030) so QGroundControl can
    still use 14550. PX4 must have COM_RC_IN_MODE=1 (joystick) in SIL.
    """

    def __init__(self, url: str, server_port: int):
        self.url = url
        self.server_port = server_port
        self.drone = None
        self._posctl_started = False

    async def connect(self) -> None:
        from mavsdk import System
        self.drone = System(port=self.server_port)
        await self.drone.connect(system_address=self.url)
        async for st in self.drone.core.connection_state():
            if st.is_connected:
                break

    async def send_sticks(self, x, y, z, r) -> None:
        await self.drone.manual_control.set_manual_control_input(float(x), float(y), float(z), float(r))

    async def switch_mode(self, mode: str) -> None:
        a = self.drone.action
        if mode == "RTL":
            await a.return_to_launch()
        elif mode == "LAND":
            await a.land()
        elif mode == "HOLD":
            await a.hold()
        elif mode == "POSCTL":
            await self.drone.manual_control.start_position_control()
        else:
            raise ValueError(mode)
