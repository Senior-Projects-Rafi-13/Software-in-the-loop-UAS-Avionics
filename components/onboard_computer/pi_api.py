"""The companion-computer API: everything code running on the Raspberry Pi can use.

A companion program (a file in ``programs/``) is just

    async def main(pi: PiAPI) -> str:
        ...
        return "success"

and only talks to the drone through ``pi``. The same calls work against the
PX4 SITL and (with the serial URL) the real Pixhawk.

Coordinates: metres from the takeoff point. ``n`` north, ``e`` east, ``alt``
height above the takeoff point (positive up). Yaw in degrees from north.

Calls (all ``await``-able ones are marked async)
  time      pi.now()                      sim seconds
            async pi.sleep(s)             wait (also checks the pilot has not taken over;
                                          background loops: pi.sleep(s, check_control=False))
  state     pi.state()                    PiState: n, e, alt, vn, ve, vd, roll, pitch, yaw,
                                          mode, armed, in_air, gps_ok  (GPS + IMU readings)
  flight    async pi.wait_ready()         FC has a position fix
            async pi.arm()                retries until PX4's pre-flight checks pass
            async pi.takeoff(alt)         PX4 takeoff mode, returns at altitude
            async pi.start_offboard()     hold the current position in OFFBOARD
            async pi.set_position(n, e, alt, yaw=0)   one offboard setpoint
            async pi.fly_to(n, e, alt=None, speed=None, stop_if=None)
                                          smooth flight there (sends setpoints for you)
            async pi.hover(seconds)
            async pi.land()               land where it is and wait for disarm
            async pi.return_to_launch()   PX4 RTL
            async pi.hold()               PX4 Hold
  camera    pi.camera()                   CameraReading(in_fov, rel_ne) or None on the ground
            pi.camera_model               field-of-view model (footprint size etc.)
  wifi      pi.send_to_rover(msg)         True if delivered (link possible)
            pi.on_rover_message(handler)  handler(msg) for messages from the rover
  bookkeeping
            pi.set_phase(name)            mission phase shown in plots / replay; scenario
                                          events can trigger on it
            pi.record(stream, **fields)   add a row to a data stream (streams/<stream>.csv)
            pi.log(text)
            pi.spawn(coro)                background task, cancelled when the program ends
            pi.cfg                        the full configuration (read only)

Manual override: while the program is flying in OFFBOARD, if PX4 leaves
OFFBOARD (pilot stick takeover, mode switch or a failsafe) the next flight call
or ``pi.sleep`` raises ``PilotTookControl``. Let it propagate (the system then
waits for the pilot to land) or catch it to react.
"""
from __future__ import annotations

import asyncio
import logging
import math
from dataclasses import dataclass
from typing import Awaitable, Callable

import numpy as np

from components.camera.camera_model import CameraModel, CameraReading
from components.wifi.wifi_link import WifiLink
from core.clock import SimClock
from core.geo import quat_to_euler_deg
from core.interfaces import FlightBackend

log = logging.getLogger("sil.pi")


class PilotTookControl(Exception):
    """PX4 left OFFBOARD while the program was flying it (pilot override or failsafe)."""


@dataclass
class PiState:
    t: float
    n: float
    e: float
    alt: float
    vn: float
    ve: float
    vd: float
    roll: float
    pitch: float
    yaw: float
    mode: str
    armed: bool
    in_air: bool
    gps_ok: bool


class PiAPI:
    def __init__(self, cfg: dict, fc: FlightBackend, camera: Callable[[], CameraReading | None],
                 wifi: WifiLink, clock: SimClock, recorder=None,
                 on_phase: Callable[[str, float], None] | None = None):
        self.cfg = cfg
        self._fc = fc
        self._camera = camera
        self._wifi = wifi
        self._clock = clock
        self._rec = recorder
        self._on_phase = on_phase or (lambda p, t: None)
        self.camera_model = CameraModel(cfg)
        self.offboard_rate_hz = float(cfg["flight_controller"]["offboard_rate_hz"])
        self.cruise_speed = float(cfg["companion"]["cruise_speed_m_s"])
        self.home = np.zeros(3)            # FC-frame position of the takeoff point (set at arming)
        self.phase = "INIT"
        self.phases: list[tuple[float, str]] = []
        self.override_detected: tuple[float, str] | None = None
        self._flying_offboard = False
        self._sp = None                     # last setpoint (n, e, alt, yaw) in takeoff frame
        self._tasks: list[asyncio.Task] = []
        self._rover_handlers: list[Callable[[dict], None]] = []
        wifi.attach("pi", self._from_rover)

    # ------------------------------------------------------------------ time
    def now(self) -> float:
        return self._clock.now()

    async def sleep(self, seconds: float, check_control: bool = True) -> None:
        """Wait. In the main flight code this also raises PilotTookControl if the pilot
        took over; background loops should pass check_control=False."""
        await self._clock.sleep(seconds)
        if check_control:
            self._check_control()

    # ------------------------------------------------------------------ state
    def state(self) -> PiState:
        s = self._fc.state()
        p = s.pos - self.home
        roll, pitch, yaw = quat_to_euler_deg(s.q)
        return PiState(s.t, float(p[0]), float(p[1]), float(-p[2]), float(s.vel[0]), float(s.vel[1]),
                       float(s.vel[2]), roll, pitch, yaw, s.mode, s.armed, s.in_air, s.gps_ok)

    def in_control(self) -> bool:
        """True while the program is flying the drone in OFFBOARD."""
        return self._flying_offboard and self._fc.state().mode == "OFFBOARD"

    def _check_control(self) -> None:
        if self._flying_offboard:
            mode = self._fc.state().mode
            if mode != "OFFBOARD":
                self._flying_offboard = False
                t = self.now()
                self.override_detected = (t, mode)
                log.warning("[%7.2f] FC left OFFBOARD (now %s) during %s -> companion stops commanding",
                            t, mode, self.phase)
                self.set_phase("PILOT_CONTROL")
                raise PilotTookControl(mode)

    # ------------------------------------------------------------------ flight
    async def wait_ready(self, timeout_s: float = 120.0) -> None:
        await self._fc.wait_ready(timeout_s)

    async def arm(self, timeout_s: float = 90.0) -> None:
        t0 = self.now()
        while True:
            try:
                await self._fc.arm()
                break
            except Exception as exc:
                if self.now() - t0 > timeout_s:
                    raise
                log.info("arming refused (%s) - retrying", exc)
                await self.sleep(2.0, check_control=False)
        self.home = self._fc.state().pos.copy()

    async def takeoff(self, alt: float, timeout_s: float = 30.0) -> None:
        await self._fc.takeoff(alt)
        t0 = self.now()
        while True:
            s = self.state()
            if s.in_air and abs(s.alt - alt) < 0.15 and s.mode in ("HOLD", "TAKEOFF"):
                return
            if s.in_air and s.mode not in ("HOLD", "TAKEOFF"):
                self.override_detected = (self.now(), s.mode)
                self.set_phase("PILOT_CONTROL")
                raise PilotTookControl(s.mode)
            if self.now() - t0 > timeout_s:
                raise TimeoutError(f"takeoff to {alt} m did not complete")
            await self._clock.sleep(0.1)

    async def start_offboard(self) -> None:
        s = self.state()
        self._sp = (s.n, s.e, s.alt, 0.0)
        sp = self._to_fc(s.n, s.e, s.alt)
        await self._fc.start_offboard(*sp, 0.0)
        # PX4 reports the new mode in its next HEARTBEAT: keep streaming the setpoint
        # until it does, so a stale mode is not mistaken for a pilot takeover.
        t0 = self.now()
        while self._fc.state().mode != "OFFBOARD":
            if self.now() - t0 > 3.0:
                raise RuntimeError(f"PX4 did not switch to OFFBOARD (mode {self._fc.state().mode})")
            await self._fc.set_position_ned(*sp, 0.0)
            await self._clock.sleep(1.0 / self.offboard_rate_hz)
        self._flying_offboard = True
        await self._clock.sleep(1.0 / self.offboard_rate_hz)

    async def set_position(self, n: float, e: float, alt: float, yaw: float = 0.0) -> None:
        self._check_control()
        self._sp = (n, e, alt, yaw)
        await self._fc.set_position_ned(*self._to_fc(n, e, alt), yaw)

    async def fly_to(self, n: float, e: float, alt: float | None = None, speed: float | None = None,
                     accept_m: float | None = None, stop_if: Callable[[], bool] | None = None) -> bool:
        """Fly smoothly to (n, e, alt), streaming setpoints. Returns True if ``stop_if()`` ended it early."""
        if self._sp is None:
            raise RuntimeError("call start_offboard() first")
        alt = self._sp[2] if alt is None else alt
        speed = self.cruise_speed if speed is None else speed
        accept = self.cfg["companion"]["waypoint_accept_radius_m"] if accept_m is None else accept_m
        goal = np.array([n, e, alt], dtype=float)
        sp = np.array(self._sp[:3], dtype=float)
        dt = 1.0 / self.offboard_rate_hz
        elapsed = dt
        while True:
            delta = goal - sp
            dist = float(np.linalg.norm(delta))
            step = speed * elapsed
            sp = goal.copy() if dist <= step else sp + delta / dist * step
            t0 = self.now()
            await self.set_position(*sp, self._sp[3])
            await self.sleep(dt)
            elapsed = min(self.now() - t0, max(5 * dt, 0.05 * self._clock.speed))
            if stop_if is not None and stop_if():
                return True
            s = self.state()
            if dist <= step and math.dist((s.n, s.e, s.alt), goal) < accept:
                return False

    async def hover(self, seconds: float) -> None:
        t0 = self.now()
        while self.now() - t0 < seconds:
            if self._sp is not None and self._flying_offboard:
                await self.set_position(*self._sp)
            await self.sleep(1.0 / self.offboard_rate_hz)

    async def land(self, wait: bool = True) -> None:
        self._flying_offboard = False
        await self._fc.land()
        if wait:
            await self.wait_landed()

    async def return_to_launch(self) -> None:
        self._flying_offboard = False
        await self._fc.return_to_launch()

    async def hold(self) -> None:
        self._flying_offboard = False
        await self._fc.hold()

    async def wait_landed(self, timeout_s: float = 600.0) -> None:
        t0 = self.now()
        seen_air = self._fc.state().in_air
        while self.now() - t0 < timeout_s:
            s = self._fc.state()
            seen_air |= s.in_air
            if not s.armed and (seen_air or self.now() - t0 > 5):
                return
            await self._clock.sleep(0.2)

    def _to_fc(self, n: float, e: float, alt: float) -> tuple[float, float, float]:
        return float(self.home[0] + n), float(self.home[1] + e), float(self.home[2] - alt)

    # ------------------------------------------------------------------ camera
    def camera(self) -> CameraReading | None:
        r = self._camera()
        if r is not None:
            self.record("camera.fov", in_fov=r.in_fov, phase=self.phase,
                        rel_n=None if r.rel_ne is None else round(float(r.rel_ne[0]), 3),
                        rel_e=None if r.rel_ne is None else round(float(r.rel_ne[1]), 3))
        return r

    # ------------------------------------------------------------------ wifi
    def send_to_rover(self, msg: dict) -> bool:
        return self._wifi.send("pi", "rover", msg)

    def on_rover_message(self, handler: Callable[[dict], None]) -> None:
        self._rover_handlers.append(handler)

    def _from_rover(self, msg: dict) -> None:
        for h in self._rover_handlers:
            h(msg)

    # ------------------------------------------------------------------ bookkeeping
    def set_phase(self, name: str) -> None:
        self.phase = name
        t = self.now()
        self.phases.append((t, name))
        log.info("[%7.2f] PHASE %s", t, name)
        self._on_phase(name, t)

    def record(self, stream: str, **fields) -> None:
        if self._rec:
            self._rec.rec(stream, **fields)

    def log(self, text: str) -> None:
        log.info("[%7.2f] %s", self.now(), text)

    def spawn(self, coro: Awaitable) -> asyncio.Task:
        t = asyncio.create_task(coro)
        self._tasks.append(t)
        return t

    def stop_tasks(self) -> None:
        for t in self._tasks:
            t.cancel()
