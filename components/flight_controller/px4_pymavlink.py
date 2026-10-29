"""PX4 through pymavlink - an alternative transport to MAVSDK.

Same behaviour as px4_mavsdk.py, built on raw MAVLink messages. Useful when
MAVSDK's mavsdk_server binary is unavailable for a platform, and as a
cross-check that mission behaviour does not depend on the MAVLink library.
Select with  --set sim.transport=pymavlink  (needs `pip install pymavlink`).
"""
from __future__ import annotations

import asyncio
import logging
import math
import threading
import time

import numpy as np

from core.clock import SimClock
from core.interfaces import FlightBackend, PilotBackend, VehicleState, wait_until_settled

log = logging.getLogger("sil.px4mav")

# PX4 custom modes: (main, sub) <-> MAVSDK FlightMode names
_MODES = {(1, 0): "MANUAL", (2, 0): "ALTCTL", (3, 0): "POSCTL", (5, 0): "ACRO", (6, 0): "OFFBOARD",
          (7, 0): "STABILIZED", (4, 1): "READY", (4, 2): "TAKEOFF", (4, 3): "HOLD", (4, 4): "MISSION",
          (4, 5): "RETURN_TO_LAUNCH", (4, 6): "LAND", (4, 8): "FOLLOW_ME", (4, 9): "LAND"}
_SET = {"HOLD": (4, 3), "RTL": (4, 5), "LAND": (4, 6), "POSCTL": (3, 0), "OFFBOARD": (6, 0)}


def _url(url: str) -> str:
    # accept MAVSDK style URLs from the config
    if url.startswith("udpin://"):
        return "udpin:" + url[len("udpin://"):]
    if url.startswith("serial://"):
        dev, _, baud = url[len("serial://"):].rpartition(":")
        return f"{dev},{baud}" if dev else url
    return url


class _Link:
    def __init__(self, url: str, sysid: int, compid: int):
        from pymavlink import mavutil
        self.mavutil = mavutil
        self.m = mavutil.mavlink_connection(_url(url), source_system=sysid, source_component=compid,
                                            dialect="common")
        self.msgs: dict = {}
        self.acks: dict = {}
        self._stop = False
        self.on_msg = None
        self.thread = threading.Thread(target=self._rx, daemon=True)
        self.thread.start()
        self.hb_thread = threading.Thread(target=self._hb, daemon=True)
        self.hb_thread.start()

    def _rx(self):
        while not self._stop:
            msg = self.m.recv_match(blocking=True, timeout=0.1)
            if msg is None:
                continue
            t = msg.get_type()
            if t == "BAD_DATA":
                continue
            self.msgs[t] = (time.monotonic(), msg)
            if t == "COMMAND_ACK":
                self.acks[msg.command] = msg
            if self.on_msg:
                self.on_msg(t, msg)

    def _hb(self):
        mav = self.mavutil.mavlink
        while not self._stop:
            try:
                self.m.mav.heartbeat_send(mav.MAV_TYPE_ONBOARD_CONTROLLER, mav.MAV_AUTOPILOT_INVALID, 0, 0, 0)
            except Exception:
                pass
            time.sleep(1.0)

    @property
    def target(self):
        return self.m.target_system or 1, self.m.target_component or 1

    async def wait_heartbeat(self, timeout=60):
        t0 = time.monotonic()
        while "HEARTBEAT" not in self.msgs:
            if time.monotonic() - t0 > timeout:
                raise TimeoutError("no HEARTBEAT from PX4 - is SITL running?")
            await asyncio.sleep(0.1)
        hb = self.msgs["HEARTBEAT"][1]
        self.m.target_system = hb.get_srcSystem()
        self.m.target_component = hb.get_srcComponent()

    async def command(self, cmd, *params, timeout=3.0, retries=2):
        p = list(params) + [0.0] * (7 - len(params))
        for _ in range(retries + 1):
            self.acks.pop(cmd, None)
            self.m.mav.command_long_send(*self.target, cmd, 0, *p)
            t0 = time.monotonic()
            while time.monotonic() - t0 < timeout:
                ack = self.acks.get(cmd)
                if ack is not None:
                    if ack.result not in (0, 5):     # ACCEPTED, IN_PROGRESS
                        raise RuntimeError(f"command {cmd} rejected (result {ack.result})")
                    return
                await asyncio.sleep(0.02)
        raise TimeoutError(f"no ACK for command {cmd}")

    async def set_mode(self, name: str):
        main, sub = _SET[name]
        mav = self.mavutil.mavlink
        await self.command(mav.MAV_CMD_DO_SET_MODE, mav.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, main, sub)

    def close(self):
        self._stop = True


class Px4MavFlight(FlightBackend):
    name = "px4"

    def __init__(self, url: str, clock: SimClock):
        self.url = url
        self.clock = clock
        self.link: _Link | None = None
        self._s = VehicleState()
        self._home = False
        self._gps_fix = 0

    async def connect(self) -> None:
        self.link = _Link(self.url, 245, 191)
        self.link.on_msg = self._on_msg
        await self.link.wait_heartbeat()
        mav = self.link.mavutil.mavlink
        for msg_id, hz in ((mav.MAVLINK_MSG_ID_LOCAL_POSITION_NED, 30), (mav.MAVLINK_MSG_ID_ATTITUDE_QUATERNION, 30),
                           (mav.MAVLINK_MSG_ID_HEARTBEAT, 20), (mav.MAVLINK_MSG_ID_EXTENDED_SYS_STATE, 10),
                           (mav.MAVLINK_MSG_ID_HOME_POSITION, 1),
                           (mav.MAVLINK_MSG_ID_GPS_RAW_INT, 5), (mav.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 5)):
            try:
                await self.link.command(mav.MAV_CMD_SET_MESSAGE_INTERVAL, msg_id, 1e6 / hz, timeout=1.0, retries=1)
            except Exception as exc:
                log.debug("interval %s: %s", msg_id, exc)
        log.info("PX4 connected (pymavlink)")

    def _on_msg(self, t, m):
        s = self._s
        if t == "LOCAL_POSITION_NED":
            s.pos = np.array([m.x, m.y, m.z])
            s.vel = np.array([m.vx, m.vy, m.vz])
        elif t == "ATTITUDE_QUATERNION":
            s.q = (m.q1, m.q2, m.q3, m.q4)
        elif t == "HEARTBEAT" and m.autopilot == 12 and m.get_srcSystem() == self.link.m.target_system:
            # PX4 autopilot only (PX4 forwards other nodes' heartbeats on this link)
            main = (m.custom_mode >> 16) & 0xFF
            sub = (m.custom_mode >> 24) & 0xFF
            s.mode = _MODES.get((main, sub if main == 4 else 0), f"PX4_{main}_{sub}")
            s.armed = bool(m.base_mode & 128)
        elif t == "EXTENDED_SYS_STATE":
            s.in_air = m.landed_state in (2, 3, 4)
        elif t == "HOME_POSITION":
            s.home_lat, s.home_lon = m.latitude * 1e-7, m.longitude * 1e-7
            self._home = True
        elif t == "GPS_RAW_INT":
            self._gps_fix = m.fix_type
            s.gps_ok = m.fix_type >= 3

    async def wait_ready(self, timeout_s: float = 120.0) -> None:
        def ok():
            return self._home and "LOCAL_POSITION_NED" in self.link.msgs and self._gps_fix >= 3
        await wait_until_settled(ok, lambda: self._s.vel, timeout_s, "GPS fix / home / EKF")

    def state(self) -> VehicleState:
        s = self._s.copy()
        s.t = self.clock.now()
        return s

    async def apply_params(self, params):
        mav = self.link.mavutil.mavlink
        failures = []
        for name, value, typ in params:
            ptype = mav.MAV_PARAM_TYPE_INT32 if typ == "int" else mav.MAV_PARAM_TYPE_REAL32
            if typ == "int":   # PX4 uses byte-wise int encoding in the float field
                import struct
                fval = struct.unpack("<f", struct.pack("<i", int(value)))[0]
            else:
                fval = float(value)
            ok = False
            for _ in range(3):
                self.link.msgs.pop("PARAM_VALUE", None)
                self.link.m.mav.param_set_send(*self.link.target, name.encode(), fval, ptype)
                t0 = time.monotonic()
                while time.monotonic() - t0 < 1.0:
                    pv = self.link.msgs.get("PARAM_VALUE")
                    if pv and pv[1].param_id == name:
                        ok = True
                        break
                    await asyncio.sleep(0.02)
                if ok:
                    break
            if not ok:
                failures.append(f"{name}: no PARAM_VALUE echo")
        return failures

    async def arm(self) -> None:
        await self.link.command(self.link.mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 1)

    async def takeoff(self, alt_m: float) -> None:
        mav = self.link.mavutil.mavlink
        await self.apply_params([("MIS_TAKEOFF_ALT", alt_m, "float")])
        nan = float("nan")
        await self.link.command(mav.MAV_CMD_NAV_TAKEOFF, nan, 0, 0, nan, nan, nan, nan)

    async def land(self) -> None:
        await self.link.set_mode("LAND")

    async def return_to_launch(self) -> None:
        await self.link.set_mode("RTL")

    async def hold(self) -> None:
        await self.link.set_mode("HOLD")

    async def start_offboard(self, n, e, d, yaw_deg) -> None:
        for _ in range(10):                 # PX4 wants a setpoint stream before switching
            await self.set_position_ned(n, e, d, yaw_deg)
            await asyncio.sleep(0.05)
        await self.link.set_mode("OFFBOARD")

    async def set_position_ned(self, n, e, d, yaw_deg) -> None:
        mav = self.link.mavutil.mavlink
        self.link.m.mav.set_position_target_local_ned_send(
            0, *self.link.target, mav.MAV_FRAME_LOCAL_NED, 2552, float(n), float(e), float(d),
            0, 0, 0, 0, 0, 0, math.radians(yaw_deg), 0)

    async def stop_offboard(self) -> None:
        pass

    async def inject_gps_failure(self) -> None:
        mav = self.link.mavutil.mavlink
        await self.link.command(mav.MAV_CMD_INJECT_FAILURE, mav.FAILURE_UNIT_SENSOR_GPS, mav.FAILURE_TYPE_OFF, 0)

    async def close(self) -> None:
        if self.link:
            self.link.close()


class Px4MavPilot(PilotBackend):
    def __init__(self, url: str):
        self.url = url
        self.link: _Link | None = None

    async def connect(self) -> None:
        self.link = _Link(self.url, 246, 1)
        await self.link.wait_heartbeat()

    async def send_sticks(self, x, y, z, r) -> None:
        self.link.m.mav.manual_control_send(self.link.target[0], int(x * 1000), int(y * 1000),
                                            int(z * 1000), int(r * 1000), 0)

    async def switch_mode(self, mode: str) -> None:
        await self.link.set_mode(mode)

    async def close(self) -> None:
        if self.link:
            self.link.close()
