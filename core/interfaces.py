"""Abstract interfaces between the Pi 5 software and the flight controller.

The mission code only talks to ``FlightBackend``. The same mission code runs
against:
  * PX4 SITL (real PX4 firmware, Gazebo or SIH physics) via MAVSDK
  * the real Pixhawk 6C over TELEM2 (MAVSDK serial URL) - hardware stage
"""
from __future__ import annotations

import asyncio
import time
from abc import ABC, abstractmethod
from typing import Callable
from dataclasses import dataclass, field

import numpy as np


@dataclass
class VehicleState:
    t: float = 0.0                                   # sim time [s]
    pos: np.ndarray = field(default_factory=lambda: np.zeros(3))   # NED [m]
    vel: np.ndarray = field(default_factory=lambda: np.zeros(3))   # NED [m/s]
    q: tuple = (1.0, 0.0, 0.0, 0.0)                  # body->NED quaternion (w, x, y, z)
    armed: bool = False
    in_air: bool = False
    mode: str = "UNKNOWN"                            # MAVSDK FlightMode name
    gps_ok: bool = True
    home_lat: float = 0.0
    home_lon: float = 0.0

    def copy(self) -> "VehicleState":
        return VehicleState(self.t, self.pos.copy(), self.vel.copy(), self.q, self.armed,
                            self.in_air, self.mode, self.gps_ok,
                            self.home_lat, self.home_lon)


class FlightBackend(ABC):
    """What the companion computer can do with the flight controller."""

    name = "abstract"

    @abstractmethod
    async def connect(self) -> None: ...

    @abstractmethod
    async def wait_ready(self, timeout_s: float = 60.0) -> None:
        """Block until the FC reports a valid position estimate and home."""

    @abstractmethod
    def state(self) -> VehicleState:
        """Latest telemetry (the FC's own estimate)."""

    @abstractmethod
    async def arm(self) -> None: ...

    @abstractmethod
    async def takeoff(self, alt_m: float) -> None: ...

    @abstractmethod
    async def land(self) -> None: ...

    @abstractmethod
    async def return_to_launch(self) -> None: ...

    @abstractmethod
    async def hold(self) -> None: ...

    @abstractmethod
    async def start_offboard(self, n: float, e: float, d: float, yaw_deg: float) -> None: ...

    @abstractmethod
    async def set_position_ned(self, n: float, e: float, d: float, yaw_deg: float) -> None: ...

    @abstractmethod
    async def stop_offboard(self) -> None: ...

    async def apply_params(self, params: list[tuple[str, float, str]]) -> list[str]:
        """Upload FC parameters; returns a list of failures. Default: no-op."""
        return []

    async def inject_gps_failure(self) -> None:
        raise NotImplementedError

    async def close(self) -> None:
        pass


# Transmitter mode-switch positions -> the flight mode PX4 reports (MAVSDK names)
SWITCH_TO_MODE = {"RTL": "RETURN_TO_LAUNCH", "LAND": "LAND", "HOLD": "HOLD", "POSCTL": "POSCTL"}


class PilotBackend(ABC):
    """The safety pilot's transmitter (ELRS) as seen by the flight controller."""

    @abstractmethod
    async def connect(self) -> None: ...

    @abstractmethod
    async def send_sticks(self, x: float, y: float, z: float, r: float) -> None:
        """x: pitch (+fwd), y: roll (+right), z: throttle 0..1 (0.5 = hold alt), r: yaw. -1..1."""

    @abstractmethod
    async def switch_mode(self, mode: str) -> None:
        """Transmitter mode switch: 'POSCTL', 'HOLD', 'RTL' or 'LAND'."""

    async def close(self) -> None:
        pass


async def wait_until_settled(is_ok: Callable[[], bool], velocity: Callable[[], np.ndarray],
                             timeout_s: float, what: str, v_max: float = 0.3, hold_s: float = 3.0) -> None:
    """Shared by the PX4 transports: wait for health flags + an EKF that has stopped
    drifting (|v| < v_max for hold_s seconds). PX4's own arming checks do the rest."""
    t0 = time.monotonic()
    still_since = None
    while time.monotonic() - t0 < timeout_s:
        if is_ok() and np.linalg.norm(velocity()) < v_max:
            still_since = still_since or time.monotonic()
            if time.monotonic() - still_since > hold_s:
                return
        else:
            still_since = None
        await asyncio.sleep(0.2)
    raise TimeoutError(f"PX4 never settled: {what}")
