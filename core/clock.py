"""Simulation clock.

PX4 SITL runs in real time, so the clock runs at real time (speed 1.0).
Every component reads time and sleeps through this one clock.
"""
from __future__ import annotations

import asyncio
import sys
import time


class SimClock:
    def __init__(self, speed: float = 1.0):
        self.speed = max(float(speed), 1e-3)
        self._t0 = time.monotonic()

    def now(self) -> float:
        """Simulated seconds since the clock was created."""
        return (time.monotonic() - self._t0) * self.speed

    async def sleep(self, sim_seconds: float) -> None:
        await asyncio.sleep(max(sim_seconds, 0.0) / self.speed)


def enable_fine_timers() -> None:
    """Windows' default 15.6 ms timer tick is coarse; ask for 1 ms."""
    if sys.platform == "win32":
        try:
            import ctypes
            ctypes.windll.winmm.timeBeginPeriod(1)
        except Exception:
            pass
