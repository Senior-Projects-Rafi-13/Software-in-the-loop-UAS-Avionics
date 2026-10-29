"""Safety pilot + ExpressLRS 2.4 GHz link simulator (manual override, UAS-5).

Streams stick positions to the flight controller at the ELRS packet rate with
the ELRS link latency, exactly as a transmitter would keep doing all flight.
Scripted pilot actions (from the scenario file) are:
  stick_override  push a stick past COM_RC_STICK_OV for ``duration`` s
  mode_switch     flip the transmitter mode switch (RTL / LAND / HOLD / POSCTL)
  link_loss       ELRS link drops for ``duration`` s (transmitter off / out of range)
  manual_descent  fly down with the throttle stick for ``duration`` s (e.g. landing by hand
                  in Altitude mode when PX4 has no position and refuses LAND)
"""
from __future__ import annotations

import asyncio
import logging

from core.clock import SimClock
from core.interfaces import PilotBackend

log = logging.getLogger("sil.pilot")


class ElrsPilot:
    def __init__(self, cfg: dict, backend: PilotBackend, clock: SimClock):
        e = cfg["elrs"]
        self.backend = backend
        self.clock = clock
        self.rate = float(e["packet_rate_hz"])
        self.latency = float(e["link_latency_ms"]) / 1000.0
        self.level = float(e["stick_override_level"])
        self.sticks = (0.0, 0.0, 0.5, 0.0)
        self.link_up = True
        self.actions: list[dict] = []     # what the pilot did, when (for override timing)
        self._task = None
        self._pending: set[asyncio.Task] = set()
        self.rec = None                   # optional sil.recorder.Recorder

    async def start(self) -> None:
        await self.backend.connect()
        await self.backend.send_sticks(*self.sticks)
        self._task = asyncio.create_task(self._stream())

    async def _stream(self) -> None:
        period = 1.0 / self.rate
        while True:
            if self.link_up:
                self._deliver(self.backend.send_sticks, *self.sticks)
            await self.clock.sleep(period)

    def _deliver(self, fn, *args) -> None:
        """Run fn(*args) after the ELRS latency (sim time)."""
        t_sent = self.clock.now()

        async def later():
            await self.clock.sleep(self.latency)
            try:
                await fn(*args)
                ok = "ok"
            except Exception as exc:
                log.warning("pilot command failed: %s", exc)
                ok = f"failed: {exc}"
            if self.rec:
                lat = round((self.clock.now() - t_sent) * 1000, 1)
                if fn.__name__ == "send_sticks":
                    x, y, z, r = args
                    self.rec.rec("elrs_to_fc.sticks", pitch=round(x, 3), roll=round(y, 3), throttle=round(z, 3),
                                 yaw=round(r, 3), latency_ms=lat, result=ok)
                else:
                    self.rec.rec("elrs_to_fc.switch", mode=args[0], latency_ms=lat, result=ok)
        t = asyncio.create_task(later())
        self._pending.add(t)
        t.add_done_callback(self._pending.discard)

    # ------------------------------------------------------------ scripted acts
    async def stick_override(self, duration: float = 2.0, axis: str = "roll") -> None:
        t = self.clock.now()
        self.actions.append({"t": t, "action": "stick_override", "axis": axis})
        log.warning("PILOT: stick override (%s) at t=%.2f", axis, t)
        x, y, z, r = 0.0, 0.0, 0.5, 0.0
        if axis == "roll":
            y = self.level
        elif axis == "pitch":
            x = -self.level
        elif axis == "throttle":
            z = 0.5 - self.level / 2
        self.sticks = (x, y, z, r)
        await self.clock.sleep(duration)
        self.sticks = (0.0, 0.0, 0.5, 0.0)

    async def manual_descent(self, duration: float = 15.0) -> None:
        t = self.clock.now()
        self.actions.append({"t": t, "action": "manual_descent", "duration": duration})
        log.warning("PILOT: landing by hand (throttle down) at t=%.2f", t)
        self.sticks = (0.0, 0.0, 0.2, 0.0)
        await self.clock.sleep(duration)
        self.sticks = (0.0, 0.0, 0.0, 0.0)          # throttle fully down: PX4's land detector disarms

    async def mode_switch(self, mode: str) -> None:
        t = self.clock.now()
        self.actions.append({"t": t, "action": "mode_switch", "mode": mode})
        log.warning("PILOT: mode switch -> %s at t=%.2f", mode, t)
        if self.link_up:
            self._deliver(self.backend.switch_mode, mode)

    async def link_loss(self, duration: float) -> None:
        t = self.clock.now()
        self.actions.append({"t": t, "action": "link_loss", "duration": duration})
        log.warning("ELRS: link lost for %.1f s at t=%.2f", duration, t)
        self.link_up = False
        await self.clock.sleep(duration)
        self.link_up = True
        self.actions.append({"t": self.clock.now(), "action": "link_restored"})
        log.warning("ELRS: link restored")

    async def close(self) -> None:
        if self._task:
            self._task.cancel()
        await self.backend.close()
