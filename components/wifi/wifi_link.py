"""Wi-Fi link (Pi 5 onboard Wi-Fi <-> rover / base station).

Only two things are modelled:
  1. Is communication possible right now?  Yes when the drone is within
     ``range_m`` of the base station and no scenario outage is active.
  2. What was transferred.  Every message is logged (time, direction, type,
     size, delivered or blocked and why) to the ``wifi.link`` data stream.
Delivery is instant when possible; nothing is delivered otherwise.

Endpoints register a handler with ``attach(name, handler)`` and send with
``send(src, dst, msg)``. Message formats are documented in
components/rover/mock_rover.py.
"""
from __future__ import annotations

import json
import logging
from typing import Callable

import numpy as np

from core.clock import SimClock

log = logging.getLogger("sil.wifi")


class WifiLink:
    def __init__(self, cfg: dict, clock: SimClock, drone_ne: Callable[[], np.ndarray], recorder=None):
        w = cfg["wifi"]
        self.range_m = float(w["range_m"])
        self.base_ne = np.array(w["base_station_ned"], dtype=float)
        self.outages: list[list[float]] = [list(o) for o in w.get("outages", [])]   # [start_s, duration_s] (sim time)
        self.clock = clock
        self.drone_ne = drone_ne
        self.rec = recorder
        self.handlers: dict[str, Callable[[dict], None]] = {}
        self.log: list[dict] = []

    def attach(self, name: str, handler: Callable[[dict], None]) -> None:
        self.handlers[name] = handler

    def add_outage(self, duration_s: float) -> None:
        self.outages.append([self.clock.now(), duration_s])

    def status(self) -> tuple[bool, str, float]:
        """(possible, reason, distance to base station [m])."""
        dist = float(np.linalg.norm(np.asarray(self.drone_ne(), dtype=float) - self.base_ne))
        t = self.clock.now()
        if any(s <= t < s + d for s, d in self.outages):
            return False, "outage", dist
        if dist > self.range_m:
            return False, "out_of_range", dist
        return True, "ok", dist

    def send(self, src: str, dst: str, msg: dict) -> bool:
        ok, reason, dist = self.status()
        row = {"t": round(self.clock.now(), 3), "from": src, "to": dst, "type": msg.get("type", "?"),
               "seq": msg.get("seq", msg.get("ack_seq")), "bytes": len(json.dumps(msg)),
               "delivered": ok, "reason": reason, "distance_m": round(dist, 2)}
        self.log.append(row)
        if self.rec:
            self.rec.rec("wifi.link", **{k: v for k, v in row.items() if k != "t"})
        if ok and dst in self.handlers:
            self.handlers[dst](msg)
        return ok

    def summary(self) -> dict:
        sent = len(self.log)
        ok = sum(r["delivered"] for r in self.log)
        return {"messages": sent, "delivered": ok, "blocked": sent - ok,
                "bytes_delivered": sum(r["bytes"] for r in self.log if r["delivered"]),
                "blocked_reasons": sorted({r["reason"] for r in self.log if not r["delivered"]})}
