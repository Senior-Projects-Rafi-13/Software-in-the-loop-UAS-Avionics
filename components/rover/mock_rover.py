"""Mock rover / base station: receives the marker report over Wi-Fi and ACKs it.

Message types (JSON)
  Pi -> rover   {"type": "telemetry", "seq", "t", "n", "e", "d", "mode", "phase"}
  Pi -> rover   {"type": "marker_report", "seq", "t", "marker_id", "n", "e",
                 "lat", "lon", "spread_m", "samples"}
  rover -> Pi   {"type": "ack", "ack_seq", "t"}
"""
from __future__ import annotations

import logging

from components.wifi.wifi_link import WifiLink
from core.clock import SimClock

log = logging.getLogger("sil.rover")


class MockRover:
    def __init__(self, link: WifiLink, clock: SimClock):
        self.link = link
        self.clock = clock
        self.reports: list[dict] = []
        self.telemetry_count = 0
        link.attach("rover", self.receive)

    def receive(self, msg: dict) -> None:
        if msg.get("type") == "telemetry":
            self.telemetry_count += 1
        elif msg.get("type") == "marker_report":
            if not any(r["seq"] == msg["seq"] for r in self.reports):
                self.reports.append(dict(msg, rx_t=self.clock.now()))
                log.info("ROVER: marker %s at N=%.2f E=%.2f", msg["marker_id"], msg["n"], msg["e"])
            self.link.send("rover", "pi", {"type": "ack", "ack_seq": msg["seq"], "t": self.clock.now()})
