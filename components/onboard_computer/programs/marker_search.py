"""Marker search mission (the standard Raspberry Pi program).

Take off, fly to the area of interest, sweep it until the marker is in the
camera's view, hover over it averaging fixes, send the position to the rover
over Wi-Fi (retrying until ACKed), fly home and land.

This file is the code that runs on the Raspberry Pi. It only uses the ``pi``
API (see ../pi_api.py).
"""
from __future__ import annotations

import numpy as np

from components.onboard_computer.pi_api import PiAPI
from components.onboard_computer.planner import lawnmower
from core.geo import ned_to_latlon


async def main(pi: PiAPI) -> str:
    c = pi.cfg["companion"]
    alt = c["flight_alt_m"]
    fixes: list[np.ndarray] = []              # marker positions (n, e) from each in-view frame
    looking = {"on": False}
    report: dict = {}
    acked: dict = {}

    # ---- background: camera -> marker fixes -------------------------------------
    async def camera_loop():
        period = 1.0 / pi.camera_model.rate_hz
        while True:
            await pi.sleep(period, check_control=False)
            if not looking["on"]:
                continue
            reading = pi.camera()
            if reading is None or not reading.in_fov:
                continue
            s = pi.state()
            fix = np.array([s.n, s.e]) + reading.rel_ne       # GPS position + camera offset
            fixes.append(fix)
            pi.record("pi.marker_fix", n=round(float(fix[0]), 4), e=round(float(fix[1]), 4))
            if len(fixes) == 1:
                pi.log(f"marker in view at N={fix[0]:.2f} E={fix[1]:.2f}")

    # ---- background: telemetry heartbeat to the rover ---------------------------
    async def telemetry_loop():
        seq = 0
        while True:
            s = pi.state()
            seq += 1
            pi.send_to_rover({"type": "telemetry", "seq": seq, "t": round(s.t, 3), "n": round(s.n, 3),
                              "e": round(s.e, 3), "d": round(-s.alt, 3), "mode": s.mode, "phase": pi.phase})
            await pi.sleep(1.0 / pi.cfg["wifi"]["telemetry_rate_hz"], check_control=False)

    def on_rover(msg: dict) -> None:
        if msg.get("type") == "ack" and report and msg.get("ack_seq") == report["seq"] and "t" not in acked:
            acked["t"] = pi.now()
            pi.log("rover ACKed the marker report")

    async def report_loop():
        while "t" not in acked:
            pi.send_to_rover(report)
            await pi.sleep(pi.cfg["wifi"]["report_retry_s"], check_control=False)

    pi.on_rover_message(on_rover)
    pi.spawn(camera_loop())
    pi.spawn(telemetry_loop())

    # ---- PREFLIGHT + TAKEOFF -----------------------------------------------------
    pi.set_phase("PREFLIGHT")
    await pi.wait_ready()
    await pi.arm()
    pi.set_phase("TAKEOFF")
    await pi.takeoff(alt)
    await pi.start_offboard()

    # ---- TRANSIT + SEARCH ----------------------------------------------------------
    waypoints = lawnmower(pi.cfg, pi.camera_model)
    looking["on"] = True
    pi.set_phase("TRANSIT")
    found = await pi.fly_to(*waypoints[0], alt=alt, stop_if=lambda: bool(fixes))
    if not found:
        pi.set_phase("SEARCH")
        for wp in waypoints[1:]:
            if await pi.fly_to(*wp, alt=alt, stop_if=lambda: bool(fixes)):
                found = True
                break
    if not found:
        pi.log("marker not found after the full search pattern")
        await go_home_and_land(pi, alt, looking)
        return "marker_not_found"

    # ---- CONFIRM: hover over the marker and average fixes ---------------------
    pi.set_phase("CONFIRM")
    await pi.fly_to(*fixes[0], alt=alt)
    start = len(fixes)
    t0 = pi.now()
    while pi.now() - t0 < c["confirm_timeout_s"] and len(fixes) - start < c["confirm_samples"]:
        await pi.hover(1.0 / pi.offboard_rate_hz)
    good = np.array(fixes[start:] or fixes)
    est = good.mean(axis=0)
    spread = float(np.sqrt(np.mean(np.sum((good - est) ** 2, axis=1))))
    pi.log(f"marker estimate N={est[0]:.3f} E={est[1]:.3f} (spread {spread:.3f} m, {len(good)} fixes)")

    # ---- REPORT to the rover over Wi-Fi ---------------------------------------
    pi.set_phase("REPORT")
    site = pi.cfg["site"]
    lat, lon = ned_to_latlon(est[0], est[1], site["home_lat"], site["home_lon"])
    report.update({"type": "marker_report", "seq": 1, "t": round(pi.now(), 3),
                   "marker_id": int(pi.cfg["marker"]["id"]), "n": float(est[0]), "e": float(est[1]),
                   "lat": lat, "lon": lon, "spread_m": spread, "samples": len(good)})
    pi.spawn(report_loop())                          # keeps retrying in the background
    t0 = pi.now()
    while "t" not in acked and pi.now() - t0 < c["report_timeout_s"]:
        await pi.hover(1.0 / pi.offboard_rate_hz)
    if "t" not in acked:
        pi.log(f"no ACK after {c['report_timeout_s']} s - returning, still retrying")

    await go_home_and_land(pi, alt, looking)
    return "success" if "t" in acked else "report_not_acked"


async def go_home_and_land(pi: PiAPI, alt: float, looking: dict) -> None:
    looking["on"] = False
    pi.set_phase("RETURN")
    await pi.fly_to(0.0, 0.0, alt=alt)
    await pi.hover(1.0)
    pi.set_phase("LAND")
    await pi.land()
    pi.set_phase("DONE")
