#!/usr/bin/env python3
"""Self-checks for the SIL.  python3 tests/run_tests.py   [--quick]

  default  model checks + the nominal mission flown on the real PX4 (~4 min;
           needs the one-time PX4 setup - on Windows run it inside WSL)
  --quick  model checks only (seconds, no PX4 needed)
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from components.camera.camera_model import CameraModel  # noqa: E402
from components.gnss.gnss_model import GpsModel  # noqa: E402
from components.onboard_computer.planner import lawnmower  # noqa: E402
from components.wifi.wifi_link import WifiLink  # noqa: E402
from core.clock import SimClock  # noqa: E402
from core.config import ROOT, load_config  # noqa: E402
from core.geo import latlon_to_ned, ned_to_latlon, quat_to_rot, euler_to_quat  # noqa: E402

FAILS = []


def check(name, cond, detail=""):
    print(f"  [{'ok' if cond else 'FAIL'}] {name} {detail}")
    if not cond:
        FAILS.append(name)


def test_config():
    print("config")
    for p in sorted((ROOT / "scenarios").glob("*.yaml")):
        cfg = load_config(p.stem)
        check(f"scenario {p.stem} loads", cfg["scenario"]["name"] == p.stem)


def test_geo():
    print("geometry")
    lat, lon = ned_to_latlon(12.3, -4.5, 40.0, -105.0)
    n, e = latlon_to_ned(lat, lon, 40.0, -105.0)
    check("ned<->latlon round trip", abs(n - 12.3) < 1e-6 and abs(e + 4.5) < 1e-6)
    R = quat_to_rot(*euler_to_quat(0, 0, math.pi / 2))
    check("yaw 90 deg maps body x to East", np.allclose(R @ [1, 0, 0], [0, 1, 0], atol=1e-9))


def test_camera_fov():
    print("camera field of view")
    cfg = load_config()
    cam = CameraModel(cfg)
    along, cross = cam.footprint(1.5)
    check("footprint at 1.5 m", abs(along - 2 * 1.5 * math.tan(math.radians(33.5))) < 1e-9
          and abs(cross - 2 * 1.5 * math.tan(math.radians(51))) < 1e-9, f"({along:.2f} x {cross:.2f} m)")
    drone = np.array([10.0, 10.0, -1.5])
    check("target straight below is in view", cam.look(0, drone, 0.0, np.array([10.0, 10.0])).in_fov)
    check("target just inside the cross-track edge", cam.look(0, drone, 0.0, np.array([10.0, 10 + cross / 2 - 0.01])).in_fov)
    check("target just outside the cross-track edge", not cam.look(0, drone, 0.0, np.array([10.0, 10 + cross / 2 + 0.01])).in_fov)
    check("heading rotates the footprint (yaw 90: east is along-track)",
          not cam.look(0, drone, math.pi / 2, np.array([10.0, 10 + along / 2 + 0.05])).in_fov
          and cam.look(0, drone, math.pi / 2, np.array([10.0, 10 + along / 2 - 0.05])).in_fov)
    r = cam.look(0, drone, 0.0, np.array([10.4, 9.7]))
    check("reading gives the target offset", r.in_fov and np.allclose(r.rel_ne, [0.4, -0.3]))
    check("on the ground nothing is in view", not cam.look(0, np.array([10.0, 10.0, 0.0]), 0.0, np.array([10.0, 10.0])).in_fov)


def test_planner():
    print("search planner")
    cfg = load_config()
    cam = CameraModel(cfg)
    wps = lawnmower(cfg, cam)
    alt = cfg["companion"]["flight_alt_m"]
    aoi = cfg["site"]["area_of_interest"]
    (cn, ce), (sn, se) = aoi["center_ned"], aoi["size_m"]
    path = []
    for a, b in zip(wps[:-1], wps[1:]):
        for s in np.linspace(0, 1, 40):
            path.append(a + s * (b - a))
    pts = [(n, e) for n in np.linspace(cn - sn / 2, cn + sn / 2, 11) for e in np.linspace(ce - se / 2, ce + se / 2, 11)]
    covered = sum(any(cam.look(0, np.array([p[0], p[1], -alt]), 0.0, np.array(q)).in_fov for p in path) for q in pts)
    check("lawnmower brings every AOI point into view", covered == len(pts), f"({covered}/{len(pts)})")


def test_sensors():
    print("GPS")
    cfg = load_config()
    rng = np.random.default_rng(0)
    gps = GpsModel(cfg, rng)
    errs = np.array([gps.measure(np.zeros(3)) for _ in range(4000)])
    check("GPS horizontal error ~ sigma_h", abs(errs[:, 0].std() - cfg["gps"]["sigma_h_m"]) < 0.1 * cfg["gps"]["sigma_h_m"],
          f"({errs[:, 0].std():.4f} m)")
    check("GPS error is zero-mean", abs(errs[:, 0].mean()) < 0.1 * cfg["gps"]["sigma_h_m"])
    g2 = GpsModel(dict(cfg, gps=dict(cfg["gps"], corr_time_s=60.0)), np.random.default_rng(1))
    w = np.array([g2.error(k * 0.1) for k in range(20000)])
    check("wandering GPS error moves smoothly", np.abs(np.diff(w[:, 0])).max() < 0.1,
          f"(max step {np.abs(np.diff(w[:, 0])).max():.4f} m)")


def test_wifi():
    print("Wi-Fi link")
    cfg = load_config()
    pos = {"ne": np.array([0.0, 0.0])}
    link = WifiLink(cfg, SimClock(), lambda: pos["ne"])
    got = []
    link.attach("rover", got.append)
    check("in range -> delivered", link.send("pi", "rover", {"type": "telemetry", "seq": 1}) and len(got) == 1)
    pos["ne"] = np.array(cfg["wifi"]["base_station_ned"]) + [cfg["wifi"]["range_m"] + 1, 0]
    check("out of range -> blocked", not link.send("pi", "rover", {"type": "telemetry", "seq": 2}) and len(got) == 1)
    pos["ne"] = np.array([0.0, 0.0])
    link.add_outage(100.0)
    check("outage -> blocked", link.status()[1] == "outage")
    check("every message logged", len(link.log) == 2 and link.log[1]["reason"] == "out_of_range")


def test_programs():
    print("Raspberry Pi programs")
    from components.onboard_computer.companion import list_programs, load_program
    import inspect
    progs = list_programs()
    check("at least one program", len(progs) >= 1, f"({', '.join(n for n, _ in progs)})")
    for name, _ in progs:
        try:
            main = load_program(name)
            check(f"{name} has async main(pi)", inspect.iscoroutinefunction(main))
        except Exception as exc:
            check(f"{name} loads", False, repr(exc))


def test_px4_mission():
    print("end-to-end mission on the real PX4 (SIH, real time)")
    import asyncio
    from core.runner import run
    cfg = load_config("nominal", ["sim.backend=px4_sih"])
    res = asyncio.run(run(cfg, None, quiet=True))
    fails = [c["id"] for c in res["checks"] if c["status"] == "FAIL"]
    check("PX4 accepted every SIL parameter", not res["param_failures"], str(res["param_failures"]))
    check("PX4 received the GPS feed", (res.get("px4_gps_msgs") or 0) > 100, f"({res.get('px4_gps_msgs')} msgs)")
    check("nominal on real PX4 passes all requirement checks", not fails,
          f"(result {res['mission_result']}, fails {fails})")


if __name__ == "__main__":
    import logging
    from core.clock import enable_fine_timers
    enable_fine_timers()
    logging.basicConfig(level=logging.ERROR)
    test_config()
    test_geo()
    test_camera_fov()
    test_planner()
    test_sensors()
    test_wifi()
    test_programs()
    if "--quick" not in sys.argv:
        test_px4_mission()
    print("\nALL OK" if not FAILS else f"\nFAILED: {FAILS}")
    sys.exit(1 if FAILS else 0)
