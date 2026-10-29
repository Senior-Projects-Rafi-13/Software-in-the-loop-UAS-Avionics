"""Run one SIL scenario: wire every simulated component together and log it."""
from __future__ import annotations

import asyncio
import json
import logging
import time
from pathlib import Path

import numpy as np

from components.camera.camera_model import CameraModel
from components.elrs_receiver.elrs_link import ElrsPilot
from components.flight_controller.px4_params import load_params
from components.flight_controller.state_estimate import Px4Estimate
from components.gnss.gnss_model import GpsModel
from components.onboard_computer.companion import load_program, run_program
from components.onboard_computer.pi_api import PiAPI
from components.rover.mock_rover import MockRover
from components.wifi.wifi_link import WifiLink
from core.clock import SimClock
from core.config import ROOT
from core.geo import quat_to_euler_deg
from core.recorder import Recorder, RecordingFlight

log = logging.getLogger("sil.runner")


def sih_environment_params(cfg: dict) -> list[tuple[str, float, str]]:
    """Pixhawk IMU noise and outdoor wind for PX4's SIH physics (needs the SIL patch,
    components/flight_controller/px4_patches/). Set in config: imu / wind."""
    imu, wind = cfg["imu"], cfg.get("wind", {})
    wn, we = wind.get("mean_ne_m_s", [0.0, 0.0])
    return [("SIH_ACC_NOISE", float(imu["sigma_accel_m_s2"]), "float"),
            ("SIH_GYR_NOISE", float(np.radians(imu["sigma_gyro_deg_s"])), "float"),
            ("SIH_WIND_N", float(wn), "float"), ("SIH_WIND_E", float(we), "float"),
            ("SIH_WIND_GUST", float(wind.get("gust_sigma_m_s", 0.0)), "float"),
            ("SIH_WIND_TAU", float(wind.get("gust_tau_s", 2.0)), "float")]


def pick_marker(cfg: dict, rng: np.random.Generator) -> np.ndarray:
    m = cfg["marker"]
    if isinstance(m["position_ned"], (list, tuple)):
        return np.array([float(m["position_ned"][0]), float(m["position_ned"][1]), 0.0])
    aoi = cfg["site"]["area_of_interest"]
    (cn, ce), (sn, se) = aoi["center_ned"], aoi["size_m"]
    k = m.get("margin_m", 0.4)
    return np.array([rng.uniform(cn - sn / 2 + k, cn + sn / 2 - k),
                     rng.uniform(ce - se / 2 + k, ce + se / 2 - k), 0.0])


class EventScheduler:
    """Fires scenario events at a mission phase (+delay) or at a mission time."""

    def __init__(self, events: list[dict], clock: SimClock, actions: dict):
        self.events = [dict(e, fired=False) for e in events or []]
        self.clock = clock
        self.actions = actions
        self.t0: float | None = None
        self.fired: list[dict] = []
        self.recorder = None
        self._tasks: list[asyncio.Task] = []

    def notify_phase(self, phase: str, t: float) -> None:
        if phase == "TAKEOFF" and self.t0 is None:
            self.t0 = t
        for e in self.events:
            if not e["fired"] and e.get("at_phase") == phase:
                e["fired"] = True
                self._tasks.append(asyncio.create_task(self._fire(e, e.get("delay_s", 0.0))))

    async def time_loop(self) -> None:
        while True:
            await self.clock.sleep(0.1)
            if self.t0 is None:
                continue
            for e in self.events:
                if not e["fired"] and "at_s" in e and self.clock.now() - self.t0 >= e["at_s"]:
                    e["fired"] = True
                    self._tasks.append(asyncio.create_task(self._fire(e, 0.0)))

    async def _fire(self, e: dict, delay: float) -> None:
        await self.clock.sleep(delay)
        rec = {k: v for k, v in e.items() if k != "fired"}
        rec["t"] = self.clock.now()
        self.fired.append(rec)
        if self.recorder:
            self.recorder.rec("scenario.event", **{k: v for k, v in rec.items() if k != "t"})
        log.warning("[%7.2f] EVENT %s", rec["t"], e["action"])
        await self.actions[e["action"]](e)


async def run(cfg: dict, out_dir: Path | None = None, quiet: bool = False) -> dict:
    cleanup: list = []                  # always stop PX4 / the GPS feed, even after an error
    try:
        return await _run(cfg, out_dir, quiet, cleanup)
    finally:
        for fn in reversed(cleanup):
            try:
                fn()
            except Exception as exc:     # noqa: BLE001
                log.warning("cleanup: %s", exc)


async def _run(cfg: dict, out_dir: Path | None, quiet: bool, cleanup: list) -> dict:
    sim = cfg["sim"]
    backend = sim["backend"]
    rng = np.random.default_rng(sim.get("seed"))
    clock = SimClock()                 # PX4 runs in real time
    marker = pick_marker(cfg, rng)
    log.info("scenario=%s backend=%s marker at N=%.2f E=%.2f", cfg["scenario"]["name"], backend, *marker[:2])

    # ---- flight controller (the real PX4 flight software) + ELRS link ---------
    if backend not in ("px4_sih", "px4_gz"):
        raise ValueError(f"unknown backend {backend!r} (px4_sih or px4_gz)")
    px4 = gps_feed = None
    if sim.get("px4_autostart", True):
        # a fresh PX4 SITL for this run (core/px4_launcher.py)
        from core.px4_launcher import Px4Process
        px4 = Px4Process(cfg, backend, out_dir)
        cleanup.append(px4.stop)
        await asyncio.to_thread(px4.start)
    if sim.get("transport", "pymavlink") == "pymavlink":
        from components.flight_controller.px4_pymavlink import Px4MavFlight, Px4MavPilot
        inner = Px4MavFlight(cfg["companion"]["mavlink_url_sitl"], clock)
        pilot_backend = Px4MavPilot(cfg["elrs"]["mavlink_url_sitl"])
    else:
        from components.flight_controller.px4_mavsdk import Px4Flight, Px4Pilot
        inner = Px4Flight(cfg["companion"]["mavlink_url_sitl"], cfg["companion"]["mavsdk_server_port"], clock)
        pilot_backend = Px4Pilot(cfg["elrs"]["mavlink_url_sitl"], cfg["elrs"]["mavsdk_server_port"])
    rec = Recorder(clock)
    # The SIL's GPS model is PX4's GPS receiver; truth comes from PX4's physics
    from components.gnss.px4_gps_feed import Px4GpsFeed
    gps_feed = Px4GpsFeed(cfg, GpsModel(cfg, rng))
    gps_feed.rec = rec
    cleanup.append(gps_feed.stop)
    await asyncio.to_thread(gps_feed.start)
    fc = Px4Estimate(inner, gps_feed)
    fc.rec = rec

    # The simulation "world" frame is NED with its origin at the takeoff point.
    # PX4's local origin can sit elsewhere (EKF init), so capture the truth
    # position at arming and express everything relative to it.
    frame = {"origin": np.zeros(3), "set": False}

    def world(p):
        return np.asarray(p) - frame["origin"]

    # ---- camera: is the marker inside the field of view? ---------------------
    cam = CameraModel(cfg)

    def camera_reading():
        t = fc.truth()
        if not (t.armed or t.in_air):
            return None
        yaw = np.radians(quat_to_euler_deg(t.q)[2])
        return cam.look(t.t, world(t.pos), yaw, marker[:2])

    # ---- Wi-Fi + rover -------------------------------------------------------
    wifi = WifiLink(cfg, clock, lambda: world(fc.truth().pos)[:2], rec)
    rover = MockRover(wifi, clock)

    pilot = ElrsPilot(cfg, pilot_backend, clock)
    pilot.rec = rec

    # ---- connect -------------------------------------------------------------
    await fc.connect()
    params = load_params(ROOT / cfg["flight_controller"]["px4_params_file"])
    param_failures = await fc.apply_params(params)
    if param_failures:
        log.error("PX4 parameter upload failures: %s", param_failures)
    if backend == "px4_sih":
        env_fail = await fc.apply_params(sih_environment_params(cfg))
        if env_fail:
            log.error("PX4 SIH is missing the SIL patch (IMU noise / wind not applied: %s). "
                      "Run scripts/setup_ubuntu.sh again to patch and rebuild PX4.", env_fail)
            param_failures += env_fail
    await pilot.start()
    await clock.sleep(1.5)            # let the FC see the ELRS stream before arming

    # ---- mission + scenario events -----------------------------------------
    sched: EventScheduler | None = None

    def on_phase(p, t):
        sched.notify_phase(p, t)

    program_name = cfg["companion"].get("program", "marker_search")
    pi = PiAPI(cfg, RecordingFlight(fc, rec), camera_reading, wifi, clock, rec, on_phase=on_phase)
    mission_task = asyncio.create_task(run_program(load_program(program_name), pi))
    log.info("companion program: %s", program_name)

    async def a_stick(e):
        await pilot.stick_override(e.get("duration", 2.0), e.get("axis", "roll"))

    async def a_mode(e):
        await pilot.mode_switch(e["mode"])

    async def a_descent(e):
        await pilot.manual_descent(e.get("duration", 15.0))

    async def a_elrs(e):
        await pilot.link_loss(e.get("duration", 5.0))

    async def a_crash(e):
        log.error("[%7.2f] COMPANION CRASH injected - Pi stops sending setpoints", clock.now())
        pi.set_phase("COMPANION_CRASH")
        pi.stop_tasks()
        mission_task.cancel()

    async def a_gps(e):
        await fc.inject_gps_failure()

    async def a_wifi(e):
        wifi.add_outage(e.get("duration", 10.0))

    sched = EventScheduler(cfg["scenario"].get("events"), clock, {
        "stick_override": a_stick, "mode_switch": a_mode, "manual_descent": a_descent, "elrs_link_loss": a_elrs,
        "companion_crash": a_crash, "gps_failure": a_gps, "wifi_outage": a_wifi})
    sched.recorder = rec
    sched_task = asyncio.create_task(sched.time_loop())

    # ---- telemetry log (truth + what the Pi believes) ------------------------
    rows: list[dict] = []

    async def logger():
        while True:
            tr, es = fc.truth(), fc.state()
            if tr.armed and not frame["set"]:
                frame["origin"] = tr.pos.copy()
                frame["set"] = True
                log.info("world origin (takeoff point) in FC frame: %s", np.round(tr.pos, 3))
            if not frame["set"]:          # log from arming onward
                await clock.sleep(0.02)
                continue
            p, pe = world(tr.pos), world(es.pos)
            roll, pitch, yaw = quat_to_euler_deg(tr.q)
            rows.append({"t": tr.t, "n": p[0], "e": p[1], "d": p[2],
                         "vn": tr.vel[0], "ve": tr.vel[1], "vd": tr.vel[2],
                         "roll": roll, "pitch": pitch, "yaw": yaw,
                         "est_n": pe[0], "est_e": pe[1], "est_d": pe[2],
                         "mode": tr.mode, "armed": tr.armed, "in_air": tr.in_air, "phase": pi.phase})
            await clock.sleep(0.02)
    log_task = asyncio.create_task(logger())

    wall0 = time.monotonic()
    mission_result = "running"
    timeout = sim.get("timeout_s", 900)
    try:
        mission_result = await asyncio.wait_for(asyncio.shield(mission_task), timeout=timeout)
    except asyncio.CancelledError:
        mission_result = "companion_crashed"
    except asyncio.TimeoutError:
        log.error("scenario timed out after %.0f s (sim)", timeout)
    except Exception as exc:
        log.exception("companion program raised: %s", exc)
        mission_result = f"program_error: {exc}"
        pi.stop_tasks()
    # after a companion crash / pilot takeover, wait for the vehicle to land
    t_wait = clock.now()
    while clock.now() - t_wait < 300:
        tr = fc.truth()
        if not tr.armed and not tr.in_air and rows and any(r["in_air"] for r in rows):
            break
        await clock.sleep(0.5)
    await clock.sleep(1.0)

    # let a still-running report retry loop finish (it keeps trying in the background)
    for t in (sched_task, log_task):
        t.cancel()
    pi.stop_tasks()
    await pilot.close()
    await fc.close()
    gps_feed.stop()
    if px4 is not None:
        await asyncio.to_thread(px4.stop)     # also copies PX4's .ulg flight log into the run folder

    result = {
        "scenario": cfg["scenario"]["name"], "description": cfg["scenario"]["description"],
        "backend": backend, "seed": sim.get("seed"),
        "gps_sigma_m": [cfg["gps"]["sigma_h_m"], cfg["gps"]["sigma_v_m"]],
        "marker_truth": marker[:2].tolist(),
        "companion_program": program_name,
        "mission_result": mission_result,
        "phases": pi.phases,
        # what the rover actually received, and when it went out / was ACKed
        "report": rover.reports[0] if rover.reports else None,
        "report_sent_t": next((r["t"] for r in wifi.log if r["type"] == "marker_report"), None),
        "report_acked_t": next((r["t"] for r in wifi.log if r["type"] == "ack" and r["delivered"]), None),
        "rover_reports": rover.reports,
        "rover_telemetry_msgs": rover.telemetry_count,
        "override_detected": pi.override_detected,
        "pilot_actions": pilot.actions, "events_fired": sched.fired,
        "detections": [{"t": r["t"], "n": r["n"], "e": r["e"]} for r in rec.streams.get("pi.marker_fix", [])],
        "wifi": wifi.summary(), "param_failures": param_failures,
        "wall_time_s": time.monotonic() - wall0,
        "px4_gps_msgs": gps_feed.sent,
    }
    from analysis.report import evaluate, write_outputs
    result["checks"] = evaluate(cfg, result, rows)
    streams = build_streams(rec, rows, frame["origin"])
    result["stream_summary"] = summarize_streams(streams)
    if out_dir is not None:
        write_outputs(cfg, result, rows, out_dir, quiet=quiet, streams=streams)
    return result


def build_streams(rec: Recorder, rows: list[dict], origin: np.ndarray) -> dict:
    """Assemble every recorded data stream, in the takeoff-point (world) frame."""
    st = {k: list(v) for k, v in rec.streams.items()}
    o = np.asarray(origin, dtype=float)
    for name in ("pi_to_fc.setpoint", "fc_to_pi.telemetry", "gps"):
        for r in st.get(name, []):
            r["n"] = round(r["n"] - o[0], 4)
            r["e"] = round(r["e"] - o[1], 4)
            r["d"] = round(r["d"] - o[2], 4)
    st["truth.vehicle"] = [{k: (round(v, 4) if isinstance(v, float) else v) for k, v in r.items()} for r in rows]
    modes, last_mode = [], None
    for r in rows:
        if r["mode"] != last_mode:
            modes.append({"t": round(r["t"], 3), "from_mode": last_mode, "to_mode": r["mode"], "phase": r["phase"]})
            last_mode = r["mode"]
    st["fc.mode"] = modes
    return st


def summarize_streams(streams: dict) -> list[dict]:
    from core.recorder import STREAMS
    out = []
    catalog = dict(STREAMS)
    for name in streams:                       # streams a companion program added with pi.record()
        catalog.setdefault(name, ("Pi program", "-", "Recorded by the companion program (pi.record)"))
    for name, (src, dst, desc) in catalog.items():
        rows = streams.get(name, [])
        n = len(rows)
        span = (rows[-1]["t"] - rows[0]["t"]) if n > 1 else 0.0
        gaps = np.diff([r["t"] for r in rows]) if n > 2 else np.array([0.0])
        out.append({"stream": name, "from": src, "to": dst, "description": desc, "messages": n,
                    "rate_hz": round((n - 1) / span, 2) if span > 0 else 0.0,
                    "max_gap_s": round(float(gaps.max()), 3) if n > 2 else None,
                    "blocked": sum(1 for r in rows if r.get("delivered") is False) if name == "wifi.link" else None,
                    "bytes": sum(r.get("bytes", 0) for r in rows) or None})
    return out


def default_out_dir(cfg: dict) -> Path:
    stamp = time.strftime("%Y%m%d_%H%M%S")
    prog = cfg["companion"].get("program", "marker_search")
    tag = "" if prog == "marker_search" else f"_{Path(str(prog)).stem}"
    d = ROOT / cfg["sim"].get("log_dir", "runs") / f"{stamp}_{cfg['scenario']['name']}{tag}_{cfg['sim']['backend']}"
    d.mkdir(parents=True, exist_ok=True)
    return d


def dump_json(obj, path: Path) -> None:
    def conv(o):
        if isinstance(o, np.ndarray):
            return o.tolist()
        if isinstance(o, (np.floating, np.integer)):
            return o.item()
        if isinstance(o, np.bool_):
            return bool(o)
        raise TypeError(type(o))
    path.write_text(json.dumps(obj, indent=2, default=conv))
