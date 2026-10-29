"""Start and stop PX4 SITL (the real PX4 flight software) for each run.

Every run gets a fresh PX4: default parameters, then the SIL uploads
components/flight_controller/px4_sil.params. That way one scenario's state
(EKF, failsafe latches, home) can never leak into the next.

  px4_sih  PX4's built-in physics (SIH). No GPU, starts in ~10 s.   <- standard
  px4_gz   Gazebo Harmonic physics with PX4's x500 quad.

PX4 runs on Linux (native Ubuntu or WSL2 on Windows). Its console output goes
to px4.log in the run folder, and PX4's own flight log (.ulg, open it in
https://review.px4.io or PlotJuggler) is copied there after the run.
"""
from __future__ import annotations

import logging
import os
import shutil
import signal
import subprocess
import time
from pathlib import Path

log = logging.getLogger("sil.px4")

AIRFRAMES = {
    "px4_sih": {"PX4_SYS_AUTOSTART": "10040", "PX4_SIMULATOR": "sihsim"},
    "px4_gz": {"PX4_SYS_AUTOSTART": "4001", "PX4_SIM_MODEL": "gz_x500"},
}


def px4_dir(cfg: dict) -> Path:
    d = os.environ.get("PX4_DIR") or cfg["sim"].get("px4_dir") or "~/PX4-Autopilot"
    return Path(d).expanduser()


class Px4Process:
    def __init__(self, cfg: dict, backend: str, log_dir: Path | None):
        self.backend = backend
        self.dir = px4_dir(cfg)
        self.bin = self.dir / "build" / "px4_sitl_default" / "bin"
        self.rootfs = self.dir / "build" / "px4_sitl_default" / "rootfs"
        self.log_dir = log_dir
        self.headless = bool(cfg["sim"].get("gz_headless", True))
        self.proc: subprocess.Popen | None = None
        self.log_path: Path | None = None
        self._log_f = None
        self.t_start = 0.0

    # ---------------------------------------------------------------------
    def check_installed(self) -> None:
        if os.name == "nt":
            raise RuntimeError("PX4 SITL runs on Linux. On Windows, run_sim.py hands the run to WSL "
                               "automatically - see README 'Real PX4 on Windows'.")
        if not (self.bin / "px4").exists():
            raise RuntimeError(
                f"PX4 SITL is not built at {self.dir}.\n"
                "  One-time setup:  ./scripts/setup_ubuntu.sh   (Windows: scripts\\setup_windows.ps1)\n"
                "  Different location:  export PX4_DIR=/path/to/PX4-Autopilot")

    def _client(self, *args: str) -> str:
        r = subprocess.run([str(self.bin / f"px4-{args[0]}"), *args[1:]], cwd=self.dir,
                           capture_output=True, text=True, timeout=10)
        return r.stdout + r.stderr

    def _kill_stale(self) -> None:
        """Stop any PX4 SITL left over from an earlier run (it would hold the MAVLink ports)."""
        exe = str(self.bin / "px4")
        r = subprocess.run(["pgrep", "-f", exe], capture_output=True, text=True)
        pids = [int(p) for p in r.stdout.split() if int(p) != os.getpid()]
        for p in pids:
            try:
                os.kill(p, signal.SIGTERM)
            except ProcessLookupError:
                pass
        if pids:
            log.warning("stopped %d PX4 instance(s) left from an earlier run", len(pids))
            time.sleep(2.0)
        if self.backend == "px4_gz":
            subprocess.run(["pkill", "-f", "gz sim"], capture_output=True)

    # ---------------------------------------------------------------------
    def start(self, timeout_s: float = 90.0) -> None:
        self.check_installed()
        self._kill_stale()
        for f in self.rootfs.glob("parameters*.bson"):
            f.unlink()
        env = dict(os.environ, **AIRFRAMES[self.backend])
        if self.backend == "px4_gz" and self.headless:
            env["HEADLESS"] = "1"
        out = self.log_dir or Path(os.environ.get("TMPDIR", "/tmp"))
        self.log_path = out / "px4.log"
        self._log_f = open(self.log_path, "w")
        self.t_start = time.time()
        log.info("starting PX4 SITL (%s) from %s", self.backend, self.dir)
        self.proc = subprocess.Popen([str(self.bin / "px4"), "-d"], cwd=self.dir, env=env,
                                     stdout=self._log_f, stderr=subprocess.STDOUT,
                                     stdin=subprocess.DEVNULL, start_new_session=True)
        t0 = time.monotonic()
        while "Startup script returned" not in self.log_path.read_text(errors="ignore"):
            if self.proc.poll() is not None:
                raise RuntimeError(f"PX4 exited during startup - see {self.log_path}")
            if time.monotonic() - t0 > timeout_s:
                raise TimeoutError(f"PX4 did not finish starting in {timeout_s:.0f} s - see {self.log_path}")
            time.sleep(0.5)
        time.sleep(2.0)
        if self.backend == "px4_sih":
            # PX4's simulated GPS receiver off: the SIL's GPS model feeds PX4 instead (components/gnss)
            self._client("sensor_gps_sim", "stop")
        # Mode changes are reported in HEARTBEAT (1 Hz default) - 20 Hz on the Pi's link
        # so the override-response time is measured to 50 ms.
        self._client("mavlink", "stream", "-u", "14580", "-s", "HEARTBEAT", "-r", "20")
        log.info("PX4 SITL up (%.0f s)", time.monotonic() - t0)

    def stop(self) -> None:
        if self.proc is None:
            return
        try:
            os.killpg(self.proc.pid, signal.SIGTERM)
            self.proc.wait(timeout=10)
        except (ProcessLookupError, subprocess.TimeoutExpired):
            try:
                os.killpg(self.proc.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
        if self.backend == "px4_gz":
            subprocess.run(["pkill", "-f", "gz sim"], capture_output=True)
        if self._log_f:
            self._log_f.close()
        self.proc = None
        self._copy_flight_log()

    def _copy_flight_log(self) -> None:
        if not self.log_dir:
            return
        logs = [p for p in (self.rootfs / "log").glob("*/*.ulg") if p.stat().st_mtime >= self.t_start - 5]
        if logs:
            newest = max(logs, key=lambda p: p.stat().st_mtime)
            shutil.copy2(newest, self.log_dir / "px4_flight_log.ulg")
