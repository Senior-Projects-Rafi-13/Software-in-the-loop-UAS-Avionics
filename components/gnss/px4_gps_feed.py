"""GPS for the real PX4 runs: the SIL's GPS model is the Pixhawk's GPS receiver.

PX4 SIH normally makes its own GPS readings (fixed 0.2 m noise). The SIL stops
that simulated receiver and sends PX4 the readings from components/gnss/gnss_model.py
instead, as MAVLink HIL_GPS messages (PX4 param MAV_USEHILGPS = 1):

    reading = true position (from PX4's physics) + random error (gps.sigma_h_m / sigma_v_m)

So PX4's own estimator (EKF2), position controller and failsafes fly on the
scenario's GPS. A GPS failure stops the messages, exactly like a GPS cable or
receiver dropping out on the real Pixhawk 6C.

The same link reads PX4's simulation ground truth (HIL_STATE_QUATERNION), the
EKF origin (GPS_GLOBAL_ORIGIN) and the raw IMU (HIGHRES_IMU), so the SIL can
score the true flight path and show how far PX4's estimate is from it.
It uses PX4's ground-station MAVLink port (UDP 18570), not the Pi's port.
"""
from __future__ import annotations

import logging
import math
import os
import struct
import threading
import time

import numpy as np

from components.gnss.gnss_model import GpsModel
from core.geo import EARTH_R

log = logging.getLogger("sil.gps_feed")

SIM_SYSID = 250          # the SIL harness on the MAVLink network
GPS_COMPID = 220         # MAV_COMP_ID_GPS


class Px4GpsFeed:
    def __init__(self, cfg: dict, gps: GpsModel, url: str = "udpout:127.0.0.1:18570"):
        g = cfg["gps"]
        self.gps = gps
        self.url = url
        self.rate_hz = float(g.get("rate_hz", 10.0))
        self.rtk = g["sigma_h_m"] <= 0.1            # H-RTK F9P with corrections -> RTK fixed
        self.rec = None                              # core.recorder.Recorder (set by the runner)
        self.clock = None
        self.truth = None                            # last HIL_STATE_QUATERNION
        self.imu = None                              # last HIGHRES_IMU
        self.origin = None                           # (lat, lon, alt_m) of PX4's local frame
        self.sent = 0
        self._stop = False
        self._lock = threading.Lock()

    # ---- connection ---------------------------------------------------------
    def start(self, timeout_s: float = 60.0) -> None:
        os.environ["MAVLINK20"] = "1"                # PX4 only accepts HIL_GPS as MAVLink 2
        from pymavlink import mavutil
        self.mavutil = mavutil
        self.m = mavutil.mavlink_connection(self.url, source_system=SIM_SYSID, source_component=GPS_COMPID,
                                            dialect="common")
        threading.Thread(target=self._rx, daemon=True).start()
        mav = mavutil.mavlink
        t0 = time.monotonic()
        while self.truth is None:
            if time.monotonic() - t0 > timeout_s:
                raise TimeoutError("PX4 ground truth not received on UDP 18570 - is PX4 SITL running?")
            self._heartbeat()
            self._cmd(mav.MAV_CMD_SET_MESSAGE_INTERVAL, mav.MAVLINK_MSG_ID_HIL_STATE_QUATERNION, 20000)
            self._cmd(mav.MAV_CMD_SET_MESSAGE_INTERVAL, mav.MAVLINK_MSG_ID_HIGHRES_IMU, 1e5)
            self._cmd(mav.MAV_CMD_SET_MESSAGE_INTERVAL, mav.MAVLINK_MSG_ID_GPS_GLOBAL_ORIGIN, 1e6)
            self._param_int("MAV_USEHILGPS", 1)
            time.sleep(0.5)
        threading.Thread(target=self._tx, daemon=True).start()
        log.info("GPS feed to PX4 running (%s, %.0f Hz, sigma %.3f/%.3f m)", "RTK" if self.rtk else "3D fix",
                 self.rate_hz, *self.gps.sigma[[0, 2]])

    def stop(self) -> None:
        self._stop = True

    def _send(self, fn, *args, sysid=SIM_SYSID):
        with self._lock:
            self.m.mav.srcSystem = sysid
            try:
                fn(*args)
            finally:
                self.m.mav.srcSystem = SIM_SYSID

    def _heartbeat(self):
        self._send(self.m.mav.heartbeat_send, 0, self.mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0, 0)

    def _cmd(self, cmd, *p):
        p = list(p) + [0.0] * (7 - len(p))
        self._send(self.m.mav.command_long_send, 1, 1, cmd, 0, *p)

    def _param_int(self, name, value):
        f = struct.unpack("<f", struct.pack("<i", int(value)))[0]
        self._send(self.m.mav.param_set_send, 1, 1, name.encode(), f, self.mavutil.mavlink.MAV_PARAM_TYPE_INT32)

    def _rx(self):
        while not self._stop:
            msg = self.m.recv_match(blocking=True, timeout=0.1)
            if msg is None:
                continue
            t = msg.get_type()
            if t == "HIL_STATE_QUATERNION":
                self.truth = msg
            elif t == "HIGHRES_IMU":
                self.imu = msg
            elif t == "GPS_GLOBAL_ORIGIN":
                self.origin = (msg.latitude * 1e-7, msg.longitude * 1e-7, msg.altitude * 1e-3)

    # ---- the GPS receiver ---------------------------------------------------
    def _tx(self):
        period = 1.0 / self.rate_hz
        nxt = time.monotonic()
        last_hb = 0.0
        while not self._stop:
            nxt += period
            now = time.monotonic()
            if now - last_hb > 1.0:
                self._heartbeat()
                last_hb = now
                if self.origin is None or self.imu is None:
                    # PX4 sends the EKF origin once it is fusing GPS; ask until it arrives
                    mav = self.mavutil.mavlink
                    self._cmd(mav.MAV_CMD_REQUEST_MESSAGE, mav.MAVLINK_MSG_ID_GPS_GLOBAL_ORIGIN)
                    self._cmd(mav.MAV_CMD_SET_MESSAGE_INTERVAL, mav.MAVLINK_MSG_ID_HIGHRES_IMU, 1e5)
            tr = self.truth
            if tr is not None and self.gps.ok:
                self._send_fix(tr)
            time.sleep(max(0.0, nxt - time.monotonic()))

    def _send_fix(self, tr):
        lat0, lon0 = tr.lat * 1e-7, tr.lon * 1e-7
        err = self.gps.error(time.monotonic())               # random error N, E, D [m]
        lat = lat0 + math.degrees(err[0] / EARTH_R)
        lon = lon0 + math.degrees(err[1] / (EARTH_R * math.cos(math.radians(lat0))))
        alt_mm = tr.alt - err[2] * 1000.0
        vn, ve, vd = tr.vx, tr.vy, tr.vz                     # cm/s
        eph = max(1, int(round(self.gps.sigma[0] * 100)))
        epv = max(1, int(round(self.gps.sigma[2] * 100)))
        fix = 6 if self.rtk else 3
        self._send(self.m.mav.hil_gps_send, int(time.time() * 1e6), fix, int(round(lat * 1e7)),
                   int(round(lon * 1e7)), int(round(alt_mm)), eph, epv,
                   int(math.hypot(vn, ve)), vn, ve, vd, 65535, 24, sysid=1)
        self.sent += 1
        if self.rec is not None and self.origin is not None:
            n, e, d = self.truth_ned(tr)
            self.rec.rec("gps", n=round(n + err[0], 4), e=round(e + err[1], 4), d=round(d + err[2], 4),
                         err_n=round(float(err[0]), 4), err_e=round(float(err[1]), 4), err_d=round(float(err[2]), 4),
                         fix_type=fix)

    # ---- ground truth in PX4's local (EKF) frame ----------------------------
    def truth_ned(self, tr=None):
        tr = tr or self.truth
        lat0, lon0, alt0 = self.origin
        lat, lon = tr.lat * 1e-7, tr.lon * 1e-7
        n = math.radians(lat - lat0) * EARTH_R
        e = math.radians(lon - lon0) * EARTH_R * math.cos(math.radians(lat0))
        d = -(tr.alt * 1e-3 - alt0)
        return n, e, d

    def truth_state(self):
        """(pos NED, vel NED, q) in PX4's local frame, or None before the EKF origin is set."""
        tr = self.truth
        if tr is None or self.origin is None:
            return None
        pos = np.array(self.truth_ned(tr))
        vel = np.array([tr.vx, tr.vy, tr.vz]) / 100.0
        return pos, vel, tuple(tr.attitude_quaternion)
