"""The Pixhawk's state as the Raspberry Pi sees it, and the truth for scoring.

state()  PX4's own estimate, unchanged. The GPS model feeds PX4
         (components/gnss/px4_gps_feed.py) and the IMU is PX4's simulated Pixhawk
         IMU, so EKF2 makes the estimate exactly as it would on the Pixhawk 6C.
truth()  PX4's simulation ground truth, used only for scoring, the camera and the
         Wi-Fi range - never given to the Pi.

The ``imu`` data stream logs how far PX4's attitude estimate is from the truth,
plus the raw IMU (HIGHRES_IMU).
"""
from __future__ import annotations

import math

import numpy as np

from core.geo import quat_to_euler_deg
from core.interfaces import FlightBackend, VehicleState


class Px4Estimate(FlightBackend):
    def __init__(self, inner: FlightBackend, feed, log_hz: float = 10.0):
        self.inner = inner
        self.feed = feed                      # components.gnss.px4_gps_feed.Px4GpsFeed
        self.gps = feed.gps
        self.name = inner.name
        self.rec = None                       # optional core.recorder.Recorder
        self._period = 1.0 / log_hz
        self._last_log = -1e9

    def truth(self) -> VehicleState:
        s = self.inner.state()
        ts = self.feed.truth_state()
        if ts is not None:
            s.pos, s.vel, s.q = ts[0], ts[1], ts[2]
        return s

    def state(self) -> VehicleState:
        s = self.inner.state()
        if self.rec and s.armed and s.t - self._last_log >= self._period:
            self._last_log = s.t
            ts = self.feed.truth_state()
            if ts is not None:
                att_est = np.array(quat_to_euler_deg(s.q))
                ea = (att_est - np.array(quat_to_euler_deg(ts[2])) + 180.0) % 360.0 - 180.0
                row = dict(roll=round(float(att_est[0]), 2), pitch=round(float(att_est[1]), 2),
                           yaw=round(float(att_est[2]), 2), err_roll=round(float(ea[0]), 3),
                           err_pitch=round(float(ea[1]), 3), err_yaw=round(float(ea[2]), 3))
                imu = self.feed.imu
                if imu is not None:      # raw Pixhawk IMU, body frame
                    row.update(acc_x=round(imu.xacc, 3), acc_y=round(imu.yacc, 3), acc_z=round(imu.zacc, 3),
                               gyro_x=round(math.degrees(imu.xgyro), 2), gyro_y=round(math.degrees(imu.ygyro), 2),
                               gyro_z=round(math.degrees(imu.zgyro), 2))
                self.rec.rec("imu", **row)
        return s

    async def inject_gps_failure(self):
        self.gps.ok = False            # the GPS feed stops: PX4 loses its GPS receiver

    # ---- everything else goes straight to PX4 -----------------------------
    async def connect(self):
        await self.inner.connect()

    async def wait_ready(self, timeout_s: float = 120.0):
        await self.inner.wait_ready(timeout_s)

    async def apply_params(self, params):
        return await self.inner.apply_params(params)

    async def arm(self):
        await self.inner.arm()

    async def takeoff(self, alt_m):
        await self.inner.takeoff(alt_m)

    async def land(self):
        await self.inner.land()

    async def return_to_launch(self):
        await self.inner.return_to_launch()

    async def hold(self):
        await self.inner.hold()

    async def start_offboard(self, n, e, d, yaw_deg):
        await self.inner.start_offboard(n, e, d, yaw_deg)

    async def set_position_ned(self, n, e, d, yaw_deg):
        await self.inner.set_position_ned(n, e, d, yaw_deg)

    async def stop_offboard(self):
        await self.inner.stop_offboard()

    async def close(self):
        await self.inner.close()
