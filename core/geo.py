"""Small geometry helpers: local NED <-> geodetic, quaternions."""
from __future__ import annotations

import math

import numpy as np

EARTH_R = 6378137.0


def ned_to_latlon(n: float, e: float, lat0: float, lon0: float) -> tuple[float, float]:
    """Flat-earth conversion (fine for a 30 m field)."""
    lat = lat0 + math.degrees(n / EARTH_R)
    lon = lon0 + math.degrees(e / (EARTH_R * math.cos(math.radians(lat0))))
    return lat, lon


def latlon_to_ned(lat: float, lon: float, lat0: float, lon0: float) -> tuple[float, float]:
    n = math.radians(lat - lat0) * EARTH_R
    e = math.radians(lon - lon0) * EARTH_R * math.cos(math.radians(lat0))
    return n, e


def quat_to_rot(w: float, x: float, y: float, z: float) -> np.ndarray:
    """Rotation matrix body -> NED from a Hamilton quaternion (PX4 / MAVSDK convention)."""
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ])


def euler_to_quat(roll: float, pitch: float, yaw: float) -> tuple[float, float, float, float]:
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy,
    )


def quat_to_euler_deg(q: tuple) -> tuple[float, float, float]:
    """(roll, pitch, yaw) in degrees from a body->NED quaternion (w, x, y, z)."""
    R = quat_to_rot(*q)
    roll = math.degrees(math.atan2(R[2, 1], R[2, 2]))
    pitch = math.degrees(-math.asin(max(-1.0, min(1.0, R[2, 0]))))
    yaw = math.degrees(math.atan2(R[1, 0], R[0, 0]))
    return roll, pitch, yaw


def wrap_pi(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi
