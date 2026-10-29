"""Camera (Raspberry Pi Camera Module 3 Wide): field of view only.

The camera points straight down with the top of the image toward the nose.
Its ground footprint at altitude h is a rectangle
    along-track (nose direction) = 2 h tan(vfov / 2)
    cross-track                  = 2 h tan(hfov / 2)
rotated by the drone's heading. The target counts as "seen" whenever its
position is inside that rectangle - image resolution and detectability are
not modelled.
"""
from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np


@dataclass
class CameraReading:
    t: float
    in_fov: bool
    rel_ne: np.ndarray | None        # target position relative to the drone (N, E) when in view


class CameraModel:
    def __init__(self, cfg: dict):
        c = cfg["camera"]
        self.hfov = math.radians(c["hfov_deg"])
        self.vfov = math.radians(c["vfov_deg"])
        self.rate_hz = float(c["frame_rate_hz"])

    def footprint(self, alt_m: float) -> tuple[float, float]:
        """(along-track, cross-track) ground size [m] at altitude alt_m."""
        return 2 * alt_m * math.tan(self.vfov / 2), 2 * alt_m * math.tan(self.hfov / 2)

    def footprint_corners(self, n: float, e: float, alt_m: float, yaw_rad: float) -> list[tuple[float, float]]:
        along, cross = self.footprint(max(alt_m, 0.0))
        c, s = math.cos(yaw_rad), math.sin(yaw_rad)
        out = []
        for f, r in ((along / 2, -cross / 2), (along / 2, cross / 2), (-along / 2, cross / 2), (-along / 2, -cross / 2)):
            out.append((n + c * f - s * r, e + s * f + c * r))
        return out

    def look(self, t: float, drone_ned: np.ndarray, yaw_rad: float, target_ne: np.ndarray) -> CameraReading:
        alt = -float(drone_ned[2])
        rel = np.asarray(target_ne, dtype=float) - np.asarray(drone_ned[:2], dtype=float)
        if alt < 0.2:
            return CameraReading(t, False, None)
        c, s = math.cos(yaw_rad), math.sin(yaw_rad)
        fwd, right = c * rel[0] + s * rel[1], -s * rel[0] + c * rel[1]
        along, cross = self.footprint(alt)
        inside = abs(fwd) <= along / 2 and abs(right) <= cross / 2
        return CameraReading(t, inside, rel if inside else None)
