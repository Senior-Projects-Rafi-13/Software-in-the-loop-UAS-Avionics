"""Search pattern for the area of interest (lawnmower sized from the camera footprint)."""
from __future__ import annotations

import math

import numpy as np

from components.camera.camera_model import CameraModel


def lawnmower(cfg: dict, cam: CameraModel, overlap: float = 0.3) -> list[np.ndarray]:
    """Waypoints (N, E) that sweep the AOI so every point of it passes through the camera footprint.

    Lanes run north-south (drone nose north, so the camera's wide axis spans
    east-west). Lane spacing = cross-track footprint shrunk by the overlap fraction.
    """
    aoi = cfg["site"]["area_of_interest"]
    cn, ce = aoi["center_ned"]
    grow = 2 * float(cfg["companion"].get("search_margin_m", 0.0))   # cover expected nav error
    sn, se = aoi["size_m"][0] + grow, aoi["size_m"][1] + grow
    alt = cfg["companion"]["flight_alt_m"]
    along, cross = cam.footprint(alt)
    usable = max(cross, 0.5) * (1.0 - overlap)
    n_lanes = max(1, math.ceil((se - usable) / usable) + 1) if se > usable else 1
    if n_lanes == 1:
        lanes_e = [ce]
    else:
        span = se - usable if se > usable else 0.0
        lanes_e = list(np.linspace(ce - span / 2, ce + span / 2, n_lanes))
    # extend each lane so the along-track footprint covers the AOI edges
    margin = along / 2
    n0, n1 = cn - sn / 2 + margin, cn + sn / 2 - margin
    if n1 < n0:
        n0 = n1 = cn
    wps = []
    for i, e in enumerate(lanes_e):
        a, b = (n0, n1) if i % 2 == 0 else (n1, n0)
        wps += [np.array([a, e]), np.array([b, e])]
    return wps
