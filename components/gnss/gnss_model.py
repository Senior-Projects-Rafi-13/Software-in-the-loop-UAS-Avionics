"""GPS (Holybro H-RTK F9P): the expected position plus a random error.

reading = true position + random error (sigma_h on North/East, sigma_v on Down)

gps.corr_time_s sets how the error changes from one reading to the next:
  0     a fresh, independent error for every reading (white noise)
  > 0   a slowly wandering error with that time constant (Gauss-Markov, smoothed over
        SMOOTH_S so the position does not jump between readings).
        Real GPS errors behave like this (they come from satellite geometry and the
        atmosphere, which change over minutes), and it matters on PX4 runs: PX4's
        estimator averages white noise away, but it cannot average out a slow error.
Either way the error's 1-sigma size is sigma_h / sigma_v. Set them in config -> gps.
"""
from __future__ import annotations

import math

import numpy as np


SMOOTH_S = 5.0          # wandering error: how smoothly it moves [s]


class GpsModel:
    def __init__(self, cfg: dict, rng: np.random.Generator):
        g = cfg["gps"]
        self.sigma = np.array([g["sigma_h_m"], g["sigma_h_m"], g["sigma_v_m"]], dtype=float)
        self.tau = float(g.get("corr_time_s", 0.0))
        self.rng = rng
        self.ok = True                      # False after a scenario GPS failure
        self._err = None
        self._drive = None
        self._t = None

    def error(self, t: float | None = None) -> np.ndarray:
        """The random error of the next reading [N, E, D] (t = time of the reading, seconds)."""
        if self.tau <= 0.0 or t is None:
            e = self.rng.normal(0.0, self.sigma)
        elif self._err is None:
            self._drive = self.rng.normal(0.0, self.sigma)
            e = self._drive.copy()
        else:
            dt = max(t - self._t, 0.0)
            a = math.exp(-dt / self.tau)
            self._drive = a * self._drive + math.sqrt(1.0 - a * a) * self.rng.normal(0.0, self.sigma)
            e = self._err + (self._drive - self._err) * min(dt / SMOOTH_S, 1.0)
        self._err, self._t = e, t
        return e

    def measure(self, true_pos_ned: np.ndarray, t: float | None = None) -> np.ndarray:
        return np.asarray(true_pos_ned, dtype=float) + self.error(t)
