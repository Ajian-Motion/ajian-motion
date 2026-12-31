"""Support timing at the ends of walking bouts."""

from functools import lru_cache

import numpy as np
from scipy.interpolate import CubicSpline, PchipInterpolator

from .weights import group


@lru_cache(None)
def event_table():
    return group("events")


class Event:
    def __init__(self, stop, v):
        d = event_table()
        z = d["halt" if stop else "init"]
        speed = d["speeds"]
        self.curve = CubicSpline(speed, z, axis=0)(np.clip(v, *speed[[0, -1]]))
        self.grid = d["grid"]
        self.names = d["names"].tolist()

    def sample(self, s):
        y = PchipInterpolator(self.grid, self.curve, axis=0)(np.clip(s, self.grid[0], self.grid[-1]))
        return dict(zip(self.names, y.T))
