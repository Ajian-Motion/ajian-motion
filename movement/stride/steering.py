"""Learned direction lead and swing clearance for the move family.
The path is geometry. Foot rotations are chosen per stance, not mirrored clip rotations."""

from functools import lru_cache

import numpy as np

from .vectors import ease, smooth
from .weights import group


@lru_cache(1)
def steering():
    return group("steer")


def learned_turn(a):
    h = a.h
    v = a.v
    r = a.runs
    g = steering()
    tx = np.stack([a.shift(h, k) - h for k in g["delays"]], 1)
    acc = np.gradient(h, a.t) * v
    result = (
        np.column_stack([tx, tx * np.clip((v[:, None] - 1.43) / 1.95, -0.5, 1.6), acc]) @ g["coeff"]
    )

    def soft(x, cap):
        return np.tanh(x / cap) * cap

    hip, chest, eye, lean = smooth(result, 0.061 * a.p.hz).T
    # Reduce extrapolation on sharp bends and during the two planted phases.
    load = ease(v, 0.10, 0.72)
    a.extra_yaw = load * soft(0.58 * hip, 0.128)
    a.pose_lead = load * soft(
        (0.83 - 0.26 * r) * chest + (0.17 + 0.26 * r) * (a.shift(h, 0.083) - h), 0.249
    )
    a.gaze_lead = soft(0.81 * eye + 0.19 * (a.shift(h, 0.237) - h), 0.627)
    bank = load * soft(0.79 * lean + 0.21 * acc * 0.062, 0.258)
    a.extra_side = bank
    a.extra_roll = -0.52 * bank
    a.tilt_corr = -0.85 * bank
    a.arms_turn = a.pose_lead * 0.67 + a.extra_yaw * 0.13
    a.extra_lean = np.tanh(a.propel * 0.43) * 0.023
    if np.max(r) > 0.001 and np.ptp(h) > 0.001:
        from .banking import response

        response(a)
    a.steer_angles = np.stack([a.extra_yaw, a.pose_lead, a.gaze_lead, bank], axis=1)
