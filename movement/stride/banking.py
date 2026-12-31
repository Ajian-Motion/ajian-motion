"""Empirical banking on a curved path. All input headings are continuous."""

from functools import lru_cache

import numpy as np

from .phase import limit
from .vectors import V, ease, mix, mv, ry, smooth
from .weights import group


@lru_cache(1)
def params():
    return group("corner")


def describe(t, h, v):
    # Use both acceleration and signed curvature. Capped functions keep rare
    # combinations of sprint speed and a very sharp corner from extrapolating.
    theta = smooth(h, 0.076 / (t[1] - t[0]))
    history = theta - np.interp(t - 0.355, t, theta)
    preview = np.interp(t + 0.34, t, theta) - theta
    rate = np.gradient(theta, t)
    line = rate * v
    q = v - 2.43
    return np.stack(
        [
            line * 0.22,
            rate * 0.4,
            history,
            preview,
            np.tanh(line * 0.28),
            np.tanh(rate * 0.55),
            np.tanh(q * 0.85) * history,
            np.tanh(q * 0.85) * preview,
        ],
        axis=1,
    )


def response(a):
    h = a.h
    t = a.t
    weights = params()["coeff"]
    vec = describe(t, h, a.v)
    targets = vec @ weights
    offset, lean, roll, gaze = smooth(targets, 0.067 * a.p.hz).T
    speed = a.v
    load = a.runs * ease(speed, 1.35, 2.34)
    # Small finite tilt acts over the whole step, including the air phase.
    wanted = load * np.tanh(offset / 0.124) * 0.124
    a.outside = wanted
    rest = a.extra_side
    # Both offsets and lean were measured relative to angular trajectory,
    # not the arms. Blend away from the learned mean in unsupported regions.
    demand = 0.61 * np.tanh(lean / 0.223) * 0.223 + 0.39 * rest
    a.extra_side = mix(rest, demand, load)
    a.extra_roll = mix(a.extra_roll, -0.50 * a.extra_side, load)
    a.tilt_corr = mix(a.tilt_corr, 0.47 * 0.212 * np.tanh(roll / 0.212) - 0.57 * a.extra_side, load)
    sight = a.shift(h, 0.215) - h
    a.gaze_lead = mix(
        a.gaze_lead, np.tanh((0.25 * gaze + 0.46 * sight + 0.29 * a.gaze_lead) / 0.604) * 0.604, load
    )
    a.bank_signal = targets
    bank_balance(a)


def modify_support(a, origin, contact):
    h0 = a.at(a.h, origin + contact)
    x = a.at(a.outside, origin + contact)
    return mv(ry(h0), V(-x, 0, 0))


@lru_cache(1)
def bank_model():
    return group("bank")


def bank_balance(a):
    # A running turn is driven by the angular acceleration of the path,
    # as well as the head/shoulder anticipation already computed in steering.
    t = a.t
    v = a.v
    h = a.h
    hz = a.p.hz
    w = a.runs * ease(v, 1.45, 2.23) * getattr(a.p, "bank", 1.0)
    if max(w) < 0.01:
        return
    rate = np.gradient(smooth(h, 0.128 * hz), t)
    incoming = (h - a.shift(h, -0.19)) / 0.19
    outgoing = (a.shift(h, 0.19) - h) / 0.19
    # Smooth across stance and choose the next load direction a fraction
    # of a step ahead; a reversal never toggles the bank sign in one frame.
    steer = 0.82 * rate + 0.18 * (a.shift(rate, 0.12))
    theta = np.arctan2(v * steer, 9.81)
    theta = limit(theta, -0.509, 0.509, 0.062)
    vec = np.column_stack(
        [
            theta,
            theta * (np.clip(v, 0.75, 5.2) - 3.23) * 0.57,
            theta * (abs(steer) - 1.0),
            (outgoing - incoming) * 0.18,
        ]
    )
    pred = smooth(vec @ bank_model()["beta"], 0.068 * hz)
    lean, overall, leg, waist, roll, _neck, _eye = pred.T
    # The measured foot line includes both a planted and a flexed leg.
    # Transfer the implied load without prescribing a target shoe rotation.
    step = limit(np.sin(leg) * 0.635, -0.301, 0.301, 0.023)
    a.outside = mix(a.outside, step, 0.84 * w)
    a.extra_side = mix(a.extra_side, lean, 0.917 * w)
    a.extra_roll = mix(a.extra_roll, waist, 0.855 * w)
    a.tilt_corr = mix(a.tilt_corr, roll, 0.78 * w)
    a.applied_bank = w * overall
    a.arm_bank = 0.655 * w * lean
    a.eyes = a.eyes + 0.014 * abs(overall) * w
    # Retain the prior gaze control. Its speed-specific refit had worse
    # validation error than looking straight ahead in some curved tasks.
