"""Offline locomotion for the public skeleton.

Use generate() for a continuous passage at one pace or route() for a
sequence of speeds with starts, stops, turns and recovery. Both use one
stride clock and return the same 51-joint local rotation format.
"""

from math import isfinite

import numpy as np

from .course import Course, course
from .phase import Gait
from .pose import solve

SPEEDS = {"walk": (0.85, 1.48, 1.18), "run": (1.92, 4.05, 3.42), "sprint": (4.1, 6.2, 5.48)}


def bounded(v, lo, hi, label):
    if type(v) not in (int, float) or not lo <= v <= hi or not isfinite(v):
        raise ValueError(f"{label} must be a number between {lo} and {hi}")
    return float(v)


def seed_value(v):
    if type(v) is not int or not 0 <= v < 2**32:
        raise ValueError("Seed must be an integer between 0 and 4294967295")
    return v


def clip(x, duration, controller, recipe):
    if x.shape != (round(duration * 60) + 1, 207) or not np.isfinite(x).all():
        raise ArithmeticError("Invalid locomotion output")
    return {
        "duration": duration,
        # Canonicalize signed zero across Python and the JSON viewer.
        "poses": (np.round(x, 6) + 0.0).tolist(),
        "controller": controller,
        "stride": {"version": 1, **recipe},
    }


def generate(kind, speed=None, seconds=None, *, turn=0, seed=244):
    """A parameterised walk, run or accelerating sprint. Positive angles turn right."""
    if kind not in SPEEDS:
        raise ValueError("Use walk, run or sprint")
    lo, hi, default = SPEEDS[kind]
    if seconds is None:
        seconds = 5.4 if kind == "sprint" else 4.0
    t = bounded(seconds, 1.5, 9, "Seconds")
    v = bounded(default if speed is None else speed, lo, hi, "Speed (m/s)")
    angle = bounded(turn, -180, 180, "Turn in degrees")
    profile = ()
    if kind == "sprint":
        # The requested pace is the cruising speed after the initial drive.
        ramp = min(1.15, t * 0.39)
        profile = ((0.0, min(v * 0.75, 3.58)), (ramp, v), (t, v))
    angles = ()
    if angle:
        # Spend some of the approach preparing and let the torso leave the curve.
        # A short clip needs to use more of the available time for a wide bend.
        lead = min(
            0.22, max(0.035, (1 - abs(np.deg2rad(angle)) * 1.61 * max(1 / 2.8, v / 8.75) / t) * 0.5)
        )
        angles = ((0.0, 0.0), (lead * t, 0.0), ((1.0 - lead) * t, angle), (t, angle))
    spec = Gait(seconds=t, speed=v, gait=kind, seed=seed_value(seed), speeds=profile, angles=angles)
    x = solve(spec)
    controller = "coordinated-run" if kind == "run" else kind
    return clip(
        x, t, controller, {"kind": kind, "speed": v, "seconds": t, "turn": angle, "seed": spec.seed}
    )


def pairs(src, label, lo, hi):
    if not isinstance(src, list) or not lo <= len(src) <= hi:
        raise ValueError(f"{label} expects {lo} to {hi} pairs")
    if any(not isinstance(pair, (tuple, list)) or len(pair) != 2 for pair in src):
        raise ValueError(f"{label} must be a list of pairs")
    return src


def route(recipe, *, seed=None):
    """Levels hold [m/s, seconds after reaching speed]. Turns use distance fractions."""
    if not isinstance(recipe, dict) or "levels" not in recipe:
        raise ValueError("A route must be a JSON object with levels")
    unknown = set(recipe) - {"levels", "turns", "seed", "lead", "sharpness"}
    if unknown:
        raise ValueError("Unknown route setting: " + ", ".join(sorted(unknown)))
    levels = []
    for v, dt in pairs(recipe["levels"], "levels", 2, 16):
        v = bounded(v, 0, 6.2, "Speed in m/s")
        if 0 < v < 0.8:
            raise ValueError("Choose 0 for a stop or a speed of at least 0.8 m/s")
        if levels and abs(v - levels[-1][0]) <= 0.026:
            raise ValueError("Combine adjacent levels at the same speed")
        levels.append((v, bounded(dt, 0, 24, "Hold in seconds")))
    turns = []
    for frac, angle in pairs(recipe.get("turns", []), "turns", 0, 24):
        a = bounded(frac, 0, 1, "Route fraction")
        h = bounded(angle, -720, 720, "Heading")
        if turns and turns[-1][0] >= a:
            raise ValueError("Turn fractions must increase strictly")
        turns.append((a, h))
    if len(turns) == 1:
        raise ValueError("Define at least two headings or omit turns")
    sharp = bounded(recipe.get("sharpness", 0.66), 0, 1, "Sharpness")
    lead = recipe.get("lead", "right")
    if lead not in ("left", "right"):
        raise ValueError("Use left or right for lead")
    value = seed_value(recipe.get("seed", 244) if seed is None else seed)
    spec = Course(
        levels=tuple(levels), turns=tuple(turns), left_lead=lead == "left", seed=value, sharp=sharp
    )
    from .course import schedule

    duration = schedule(spec)[0].seconds
    if not 1.5 <= duration <= 30:
        raise ValueError("Including ramps, the route must last 1.5 to 30 s")
    x = course(spec)
    return clip(x, (len(x) - 1) / 60, "route", {"kind": "route", "route": dict(recipe, seed=value)})
