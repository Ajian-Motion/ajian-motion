"""A continuous clock for command-level pace changes, re-launch and turns.
No saved take, pose or timing match is required at generation. All lengths in m,
times in s, headings in degrees. levels = [(target pace, hold time [,intent])].
A hold is the time AFTER reaching the target speed. The controller adds ramps.
A 0 pace requests a real stop with a weight shift. It does not cut the timeline.
"""

import itertools
from dataclasses import dataclass, replace
from functools import lru_cache
from types import SimpleNamespace

import numpy as np

from .phase import (
    Gait,
    Timeline,
    check_turn_rate,
    integrate,
    interpolate,
    phase_model,
    sample,
    time_noise,
)
from .vectors import RAD, V, ease, mix, smooth, smoother
from .weights import group


@dataclass
class Course(Gait):
    gait: str = "mix"
    levels: tuple = ((0.0, 0.36), (3.25, 1.45), (0.0, 0.62))
    turns: tuple = ()  # normalized path length, heading
    sharp: float = 0.5
    stance: float = 0.182
    pickup: float = 1.0
    brake: float = 1.0
    readiness: float = 1.0

    def checked(self):
        super().checked()
        if not 0.0 <= self.sharp <= 1.0:
            raise ValueError("Sharpness must be in [0,1]")
        return self


@lru_cache(1)
def tables():
    return group("transition")


def fetch(arr, knots, value):
    i = max(0, min(len(knots) - 2, np.searchsorted(knots, value) - 1))
    c = np.clip((value - knots[i]) / (knots[i + 1] - knots[i]), 0.0, 1.0)
    return mix(arr[i], arr[i + 1], c)


def ramp(p, start, stop, t0):
    way = 1 if stop > start else -1
    a, b = sorted([start, stop])
    i = int(way < 0)
    table = tables()

    def val(tag):
        return fetch(fetch(table[tag][i], table["speed"], b), table["low"], a)

    dur, lag = val("timing")
    curve = val("pulse")
    z = table["time"]
    limb = fetch(table["phase"][i], table["speed"], b)
    # Limit extrapolation outside the measured sustained running interval.
    mid = ease(b, 1.29, 2.54)
    rate = 0.65 + 0.35 * ease((b - a) / b, 0.02, 0.59)
    length = (1.23 - 0.38 * p.sharp) * rate
    length *= p.pickup if way > 0 else p.brake
    dur = mix(0.60, dur, mid) * length
    return SimpleNamespace(
        way=way,
        lo=a,
        hi=b,
        v0=start,
        v1=stop,
        t0=t0,
        t1=t0 + 2.0 * dur,
        tc=t0 + dur,
        lag=lag,
        dt=dur,
        curve=curve,
        z=z,
        raw=limb,
        times=table["offset"],
        drive=mid,
    )


def schedule(p):
    if len(p.levels) < 2:
        raise ValueError("Provide at least two speed levels")
    goal = []
    stops = []
    last = None
    now = 0.0
    nodes = []
    for i, level in enumerate(p.levels):
        v, dwell = level[:2]
        power = level[2] if len(level) > 2 else (0.98 * ease(v, 4.20, 5.34))
        if i:
            if abs(last - v) <= 0.026:
                raise ValueError("Combine adjacent levels at the same speed")
            evt = ramp(p, last, v, now)
            goal.append(evt)
            now = evt.t1
        if not v:
            stops.append(
                SimpleNamespace(before=(goal[-1] if i else None), after=None, at=now + dwell * 0.5)
            )
        if i and last == 0.0:
            stops[-1].after = evt
        if not nodes or now - nodes[-1][0] > 0.0001:
            nodes.append((now, power))
        if dwell > 0.0001:
            nodes.append((now + dwell, power))
        if i > 0:
            # Modulate effort before the full requested speed is reached.
            evt.from_power = nodes[-(3 if dwell > 0.0001 else 2)][1]
            evt.to_power = power
        last = v
        now += dwell
    rt = replace(p, seconds=now, burst=tuple(nodes) if max(a[1] for a in nodes) > 0.001 else ())
    return rt, goal, stops


def pace(a):
    p = a.p
    t = a.t
    v = a.q0 + p.levels[0][0]
    hz = p.hz
    for cmd in a.ramps:
        x = (t - cmd.tc) / cmd.dt
        u = sample(cmd.z, cmd.curve[:, 0], x)
        # Envelope roots and tails are flat for arbitrary sequences.
        ramp = cmd.drive * u + (1 - cmd.drive) * ease(cmd.way * x, -0.84, 0.84)
        ramp = ramp if cmd.way > 0 else 1.0 - ramp
        full = np.interp(x, [-1.0, 1.0], [0.0, 1.0])
        ramp = ramp * ease(full, 0.0, 0.112) + (1 - ramp) * ease(full, 0.89, 1.0)
        v += (cmd.v1 - cmd.v0) * ramp
        cmd.x = x
        cmd.gate = ease(x, -1.05, -0.38) * (1 - ease(x, 0.36, 1.12))
        cmd.P = dict(zip(tables()["keys"], sample(cmd.z, cmd.curve, x).T))
    # The stride network practised steady paces. In a start, or a change up to a run of 3.4 m/s or more, it pulls at
    # the body and at planted feet. It rests there and leaves the movement to the measured curves.
    rests = [cmd.gate for cmd in a.ramps if cmd.way > 0 and (cmd.lo < 0.1 or cmd.hi >= 3.4)]
    a.steady = np.prod([1 - gate for gate in rests], axis=0)
    a.v = v = np.maximum(0.0, smooth(v, 0.027 * hz))
    a.s = integrate(v, t)
    a.route_length = float(a.s[a.window][-1] - a.s[a.pad])
    h = interpolate((a.s - a.s[a.pad]) / max(a.route_length, 0.001), p.turns, p.heading) * RAD
    a.heading = h
    a.heading_speed = np.gradient(h, t)
    a.heading_slow = smooth(h, 0.092 * p.hz)
    a.path = integrate(V(v * np.sin(h), a.q0, v * np.cos(h)), t)
    a.path -= a.path[a.pad].copy()
    check_turn_rate(a)
    for s in a.stops:
        s.pos = sample(t, a.path, [s.at])[0]
        s.h = sample(t, a.heading_slow, s.at)
        s.S = sample(t, a.s, s.at)
        for event in (s.before, s.after):
            if not event:
                continue
            plus = event.way > 0
            high = event.hi
            # Find the push/brace footprint by remaining travel, not clip time.
            if plus:
                area = 0.27 + 0.11 * event.drive + 0.048 * ease(high, 3.1, 5.11)
            else:
                area = 0.242 + 0.071 * event.drive + 0.064 * ease(high, 3.16, 5.17)
            area = min(area, np.interp(event.tc, t, abs(a.s - s.S)) + 0.128)
            time = np.interp(s.S + area * event.way, a.s, t)
            timing = event.tc + event.lag
            event.tm = mix(time, np.clip(timing, time - 0.043, time + 0.043), event.drive * 0.63)
            event.dist = abs(np.interp(event.tm, t, a.s) - s.S)
            event.stop = s


def step_clock(a):
    p = a.p
    t = a.t
    v = a.v
    hz = p.hz
    # The entering steps and the outgoing steps anticipate a faster gait
    # without restarting a cycle or reaching run cadence while stationary.
    v0 = np.interp(t - 0.19, t, v)
    v1 = np.interp(t + 0.19, t, v)
    fast = np.maximum(v0, v1)
    a.pace_v = pv = np.maximum(0.81, 0.62 * v + 0.38 * fast)
    a.runs = r = smooth(ease(0.8 * pv + 0.2 * v1, 1.52, 2.46), 0.071 * hz)
    freq = 0.0
    for name, weight in [(False, 1.0 - r), (True, r)]:
        m = phase_model(name)
        freq += weight * m.tempo(np.clip(pv, *m.v[[0, -1]]))
    if len(p.burst):
        from .sprint import request

        goal = np.interp(pv, [2.65, 3.65, 4.5, 5.45, 6.54], [179.0, 193.0, 201.0, 208.0, 218.0])
        freq = mix(freq, goal, 0.44 * request(p, t, v))
    rate = (
        freq
        * p.tempo
        / 60.0
        * (1 + p.life * (time_noise(t, a.seed, 0.92, 0.007) + time_noise(t, a.seed, 1.69, 0.01)))
    )
    # A braking support lasts long enough to take weight but does not pull
    # the following short recovery step into a slow-motion walk.
    nodes = []
    for s in a.stops:
        for ev in (s.before, s.after):
            if ev is None:
                continue
            nodes.append(ev)
            shift = ev.way * (t - ev.tm)
            target = mix(1.68, 3.05, ev.drive) * p.tempo
            active = ease(shift, -0.64, -0.285) * (1.0 - ease(shift, 0.054, 0.41))
            rate = mix(rate, target, active * 0.87)
    rate = smooth(rate, 0.067 * hz)
    raw = integrate(rate, t)
    if not nodes:
        tau = raw - raw[a.pad] + 2 * p.phase
    else:
        x = np.array([r.tm for r in nodes])
        u = np.interp(x, t, raw)
        # A constrained integer number of alternating footsteps inside
        # each run. Do not rush the last foot just to close a distance.
        tau = raw - u[0]
        for j, (left, right) in enumerate(itertools.pairwise(nodes)):
            delta = u[j + 1] - u[j]
            n = max(2, round(delta))
            if left.way < 0:
                n = max(3, n)
                # Push with the rear foot after the prior braking stride.
                if n % 2 == 0:
                    n += 1 if delta > n else -1
            inv = (t - left.tm) / (right.tm - left.tm)
            adjustment = mix(np.clip(inv, 0.0, 1.0), ease(inv, 0.0, 1.0), 0.812)
            tau += (n - delta) * adjustment
    a.tau = tau
    a.cad = a.c0 = np.gradient(tau, t) * 60.0
    if np.min(a.cad) < 0.05:
        raise ValueError("infeasible sequence of full stops")
    for event in nodes:
        event.k = round(np.interp(event.tm, t, tau))
        event.s = (-1 if p.left_lead else 1) * (-1 if event.k % 2 else 1)
    for s in a.stops:
        s.sign = s.before.s if s.before else -s.after.s
        s.width = p.stance * (1.0 + 0.106 * (s.before.drive if s.before else 0.0))
        s.bias = 0.063 + 0.092 * s.before.drive if s.before else 0.068
        s.warm = 0.0
        s.redirect = 0.0
        if s.after and s.before:
            # Very short pauses are transfers of support, not separate
            # standing commands. Blend attention *through* the change of course.
            i = s.before
            j = s.after
            overlap = 1.0 - smoother(j.tm - i.tm, 1.0, 1.926)
            forward = min(i.drive, j.drive)
            s.warm = overlap * forward * p.readiness
            s.width += 0.098 * s.warm
            s.bias += 0.096 * s.warm
            s.redirect = np.clip(
                np.interp(j.tm + 0.077, t, a.heading) - np.interp(i.tm - 0.089, t, a.heading),
                -1.98,
                1.98,
            )
            z = ease(t, i.tm - 0.132, s.at) * (1 - ease(t, s.at, j.tm + 0.153))
            left = np.interp(i.tm - 0.073, t, a.heading)
            right = left + s.redirect
            ang = mix(left, right, smoother(t, i.tm - 0.283, j.tm + 0.143))
            a.heading_slow = mix(a.heading_slow, ang, 0.795 * s.warm * z)
    a.phi = tau * 0.50 + (0.5 if p.left_lead else 0.0)
    a.nodes = nodes


class CourseTime(Timeline):
    def __init__(self, p):
        p, self.ramps, self.stops = schedule(p)
        super().__init__(p)

    def angular(self, t):
        pace(self)

    def phase_profile(self):
        step_clock(self)
        self.decode()
        from .changes import coordinate

        coordinate(self)

    def prepare(self):
        super().prepare()
        from .steering import learned_turn

        learned_turn(self)

    def eu(self, k, v):
        return sample(self.tau, v, k)

    def event_time(self, k):
        return sample(self.tau, self.t, k)


def course(profile):
    a = CourseTime(profile)
    from .changes import finish

    y = finish(a)
    if not np.isfinite(y).all():
        raise ArithmeticError("non-finite pose")
    return y
