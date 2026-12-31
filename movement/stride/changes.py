"""Non-periodic conditioning of a single locomotion solve.
Use the same steady generators at either end of a speed ramp. Onset and
braking adjust foot support, torso and the arm envelope on separate clocks.
"""

import numpy as np

from .balance import joint_solve
from .course import tables
from .events import Event
from .feet import foot_plan, rocker, solve_legs, straight_hip, vertical
from .phase import limit, sample
from .pose import arms, torso
from .stand import apply_stand, stance_signal
from .vectors import (
    ID,
    RAD,
    V,
    blend,
    ease,
    from_world,
    mix,
    mv,
    ry,
    smooth,
    smoother,
    xyz,
)


def coordinate(a):
    hz = a.p.hz
    t = a.t
    u = a.tau
    a.ratio = limit(a.ratio, 0.765, 1.135, 0.02)
    amplitude = a.one.copy()
    armsgain = a.one.copy()
    rest = a.q0.copy()
    look = a.q0.copy()
    armrest = a.q0.copy()
    weights = a.q0.copy()
    stagger = a.q0.copy()
    # Stance and recovery clocks share a single world-space support point.
    for s in a.stops:
        incoming = s.before
        outgoing = s.after
        s.breakin = d = u - incoming.k if incoming else a.q0 + 50.0
        s.launch = g = u - outgoing.k if outgoing else a.q0 - 50.0
        idle = ease(d, -0.19, 1.41) * (1 - ease(g, -1.41, 0.38))
        landing = s.before.drive if s.before else 0.0
        leaving = s.after.drive if s.after else 0.0
        arm_idle = ease(d, -0.29 + 0.43 * landing, 1.71 + 0.53 * landing) * (
            1.0 - ease(g, -1.23 - 0.388 * leaving, 0.49 - 0.563 * leaving)
        )
        still = smoother(d, 0.57, 1.84) * (1 - smoother(g, -1.72, -0.51))
        gaze = smoother(d, 0.57, 1.82) * (1 - smoother(g, -2.11, -1.15))
        amplitude *= 1.0 - idle
        armsgain *= 1 - arm_idle
        rest += still
        armrest += smoother(d, 0.64 + 0.377 * landing, 1.87 + 0.38 * landing) * (
            1 - smoother(g, -1.32 - 0.26 * leaving, -0.47 - 0.28 * leaving)
        )
        look += gaze
        weights += -s.sign * 0.022 * ease(d, -1.0, 0.11) * (1 - ease(g, 0.21, 1.06))
        stagger += s.sign * s.bias * ease(d, -0.95, 0.16) * (1 - ease(g, 0.34, 1.08))
        s.idle = idle
        # Reactions reach their extrema around maximum foot separation.
        for rib in (incoming, outgoing):
            if rib is None:
                continue
            d0 = t - rib.tm
            rib.M = dict(zip(tables()["body"], sample(rib.times, rib.raw, d0).T))
            rib.D = u - rib.k
            rib.walk = Event(rib.way < 0, min(1.68, rib.hi)).sample(rib.D)
    a.walkweight = amplitude
    a.armlife = armsgain
    a.armrest = armrest
    y = a.y
    idle = 1 - amplitude
    a.y["hip_yaw"] = amplitude * y["hip_yaw"] + 0.36 * stagger * idle
    a.y["chest_yaw"] = amplitude * y["chest_yaw"] + 0.13 * stagger * idle
    a.y["hip_roll"] = amplitude * y["hip_roll"] + weights * 1.1 * idle
    a.y["chest_roll"] = amplitude * y["chest_roll"] - weights * 0.74 * idle
    a.y["side_bend"] = amplitude * y["side_bend"] - weights * 0.84 * idle
    a.y["neckx"] = amplitude * y["neckx"]
    a.y["pitch"] = mix(-0.018 + 0.01 * np.sin(1.545 * t), y["pitch"], amplitude)
    if a.stops:
        signal = stance_signal(t, a.p.seed, a.p.stance, stagger, weights, a.p.life * 0.87)
        a.sway = mix(a.sway, signal["weight"], idle)
        a.depth = mix(a.depth, signal["depth"] - 0.04, idle)
        apply_stand(a, signal, rest, look)
    a.vertical = a.vertical * amplitude
    a.bias = a.bias * amplitude
    a.rest = rest
    a.lean_w = a.q0.copy()
    a.lean_f = a.q0.copy()
    a.lean_rib = a.q0.copy()
    a.low_hip = a.q0.copy()
    a.forward_support = a.q0.copy()
    for r in a.ramps:
        # For walking, keep the established measured limits. Reduce carry
        # into slowdowns that do not change the walk/run mode.
        f = r.drive
        dv = r.hi - r.lo
        gain = ease(dv, 0.32, 1.89) * (0.79 + 0.29 * a.p.sharp)
        if hasattr(r, "tm"):
            d = r.D
            gate = ease(d, -1.96, -0.58) * (1 - ease(d, 0.6, 2.22))
            w = r.M
            active = gate * f * gain
            init = r.way > 0
            if init:
                shift = -r.s * 0.044 * np.exp(-(((d + 0.995) / 0.44) ** 2))
                shift += r.s * 0.018 * np.exp(-(((d - 0.22) / 0.54) ** 2))
                reaction = ease(d, -1.48, -0.46) * (1 - ease(d, 0.36, 1.45))
                base = 2.42 * RAD + 0.56 * r.walk["pitch"]
                target = limit(0.89 * w["pitch"] + 0.067, 0.028, 0.696, 0.013)
                rib = limit(0.71 * w["rib_pitch"] + 0.047, 0.118, 0.889)
                hp = 0.83 * w["hip_pitch"] + 0.021
                early = ease(d, -1.20, -0.45) * (1 - ease(d, -0.09, 0.49))
                a.bias = a.bias - 0.008 * early * f
                a.eyes = a.eyes + 0.021 * reaction
            else:
                shift = r.s * 0.031 * np.exp(-(((d - 0.39) / 0.54) ** 2))
                shift -= r.s * 0.018 * np.exp(-(((d - 1.32) / 0.53) ** 2))
                reaction = ease(d, -0.92, -0.23) * (1 - ease(d, 0.35, 1.52))
                base = -1.43 * RAD + 0.45 * r.walk["pitch"]
                target = limit(0.92 * w["pitch"] + 0.011, -0.226, 0.33)
                rib = limit(0.64 * w["rib_pitch"] + 0.024, -0.141, 0.495)
                hp = 0.84 * w["hip_pitch"]
                # Seat the hips as the front foot takes load. The following
                # step is a catch, not a restart of the walking cycle.
                pressure = ease(d, -1.52, -0.34) * (1.0 - ease(d, 0.28, 1.49))
                a.bias = a.bias - 0.014 * pressure * f
                a.eyes = a.eyes + 0.048 * pressure
            a.sway = a.sway + (shift * mix(0.91, 0.76, f))
            a.extra_lean = a.extra_lean + base * reaction * (1 - f)
            a.pose_lead = a.pose_lead + 0.31 * r.s * r.walk["chest"] * reaction * (1 - f)
            a.forward_support = a.forward_support + f * gate * limit(
                w["az0"] + 0.105 * f, -0.139, 0.23, 0.022
            )
            h = limit(0.878 - w["hipY"], 0.004, 0.168, 0.009)
            a.low_hip = a.low_hip + active * h
            a.upper_swing = a.upper_swing - 0.073 * reaction * f * r.way
            # Let the arm opposing the leading leg prepare first. Retain
            # phase timing on through-strides.
            for s in (-1, 1):
                i = "r_" if s > 0 else "l_"
                j = "r_" if s == r.s else "l_"
                onset = (
                    ease(d, -1.54, -0.83) * (1 - ease(d, 0.115, 1.038))
                    if init
                    else ease(d, -0.64, 0.04) * (1 - ease(d, 0.838, 1.82))
                )
                mixin = onset * f * (0.604 if init else 0.573) * gain
                for key in ["up_arm", "fore", "out_arm", "out_fore"]:
                    dest = w[j + key] if j + key in w else a.y[i + key] * 0.86
                    y[i + key] = mix(y[i + key], dest, mixin)
        else:
            # Continuous walk/run or burst crossover. Mean response lives on
            # the pace clock; no foot phase was supplied for this change.
            w = r.P
            gate = r.gate
            gate *= 1.0 - 0.36 * ease(r.lo, 1.93, 3.62)
            target = limit(0.854 * w["pitch"] + 0.038, -0.168, 0.605)
            hp = 0.82 * w["hip_pitch"]
            rib = limit(0.70 * w["rib_pitch"] + 0.037, -0.17, 0.82)
            active = gate * gain * f
            a.forward_support = (
                a.forward_support + active * limit(w["az0"] + 0.091, -0.115, 0.16, 0.018) * 0.64
            )
            a.low_hip = a.low_hip + active * 0.61 * limit(0.864 - w["hipY"], 0.0, 0.137)
        active = limit(active, 0.0, 1.0, 0.011) * ease(active, 0.0, 0.072)
        hip0 = -0.042 + 0.146 * a.runs + a.add_hip_pitch
        a.add_hip_pitch = a.add_hip_pitch + active * (hp - hip0)
        a.lean_f += active * target
        a.lean_rib += active * rib
        a.lean_w += active
    a.lean_f /= np.maximum(0.0001, a.lean_w)
    a.lean_rib /= np.maximum(0.0001, a.lean_w)
    a.lean_w = np.minimum(1.0, a.lean_w)
    for st in a.stops:
        if st.warm > 0.0001:
            carry(a, st)
    a.forward_support = smooth(a.forward_support, hz * 0.069)
    # Dissipate the short rebound at the last support. This only acts on
    # the pelvis excursions. It keeps elapsed time, the commanded travel
    # and actual support centres independent of the upper-body animation.
    braking = a.q0.copy()
    for stop in a.stops:
        if stop.before is None:
            continue
        age = t - stop.before.tm
        load = ease(age, -0.682, -0.211) * (1.0 - ease(age, 0.119, 0.531))
        braking = np.maximum(braking, load * stop.before.drive)
    if braking.any():
        a.depth = mix(a.depth, smooth(a.depth, 0.18 * hz), braking)
        a.sway = mix(a.sway, smooth(a.sway, 0.18 * hz), braking)
    a.root = a.path + mv(a.R, V(a.sway, 0, a.depth))


def carry(a, s):
    """Readiness over a short stop. Condition on the next action already
    present in the plan. This is an analytic controller over fitted events,
    not an additional exposure to the reference group."""
    i, j = s.before, s.after
    tm = a.t
    z = smoother(tm, i.tm - 0.025, j.tm + 0.012)
    gate = ease(tm, i.tm - 0.013, i.tm + 0.273) * (1.0 - ease(tm, j.tm - 0.25, j.tm + 0.032)) * s.warm
    s.engage = gate

    # Estimate a neutral ready pose between the catch and the load.
    def gap(key):
        prev = np.interp(i.tm + 0.216, tm, i.M[key])
        nxt = np.interp(j.tm - 0.227, tm, j.M[key])
        return mix(prev, nxt, 0.26 + 0.58 * z)

    a.lean_f = mix(a.lean_f, limit(gap("pitch") + 0.033, 0.092, 0.404), gate)
    a.lean_rib = mix(a.lean_rib, limit(gap("rib_pitch") * 0.625 + 0.022, 0.158, 0.588), gate)
    a.lean_w = mix(a.lean_w, 1.0, gate)
    a.add_hip_pitch = mix(a.add_hip_pitch, 0.042 + gap("hip_pitch") * 0.84, gate)
    a.low_hip = mix(a.low_hip, limit(0.920 - gap("hipY"), 0.067, 0.144), gate)
    a.bias -= 0.025 * gate
    swing = s.redirect
    look = ease(tm, i.tm - 0.133, s.at + 0.03) * (1 - ease(tm, s.at, j.tm + 0.155))
    a.gaze_lead += 0.335 * s.warm * swing * look
    a.pose_lead += 0.164 * s.warm * swing * look
    a.extra_yaw += 0.063 * s.warm * swing * look
    a.armrest *= 1.0 - gate * 0.943
    a.head_idle *= 1.0 - gate * 0.872
    a.armlife = mix(a.armlife, 0.943, gate)
    a.eyes += gate * 0.046
    a.sway += gate * i.s * 0.032 * (1.0 - z * 1.82)
    a.depth += gate * 0.033 * (z - 0.63)
    a.pose_lead += i.s * gate * 0.111 * (1.0 - 1.74 * z)
    a.extra_roll += i.s * gate * 0.048 * (z - 0.52)
    for side in (-1, 1):
        own = "r_" if side > 0 else "l_"
        q0 = "r_" if side == i.s else "l_"
        q1 = "r_" if side == j.s else "l_"
        for stage in ("up_arm", "fore", "out_arm"):
            before = np.interp(i.tm + 0.243, tm, i.M[q0 + stage])
            after = np.interp(j.tm - 0.34, tm, j.M[q1 + stage])
            u = smoother(tm, i.tm + 0.073, j.tm - 0.208)
            src = mix(before, after, u)
            if stage == "up_arm":
                src -= 0.067 + 0.103 * ease(tm, i.tm + 0.03, s.at + 0.13)
                src -= i.s * side * 0.255 * (1.0 - 1.81 * z)
                src += side * 0.123 * look * swing
            if stage == "fore":
                src = src * 0.872 + 0.115 + side * 0.105 * look * swing + 0.076 * np.sin(np.pi * z)
                src -= i.s * side * (0.291 - 0.619 * z)
            if stage == "out_arm":
                src = limit(src + 0.114 * abs(look * swing) + 0.094, 0.236, 0.521)
            peak = mix(a.y[own + stage], src, gate * 0.965)
            a.y[own + stage] = peak


def response(a, r):
    if np.max(a.lean_w) < 1.0e-4:
        return
    w = a.lean_w[:, None]
    # Solve for the lumbar contribution needed after pelvis lean is known.
    hip = -0.042 + 0.146 * a.runs + a.add_hip_pitch
    offset = limit((a.lean_f - 0.055 - 0.55 * hip) / 0.45, -0.43, 1.00, 0.023)
    twist = a.y["chest_yaw"] + a.pose_lead
    h = a.h
    left = a.y["hip_yaw"] + a.extra_yaw
    z = a.y["hip_roll"] + a.extra_roll
    lean = 0.84 * a.y["side_bend"] + a.extra_side
    roll = a.y["chest_roll"] + a.tilt_corr
    back = ry(h + mix(left, twist, 0.61)) @ xyz(
        offset, 0, limit((-lean - 0.49 * z) / 0.51, -0.48, 0.48)
    )
    r[2] = blend(r[2], back, w[:, 0] * 0.92)
    r[3] = blend(
        r[3], ry(h + 0.94 * twist) @ xyz(a.lean_rib, 0, 0.74 * roll - 0.18 * lean), w[:, 0] * 0.83
    )
    for j, s in [(6, -1), (32, 1)]:
        r[j] = blend(r[j], ry(h + twist - 0.015 * s) @ xyz(a.lean_rib, 0, roll), w[:, 0] * 0.83)
    # Keep attention on the continuation of the path and soften neck at lift.
    neck = ry(h + 0.89 * a.gaze_lead + twist * 0.25) @ xyz(0.45 * a.lean_rib + 0.018, 0, 0.34 * roll)
    r[4] = blend(r[4], neck, w[:, 0] * 0.75)


def blend_stance(a, f, event, spot, yaw0, mask, s):
    """Replace the stance shoe and its neighbouring free swing in one solve.
    k is a command-independent contact index on the global clock.
    """
    d = event.D
    first = s == event.s
    init = event.way > 0
    high = event.drive
    act = event.M
    walk = event.walk
    goal = spot + a.t[:, None] * 0.0
    lift = roll = toe = 0.0
    heading = a.q0 + yaw0
    grounded = a.one.copy()
    if init and first or (not init and not first):
        # The first free step and last short follow step have a single fixed
        # neighboring contact. An identical clock works with a mirrored lead.
        moment = event.k + (0.39 if init else -0.615)
        anchor = a.eu([moment], f["anchor"])[0]
        heading1 = a.eu([moment], f["yaw"])[0]
        if init:
            start = -1.035 + 0.081 * high
            end = -0.044 + 0.134 * high
            progress = mix(walk["progress"], smoother(d, start, end), high)
            progress = limit(progress, 0.0, 1.0, 0.005) * ease(progress, 0.0, 0.052)
            progress = mix(progress, 1.0, ease(d, -0.113, 0.1))
            x = progress
            mixw = mask * (1.0 - ease(d, 0.167, 0.452))
            travel = (anchor - spot) * x[:, None]
            swing = ease(d, -1.28, -0.66) * (1 - ease(d, -0.08, 0.177))
            roll = mix(walk["rtoe"], act["r_footp"], high) * swing
            toe = roll * (0.49 + 0.13 * high)
            loft = mix(walk["flight"], act["r_h"], high) * swing
            transit = 0.082
        else:
            start = -0.188 + 0.018 * high
            end = 0.968 - 0.016 * high
            progress = mix(walk["progress"], smoother(d, start, end), high)
            progress = progress * ease(progress, 0.0, 0.052)
            progress = mix(progress, 1.0, ease(progress, 0.82, 0.992))
            progress = mix(progress, 1.0, ease(d, 0.64, 1.04))
            x = 1.0 - progress
            mixw = mask * ease(d, -0.69, -0.39)
            travel = (anchor - spot) * x[:, None]
            swing = ease(d, -0.47, -0.027) * (1 - ease(d, 0.64, 1.14))
            roll = mix(walk["ltoe"], act["l_footp"] * 0.843, high) * swing
            toe = roll * (0.62 + 0.12 * high)
            loft = mix(walk["flight"], act["l_h"], high) * swing
            transit = 0.059
        flex = 4.0 * x * (1 - x)
        loft = limit(loft, 0.0, 0.13, 0.003) * ease(flex, 0.0, 0.124)
        lift = mix(loft, transit * flex, 0.43 * high)
        lift = np.maximum(0.022 * flex, lift)
        clearance = (0.016 + high * 0.008) * ease(flex, 0.011, 0.231)
        lift += 0.0032 * np.logaddexp(0.0, (clearance - lift) / 0.0032) * ease(flex, 0.0, 0.022)
        heading = mix(yaw0, heading1, x) + 0.034 * s * flex
        grounded = 1.0 - ease(flex, 0.012, 0.192)
        goal = goal + travel + mv(ry(heading), V(s * 0.025 * flex, 0, 0))
    elif init:
        # Rear support rotates over its ball. Wait until the loaded shoe
        # has rolled forward to hand it off to the first free running swing.
        mixw = mask * (1.0 - ease(d, -0.094 + 0.12 * (1 - high), 0.591 + 0.126 * (1 - high)))
        roll = mix(walk["ltoe"], act["l_footp"], high) * ease(d, -0.899, -0.11)
        toe = roll * (0.109 + 0.205 * ease(d, -0.25, 0.16))
        lift = np.maximum(0.0, mix(walk["lift_l"], act["l_h"], high)) * ease(d, -0.134, 0.242)
    else:
        # Front braking shoe. Move into a fixed support, then remain there
        # through the brief recovery. A backward pitch contacts at the heel.
        mixw = mask * ease(d, -0.615, -0.018)
        roll = mix(walk["rtoe"], act["r_footp"], high) * (1 - ease(d, 0.006, 0.246))
        toe = roll * 0.82
        lift = np.maximum(0.0, mix(walk["lift_r"], act["r_h"], high)) * (1 - ease(d, -0.42, -0.016))
    h, z = rocker(roll, toe)
    ank = goal + mv(ry(heading), V(0, 0, z))
    ank[:, 1] = lift + h
    f["ank"] = mix(f["ank"], ank, mixw[:, None])
    f["explicit"] = np.maximum(f.get("explicit", 0.0), mixw)
    f["p"] = mix(f["p"], roll, mixw)
    f["toe"] = mix(f["toe"], toe, mixw)
    f["yaw"] = mix(f["yaw"], heading, mixw)
    f["lift"] = mix(f["lift"], lift, mixw)
    f["lock"] = mix(f["lock"], grounded, mixw)
    f["pole"] = mix(f["pole"], 0.091 * s, mixw)
    return mixw


def shoe(a, s):
    f = foot_plan(a, s)
    f["explicit"] = a.q0.copy()
    # Adjust swing and contact together. A planted foot uses one constant
    # spatial correction evaluated at its own load centre.
    origin = a.phi - f["phase"]
    stamp = origin + 0.18
    shift = mv(a.R, V(0, 0, a.forward_support))
    fixed = a.at(shift, stamp)
    f["ank"] += mix(shift, fixed, f["lock"][:, None])
    f["anchor"] += fixed
    f["anchor"][:, 1] = 0.0
    for st in a.stops:
        d = st.breakin
        g = st.launch
        mark = st.pos + ry(st.h) @ np.array(
            [s * 0.5 * st.width, 0.0, -0.038 + s * st.sign * 0.5 * st.bias]
        )
        yaw0 = st.h + 0.111 * s - 0.038 * st.sign
        # The two operators overlap only while both are exactly the shared
        # footprint. Otherwise even a 15% residual of the old running cycle
        # creates a ghost step in the middle of a quick restart.
        body = 1.0 - ease(g, -1.49, -1.15)
        rear = ease(d, 1.04, 1.407)
        if st.before:
            e = st.before
            blend_stance(a, f, e, mark, yaw0, body, s)
        if st.after:
            e = st.after
            blend_stance(a, f, e, mark, yaw0, rear, s)
        # Before leaving, and once settled, use the same non-periodic
        # stance field that generated the quiet body.
        inside = ease(d, -0.96, 1.22) * (1 - ease(g, -1.18, 0.63))
        knee = a.rest_signal[("r" if s > 0 else "l") + "_knee"]
        if hasattr(st, "engage"):
            bias = 0.924 + 0.196 * s * st.sign * (1 - 2.0 * ease(d, 0.51, 2.52))
            knee = mix(knee, bias, st.engage)
        f["bend"] = mix(f["bend"], knee, inside)
        for e in (st.before, st.after):
            if e is None:
                continue
            i = "r" if e.s == s else "l"
            onset = e.way > 0
            v = e.D
            m = ease(v, -1.46 if onset else -1.63, -0.73 if onset else -0.68)
            m *= 1 - ease(v, 0.21 if onset else 0.63, 1.24 if onset else 1.63)
            y = mix(e.walk[i + "knee"], e.M[i + "_knee"], e.drive)
            w0 = 0.80 if e.drive > 0.5 else 0.93
            f["bend"] = mix(f["bend"], y, m * w0)
    f["ank"] = smooth(f["ank"], 0.014 * a.p.hz)
    f["p"] = smooth(f["p"], 0.011 * a.p.hz)
    f["toe"] = smooth(f["toe"], 0.012 * a.p.hz)
    f["bend"] = smooth(f["bend"], 0.014 * a.p.hz)
    return f


def finish(a):
    feet = [shoe(a, s) for s in (-1, 1)]
    r = {0: np.broadcast_to(ID, (len(a.t), 3, 3)), 1: straight_hip(a)}
    vertical(a, feet, r[1])
    # Bias the mean, keep the phase-dependent compression and flight.
    mean = smooth(a.y_info["desired"], a.p.hz * 0.108)
    aim = 0.885 - a.low_hip
    a.y_info["desired"] += a.lean_w * limit(aim - mean, -0.089, 0.082, 0.016) * 0.63
    joint_solve(a, feet, r[1])
    solve_legs(a, feet, r)
    a.feet = feet
    torso(a, r)
    response(a, r)
    arms(a, r)
    if hasattr(a, "power"):
        from .balance import flight_height

        a.root[:, 1] += flight_height(a.root, r, a.power, a.p.hz)
    a.world = r
    return from_world(a.root, r)[a.window].copy()
