"""Whole-body response on the neutral rig, solved from the coupled movement signals."""

import numpy as np

from .feet import legs
from .phase import Timeline, limit, time_noise
from .vectors import (
    PI,
    RAD,
    L,
    T,
    V,
    align,
    degrees,
    ease,
    expv,
    from_world,
    length,
    mix,
    mv,
    par,
    rotvec,
    ry,
    smooth,
    tr,
    unit,
    xyz,
)


def ray(pitch, lateral):
    z = np.sqrt(np.maximum(0.002, 1.0 - lateral * lateral))
    return V(lateral, -z * np.cos(pitch), z * np.sin(pitch))


def arm_axis(v, rest, pitch, s, swivel=0):
    r = xyz(-pitch, -s * swivel, 0)
    return align(mv(r, rest), v) @ r


def hand_basis(s, tilt, abduct, twist):
    j = 9 if s < 0 else 35
    palm = 0.48 * L[j + 4] + 0.32 * L[j + 7] + 0.20 * L[j + 1]
    neutral = degrees(5.0, -s * 16.0, -s * 31.0)
    rel = xyz(-tilt, 0, 0) @ neutral
    along = ray(tilt, abduct * s)
    return expv(along * (-s * twist[:, None])) @ align(mv(rel, palm), along) @ rel


def fingers(r, w, s, grip, twist=0.0):
    # Basis follows the palm. Use continuous metacarpal and phalangeal curls.
    across = unit(T[w + 1] - T[w + 10])
    forward = unit(T[w + 4] - T[w])
    normal = unit(np.cross(across, forward)) * (-s)
    for finger, j in enumerate([w + 1, w + 4, w + 7, w + 10]):
        axis = unit(np.cross(L[j + 1], normal))
        weight = [0.74, 0.87, 1.07, 1.23][finger]
        for i, amp in enumerate([0.29, 0.79, 0.58]):
            angle = grip * amp * weight + (0.012 if i == 0 else 0.036)
            q = expv(axis * angle[:, None])
            if i == 0:
                q = q @ expv(normal * ((1.5 - finger) * s * 0.051 * (1 - grip))[:, None])
            r[j + i] = r[par[j + i]] @ q
    for i in range(3):
        j = w + 13 + i
        bend = (0.28 if i == 0 else 0.34 if i == 1 else 0.25) * grip + 0.065
        r[j] = r[par[j]] @ xyz(-bend * 0.55, s * bend * 0.5, -s * bend * 0.38)


def torso(a, r):
    p = a.p
    f = a.y
    s = a.runs
    breath = (np.sin(2 * PI * (a.t / 3.76 + 0.15)) + 0.29 * np.sin(2 * PI * a.t / 1.93)) * p.life
    balance = time_noise(a.t, a.seed, 1.11, 0.96) * p.life
    fwd = f["pitch"] * 0.73 + RAD * (1.78 + 0.28 * breath) + a.extra_lean
    bend = f["side_bend"] * 0.84 + a.extra_side
    twist = f["chest_yaw"] + a.pose_lead
    roll = f["chest_roll"] * 1.04 + a.tilt_corr
    z0 = f["hip_roll"] + a.extra_roll
    y0 = f["hip_yaw"] + a.extra_yaw
    hip_forward = -0.042 + 0.146 * s + a.add_hip_pitch
    # Mean displacement from pelvis through spine, then the ribcage.
    mid = limit((fwd - 0.51 * hip_forward - 0.042) / 0.49, -0.48, 0.58)
    midroll = limit((-bend - 0.49 * z0) / 0.51, -0.28, 0.28)
    if hasattr(a, "applied_bank"):
        amt = ease(abs(a.applied_bank), 0.034, 0.258)
        midroll = mix(midroll, limit((-bend - 0.53 * z0) / 0.47, -0.49, 0.49, 0.029), amt)
    chest = fwd * 0.62 + RAD * (4.25 + 0.48 * breath) + 0.28 * a.extra_lean
    if hasattr(a, "power"):
        from .sprint import upper

        fwd, mid, chest = upper(a, r, fwd, mid, chest, roll)
    r[2] = ry(a.h + mix(y0, twist, 0.61)) @ xyz(mid, 0, midroll)
    r[3] = ry(a.h + twist * 0.91) @ xyz(chest, 0, roll * 0.76 - bend * 0.22)
    # The head responds to the route and the trunk at different frequencies.
    neckx = f["neckx"]
    nx = limit(-neckx * 2.51, -0.125, 0.125)
    turn = smooth(twist, 0.047 * p.hz) * 0.33 + (balance * 0.88) * RAD + a.gaze_lead
    gaze = balance * 1.8 * RAD + time_noise(a.t, a.seed, 0.74, 0.012) * p.life
    nod = fwd * 0.087 + np.gradient(a.vertical, a.dt) * 0.071 - 0.009 * breath + 0.008 * balance
    r[4] = ry(a.h + turn * 0.80 + gaze * 0.36) @ xyz(
        0.24 * chest + nod * 0.55 + RAD * 3.8, 0, nx * 0.8 - roll * 0.16
    )
    r[5] = ry(a.h + turn + gaze) @ xyz(
        RAD * (1.1 + s * 1.88) + nod + a.eyes, 0, nx * 0.26 + 0.012 * balance - bend * 0.12
    )
    if hasattr(a, "power"):
        from .vectors import blend

        power = a.power
        d = a.sprint
        # Preserve the direction of attention as the torso lowers.
        drive = limit(d["head_pitch"] * 0.237 + 0.034, -0.137, 0.303, 0.025)
        heading = a.h + a.gaze_lead + gaze * 0.66 + 0.277 * twist + 0.18 * d["head_yaw"]
        r[4] = blend(
            r[4],
            ry(heading * 0.80 + (a.h * 0.20)) @ xyz(0.62 * chest + nod * 0.62, 0, 0.51 * roll),
            power,
        )
        r[5] = blend(
            r[5],
            ry(heading) @ xyz(drive + 0.39 * nod + a.eyes, 0, 0.34 * roll + 0.22 * d["head_roll"]),
            power,
        )
    if hasattr(a, "rest_signal"):
        s0 = a.rest_signal
        ar = a.head_idle
        n = ry(a.h + 0.55 * s0["head_yaw"] + 0.51 * a.gaze_lead) @ xyz(
            s0["neck_pitch"] * 0.7, 0, s0["neck_roll"] * 0.83
        )
        hd = ry(a.h + 0.82 * s0["head_yaw"] + a.gaze_lead) @ xyz(
            s0["head_pitch"] * 0.77 + 0.019, 0, s0["head_roll"] * 0.8
        )
        r[4] = r[4] @ expv(rotvec(tr(r[4]) @ n) * ar[:, None])
        r[5] = r[5] @ expv(rotvec(tr(r[5]) @ hd) * ar[:, None])
    r[6] = ry(a.h + twist + 0.81 * RAD) @ xyz(chest, 0, roll)
    r[32] = ry(a.h + twist - 0.81 * RAD) @ xyz(chest, 0, roll)


def arms(a, r):
    run = a.runs
    life = a.p.life
    time = a.t
    field = np.max(run) > 0.0
    if field:
        from .arms import apply, blend, pump_response

        amount = np.clip(run * a.armlife * (1.0 - getattr(a, "armrest", 0.0)), 0.0, 1.0)
    for s, j in [(-1, 7), (1, 33)]:
        f = lambda key, side=s: a.get(side, key)
        drift = time_noise(time, a.seed, 0.89, 0.018) * life
        swing = (a.p.arm - 1) * a.walkweight
        angle = f("up_arm") + swing * (f("up_arm") + 0.073 + 0.426 * run)
        fore = f("fore") + swing * (f("fore") - 0.31 - 0.81 * run)
        body = a.upper_swing
        angle = angle - 0.013 + 0.32 * drift + body * 0.52
        fore = fore - 0.028 + drift + body
        side = limit(f("out_arm") - 0.033, -0.01, 0.53)
        side_low = limit(f("out_fore") - 0.016, -0.50, 0.39)
        if field:
            high, low0 = pump_response(a, s, angle, fore, side, side_low)
            if hasattr(a, "power"):
                rp = a.power
                high = mix(high, side, rp * 0.84)
                low0 = mix(low0, side_low, rp * 0.88)
            side, side_low = high, low0
        # Preserve a relaxed elbow and hand-thigh clearance around mid-stance.
        passing = np.exp(-(((angle * 0.54 + fore * 0.46) / 0.36) ** 2))
        reach = side * length(L[j + 1]) + side_low * length(L[j + 2])
        # Account for the ribcage and the hand sweeping beside a loaded hip.
        ahead = np.sin(angle) * length(L[j + 1]) + np.sin(fore) * length(L[j + 2])
        alongside = np.exp(-(((ahead - 0.008) / 0.105) ** 2))
        safe = (0.055 + 0.043 * alongside) * (1.0 - run) + (
            0.023 + 0.074 * (1.0 - ease(ahead, 0.004, 0.193))
        ) * run
        if field:
            inner = ease(ahead, 0.115, 0.316)
            safe = mix(safe, 0.096 - 0.172 * inner, run)
        need = 0.007 * np.logaddexp(0, (safe - reach) / 0.007)
        need = smooth(need, 0.036 * a.p.hz)
        side += need * 0.23 / length(L[j + 1])
        side_low += need * 0.77 / length(L[j + 2])
        # Blend into the rest configuration if a footfall sequence is stopping.
        g = a.armlife
        angle = mix(-0.104 + 0.24 * drift, angle, g)
        fore = mix(0.206 + drift * 0.55, fore, g)
        side = mix(0.184, side, g)
        side_low = mix(0.182, side_low, g)
        if hasattr(a, "rest_signal"):
            rest = a.rest_signal
            source = "l_" if s < 0 else "r_"
            weight = a.armrest
            angle = mix(angle, rest[source + "ua"] - 0.027, weight)
            fore = mix(fore, rest[source + "fore"] - 0.047, weight)
            side = mix(side, rest[source + "out"] + 0.006, weight)
            side_low = mix(side_low, rest[source + "spread"] + 0.037, weight)
            reserve = side * length(L[j + 1]) + side_low * length(L[j + 2])
            avoid = 0.007 * np.logaddexp(0, (0.093 - s * a.sway * 0.225 - reserve) / 0.007) * weight
            side += avoid * 0.334 / length(L[j + 1])
            side_low += avoid * 0.666 / length(L[j + 2])
        if hasattr(a, "power"):
            # A sudden change in the forearm plane is amplified at the fingertips.
            # Filter the four pump directions together before solving wrist roll.
            # The symmetric window has no time offset and does not touch a normal run.
            directions = np.stack([angle, fore, side, side_low], axis=1)
            filtered = smooth(directions, a.p.hz * 0.018)
            angle, fore, side, side_low = mix(directions, filtered, a.power[:, None]).T
        arm = ray(angle, side * s)
        low = ray(fore, side_low * s)
        ref = ry(a.h + a.arms_turn) if hasattr(a, "arms_turn") else a.R
        if hasattr(a, "arm_bank"):
            relative = tr(a.R) @ ref
            ref = a.R @ xyz(0, 0, -a.arm_bank) @ relative
        r[j] = ref @ arm_axis(arm, L[j + 1], angle, s, 0.19 + 0.061 * run)
        r[j + 1] = ref @ arm_axis(low, L[j + 2], fore, s, 0.263 + 0.091 * run)
        palm = a.shift(fore, -0.024 - 0.011 * run) - RAD * (5.8 + 0.9 * s) + drift * 0.4
        twist = (
            (0.13 + 0.066 * run) * np.sin(fore) - 0.106 * angle - 0.428 * run - 0.075 + drift * 1.10
        )
        r[j + 2] = ref @ hand_basis(s, palm, 0.67 * side_low + 0.034 * passing, twist)
        curl = (
            0.342 + 0.482 * run + 0.028 * s * np.sin(0.5 + 1.45 * time) * life + 0.037 * np.sin(angle)
        )
        if field:
            digits = apply(a, r, j, s, arm, low, ref, angle, fore, amount)
        fingers(r, j + 2, s, curl)
        if field:
            w = j + 2
            ori = np.stack([tr(r[par[bone]]) @ r[bone] for bone in range(w + 1, w + 16)], 1)
            local = blend(ori, digits, amount[:, None])
            for ix, b in enumerate(range(w + 1, w + 16)):
                r[b] = r[par[b]] @ local[:, ix]


def render(a):
    r = legs(a)
    torso(a, r)
    arms(a, r)
    if hasattr(a, "power"):
        from .balance import flight_height

        a.root[:, 1] += flight_height(a.root, r, a.power, a.p.hz)
    a.world = r
    x = from_world(a.root, r)
    return x[a.window].copy()


def solve(cfg):
    timeline = Timeline(cfg)
    a = render(timeline)
    return a
