"""Contact-aware lower-body solve, independent of any archived poses.
Positive foot pitch rolls off toes. Side s=-1 for anatomical left.
"""

import numpy as np

from .phase import limit
from .vectors import (
    EZ,
    ID,
    LEG,
    L,
    T,
    V,
    align,
    dot,
    ease,
    length,
    mix,
    mv,
    ry,
    smooth,
    smoother,
    unit,
    xyz,
)


def smoother_min(z, r, axis=0):
    return -r * np.logaddexp.reduce(-z / r, axis=axis)


def rocker(p, toe):
    """Foot-bone rotations to ankle height and rolling horizontal offset."""
    si, co = np.sin(p), np.cos(p)
    sb, cb = np.sin(toe), np.cos(toe)
    # Use the offsets of the portable skeleton for the heel and ball.
    # The moving contact point stays on the ground as the foot rolls.
    y0 = T[71, 1] - 0.001
    dz = L[72, 2]
    dy = -L[72, 1]
    toe_base = T[72, 1] - 0.002
    tip = toe_base - 0.003
    h = np.stack(
        [
            y0 * co - 0.028 * si,
            y0 * co + 0.04 * si,
            dy * co + dz * si + toe_base * cb + 0.012 * sb,
            dy * co + dz * si + tip * cb + 0.055 * sb,
        ],
        axis=0,
    )
    y = 0.001 - smoother_min(-h, 0.00145)
    heel = -0.028 * (1 - co) + y0 * si
    ball = dz * (1 - co) + dy * si + 0.055 * (1 - cb) + tip * sb
    return y, mix(heel, ball, ease(p, -0.09, 0.07))


def foot_plan(a, s):
    f = lambda tag: a.get(s, tag)
    r = a.runs
    u = a.phi + (0.5 if s < 0 else 0.0)
    # A unique support interval surrounds the current ankle's stationary patch.
    phase = (u + 0.23) % 1.0 - 0.23
    origin = a.phi - phase
    contact = 0.178 + 0.012 * r
    rawp = f("footp")
    # Floor pitch is almost flat in stance. Ease away the last small hook at the toe.
    p = rawp * (1 - 0.46 * (1 - ease(abs(rawp), 0.008, 0.069)))
    toe_free = ease(phase, 0.49 - 0.144 * r, 0.664 - 0.144 * r)
    toe_free = np.where(phase < 0.0, 1.0, toe_free)
    b = p - limit(p, -0.015, 1.32, 0.028) * (1 - toe_free) * ease(
        phase, 0.28 - 0.095 * r, 0.453 - 0.115 * r
    )
    if np.max(a.runs) > 0.0:
        from .running import release

        b = release(a, phase, p, b)
    # Continuous recovery at phase seam; the hinge never points through the floor.
    h, z = rocker(p, b)
    footyaw = f("footy")
    yaw = a.h + s * limit(0.77 * footyaw, -0.098, 0.245)
    fixed = a.at(yaw, origin + 0.21)
    locked = ease(phase, -0.096 + 0.06 * r, -0.001 + 0.105 * r) * (
        1 - ease(phase, 0.457 - 0.168 * r, 0.627 - 0.147 * r)
    )
    # A tighter curve can turn the toes before they leave the ground.
    # Keep the support bearing through toe-off and settle the next heel
    # a little earlier. Faster sprints already spend less time in contact.
    sweep = abs(a.at(a.h, origin + 0.53) - a.at(a.h, origin - 0.072))
    bend = ease(sweep, 0.008, 0.218) * (1.0 - ease(a.v, 3.15, 4.15))
    turn_lock = ease(phase, -0.114 + 0.039 * r, -0.046 + 0.086 * r) * (
        1.0 - ease(phase, 0.516 - 0.168 * r, 0.666 - 0.147 * r)
    )
    locked = mix(locked, turn_lock, bend)
    yaw = mix(yaw, fixed, locked)
    zpos = f("az") * LEG * a.ratio
    xpos = f("ax") * s * LEG
    # Desired ankle path before coupling the rolling contact and anchor.
    raw = a.root + mv(a.R, V(xpos, 0, zpos))
    curve = raw - mv(ry(yaw), V(0, 0, z))
    off = a.at(curve, origin + contact)
    # Approximate planted widths from measured legs, leaving a little space for the feet.
    diff = mv(ry(-a.at(a.h, origin + contact)), off - a.at(a.path, origin + contact))
    old = diff[:, 0] * s
    target = limit(old, 0.032, 0.075, 0.006) * a.p.stride_width
    offset = mv(ry(a.at(a.h, origin + contact)), V((target - old) * s, 0, 0))
    off += offset
    if hasattr(a, "outside"):
        from .banking import modify_support

        off += modify_support(a, origin, contact)
    # Follow the measured swing, then settle to a fixed whole-foot placement.
    snap = ease(phase, -0.087 + 0.065 * r, 0.011 + 0.091 * r) * (
        1 - ease(phase, 0.511 - 0.193 * r, 0.636 - 0.164 * r)
    )
    turn_load = ease(phase, -0.1075 + 0.065 * r, -0.022 + 0.091 * r) * (
        1.0 - ease(phase, 0.526 - 0.193 * r, 0.6465 - 0.164 * r)
    )
    snap = mix(snap, turn_load, bend)
    shift = mv(a.R, V(s * (0.051 - 0.009 * r) * (a.p.stride_width - 1), 0, 0))
    if hasattr(a, "outside"):
        # Let the free ankle come through near its own hip and shift the
        # pressure point only for the next load-bearing portion of the gait.
        midrap = ease(phase, 0.35, 0.57) * (1.0 - ease(phase, 0.59, 0.77))
        shift -= a.R[:, :, 0] * (a.outside * (0.89 - 0.47 * midrap))[:, None]
    corrected = (curve + shift) * (1 - snap[:, None]) + off * snap[:, None]
    goal = corrected + mv(ry(yaw), V(0, 0, z))
    # Vertical clearance above the actual contact piece, correcting for character proportions.
    # Do not jump between offsets from adjacent strides.
    phase2 = (u - 0.158) % 1.0
    left = a.phi - phase2
    yraw = (f("ay") + a.y["height"]) * LEG
    baseline = mix(a.at(yraw, left), a.at(yraw, left + 1.0), smoother(phase2))
    dy = yraw - baseline + T[71, 1] - h
    lift = 0.0026 * np.logaddexp(0, dy / 0.0026)
    release = ease(phase, 0.505 - 0.219 * r, 0.631 - 0.193 * r)
    strike = 1 - ease(phase, -0.071 + 0.067 * r, 0.012 + 0.107 * r)
    flight = release + strike
    lift *= flight
    goal[:, 1] = h + lift
    if hasattr(a, "applied_bank"):
        # When the heel folds up, keep the swing on the plane that contains
        # its own hip and supporting foot. A phase-only shift would pull
        # the lifted heel outside again before the knee came through.
        recovery = limit(lift / 0.46, 0.0, 1.0, 0.013)
        carry = ease(lift, 0.018, 0.115) * (0.105 + 0.464 * recovery)
        goal += a.R[:, :, 0] * (a.outside * (carry - 0.47 * midrap) * (1.0 - snap))[:, None]
    foot = smooth(goal, 0.012 * a.p.hz)
    return {
        "s": s,
        "ank": foot,
        "p": p,
        "toe": b,
        "yaw": yaw,
        "anchor": off,
        "phase": phase,
        "lock": snap,
        "release": release,
        "strike": strike,
        "lift": lift,
        "floor": h,
        "bend": f("knee"),
        "pole": s * limit(f("pole"), -0.245, 0.32),
        "theta": f("alpha"),
        "raw": raw,
    }


def straight_hip(a):
    # Pelvis pitch is separated from the upper trunk response.
    pre = -0.042 + 0.146 * a.runs + a.add_hip_pitch
    return ry(a.h + a.y["hip_yaw"] + a.extra_yaw) @ xyz(pre, 0, a.y["hip_roll"] + a.extra_roll)


def soft_envelope(x, sigma, soft):
    # Time-symmetric control for offline animation, without a hard clamp at peak reach.
    c = smooth(x, sigma * 1.5)
    exp = np.exp(np.clip((x - c) / soft, -48, 48))
    return np.log(np.maximum(smooth(exp, sigma), 1.0e-22)) * soft + c


def vertical(a, feet, hip):
    lo = []
    rest = []
    weight = []
    for j, f in zip((69, 83), feet):
        A, B = length(L[j + 1]), length(L[j + 2])
        diff = f["ank"] - a.root - mv(hip, L[j])
        horizontal = diff[:, 0] ** 2 + diff[:, 2] ** 2
        # Infer pelvis level from measured knee flexion during the loaded section of stance.
        l2 = A * A + B * B + 2 * A * B * np.cos(f["bend"])
        y = diff[:, 1] + np.sqrt(np.maximum(l2 - horizontal, 0.078))
        lift = f["lift"]
        w = (np.exp(-((lift / 0.025) ** 2))) * np.clip(f["lock"], 0.005, 1.0)
        rest.append(y - a.vertical)
        weight.append(w)
        extra = 0.00092 + 0.0018 * a.runs
        maxl = A + B - extra
        lo.append(diff[:, 1] + np.sqrt(np.maximum(maxl**2 - horizontal, 0.07)))
    s = (0.29 - 0.119 * float(a.runs.mean())) * a.p.hz
    mean_y = smooth(sum(r * w for r, w in zip(rest, weight)), s) / np.maximum(
        0.0001, smooth(sum(weight), s)
    )
    max_y = smoother_min(np.stack(lo), 0.0032)
    desired = mean_y + a.vertical + a.bias
    difference = desired - max_y
    reach = soft_envelope(difference, 0.052 * a.p.hz, 0.0045)
    do = 0.0031 * np.logaddexp(0, reach / 0.0031)
    extra = 0.0009 * np.logaddexp(0, (difference - do) / 0.0009)
    proposed = desired - do - extra
    a.root[:, 1] += proposed
    a.y_info = {"top": max_y, "mean": mean_y, "desired": desired, "delta": do + extra}


def bend_chain(hip, goal, hint, A, B):
    delta = goal - hip
    d = length(delta)
    s = np.clip(d, abs(A - B) + 0.00016, A + B - 0.00016)
    ori = unit(delta)
    pole = unit(hint - ori * dot(ori, hint)[:, None])
    b = (A * A - B * B + s * s) / (2 * s)
    h = np.sqrt(np.maximum(0.0, A * A - b * b))
    knee = hip + ori * b[:, None] + h[:, None] * pole
    foot = hip + ori * s[:, None]
    return knee, foot


def solve_legs(a, feet, r):
    for j, f in zip((69, 83), feet):
        f["s"]
        hip = a.root + mv(r[1], L[j])
        ank = f["ank"]
        A, B = length(L[j + 1]), length(L[j + 2])
        hint = mv(ry(a.h + f["pole"]), EZ)
        if "custom_pole" in f:
            hint = f["custom_pole"]
        knee, sole = bend_chain(hip, ank, hint, A, B)
        twist = ry(a.h + f["pole"] * 0.71)
        f["achieved"] = sole
        r[j] = align(mv(twist, L[j + 1]), knee - hip) @ twist
        r[j + 1] = align(mv(twist, L[j + 2]), sole - knee) @ twist
        r[j + 2] = ry(f["yaw"]) @ xyz(f["p"], 0, 0)
        r[j + 3] = ry(f["yaw"]) @ xyz(f["toe"], 0, 0)


def legs(a):
    feet = [foot_plan(a, s) for s in (-1, 1)]
    r = {0: np.broadcast_to(ID, (len(a.t), 3, 3)), 1: straight_hip(a)}
    vertical(a, feet, r[1])
    from .balance import joint_solve

    joint_solve(a, feet, r[1])
    solve_legs(a, feet, r)
    a.feet = feet
    return r
