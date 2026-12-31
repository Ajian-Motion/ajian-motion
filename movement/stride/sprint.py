"""Fast, forward-driving stride. This family is distinct from a relaxed high
speed run. No example data are loaded. Evaluated on the shared stride clock."""

from functools import lru_cache

import numpy as np

from .phase import harmonics, interpolate, limit, time_noise
from .running import interp
from .vectors import LEG, ease, mix, smoother
from .weights import group


@lru_cache(1)
def field():
    return group("sprint")


def request(p, t, v):
    # Curves use seconds, as in absolute speed profiles.
    u = interpolate(t, p.burst, 1.0 if p.gait == "sprint" else 0.0)
    return np.clip(u, 0.0, 1.0) * smoother(v, 0.64, 2.85)


def template(v, drive, phi):
    d = field()
    b = interp(d["speed"], v)
    c = interp(d["drive"], drive)
    w = (b[:, :, None] * c[:, None, :]).reshape(len(v), -1)
    f = harmonics(phi, (d["data"].shape[2] - 1) // 2)
    ch = d["names"].tolist()
    q = (w @ d["data"].reshape(w.shape[1], -1)).reshape(len(v), f.shape[1], len(ch))
    y = np.einsum("nh,nhk->nk", f, q)
    return dict(zip(ch, y.T))


def stride(a):
    p = a.p
    v = a.pace_v
    rng = np.random.default_rng(99117 + p.seed)
    driven = a.runs * request(p, a.t, a.v)
    a.power = driven
    energy = 0.99 + 0.33 * smoother(v, 3.7, 5.72) + p.effort
    energy += time_noise(a.t, rng, 0.68, 0.122) * p.life
    sample = template(v, energy, a.phi)
    a.sprint = sample
    # Recover stride-level variations around the independently fitted centre.
    # Half-stride tempo, ground placement and the dynamic knee solve are shared.
    old = a.y
    a.strength = energy
    for key, weight in [
        ("hip_yaw", 0.79),
        ("hip_roll", 0.84),
        ("chest_yaw", 0.84),
        ("chest_roll", 0.94),
        ("side_bend", 0.89),
        ("neckx", 0.77),
    ]:
        old[key] = mix(old[key], sample[key], driven * weight)
    for s in (-1, 1):
        l = "l_" if s < 0 else "r_"
        new = lambda name, prefix=l: sample[prefix + name]
        for k, weight in [
            ("knee", 0.807),
            ("footp", 0.63),
            ("pole", 0.47),
            ("az", 0.32),
            ("ay", 0.54),
            ("alpha", 0.6),
            ("hip_knee", 0.7),
        ]:
            y0 = new(k)
            if k == "pole":
                y0 = limit(y0, -0.166, 0.307, 0.041)
            if k == "ay":
                # The data use actor-specific floor/hip heights. Only transfer
                # changes in clearance during the airborne part of the step.
                centre = new("ay") - (sample["base"] - 0.81) / LEG * 0.15
                y0 = centre
            old[l + k] = mix(old[l + k], y0, driven * weight)
        ua = new("up_arm")
        fore = new("fore")
        # Keep backward extension driven by the shoulder and elbow. Never
        # invert the elbow when the forearm drops behind the waist.
        squeeze = limit(1.105 + 0.077 * (energy - 0.9), 0.89, 1.18)
        mean = -0.717
        push = mean + (ua - mean) * squeeze
        recover = 0.69 + (fore - 0.69) * squeeze
        push = limit(push, -2.04, 0.684, 0.065)
        recover = limit(recover, push + 0.43, 2.454, 0.057)
        weights = {
            "up_arm": (push, 0.955),
            "fore": (recover, 0.947),
            "out_arm": (new("out_arm") * 0.89 + 0.017, 0.73),
            "out_fore": (new("out_fore"), 0.81),
            "bend": (new("bend"), 0.822),
        }
        for k, (val, w) in weights.items():
            old[l + k] = mix(old[l + k], val, driven * w)
    if p.power_gain > 0:
        push_off(a)


def align_trunk(a):
    if not hasattr(a, "power"):
        return
    d = a.sprint
    r = a.power
    # Pitch is shared by pelvis and lumbar chain. The hands should not be
    # placed in front by artificially extending only the shoulders.
    peak = limit(d["hip_pitch"], 0.155, 0.57, 0.013)
    a.add_hip_pitch = a.add_hip_pitch + (peak - 0.104) * r
    a.bias = a.bias - 0.008 * r
    # The vertical mean is decided by the coupled knee/foot solve, this
    # term describes the varying height over a full running step.
    a.vertical = mix(a.vertical, d["height"] * LEG, 0.54 * r)


def upper(a, r, fwd, mid, chin, roll):
    y = a.sprint
    w = a.power
    # Match the forward centreline by distributing it over both spine links.
    hp = -0.042 + 0.146 * a.runs + a.add_hip_pitch
    mass = limit(y["pitch"] + 0.015, 0.276, 0.675, 0.031)
    lean = a.extra_lean
    target = (mass - 0.055 - 0.553 * hp) / 0.447
    mid = mix(mid, limit(target + lean * 1.32, 0.205, 1.08, 0.03), w)
    fwd = mix(fwd, mass + 0.65 * lean, w)
    chest = mix(
        chin, limit(0.877 * y["rib_pitch"] + 0.097 * y["pitch"] + 0.45 * lean, 0.265, 0.91, 0.025), w
    )
    return fwd, mid, chest


def hands(a, j, params):
    side = "r_" if j > 10 else "l_"
    y = a.sprint
    learned = np.column_stack(
        [y[side + k] for k in ("medial", "dorsal", "pronation", "wx", "wy", "wz", "curl")]
    )
    return mix(params, learned, (a.power * 0.916)[:, None])


@lru_cache(1)
def impulse():
    return group("push")


def readband(values, knots, d, velocity, curve):
    b = interp(knots, velocity)
    c = interp(d, np.full_like(velocity, curve))
    w = (b[:, :, None] * c[:, None, :]).reshape(len(b), -1)
    return (w @ values.reshape(w.shape[1], -1)).reshape(len(b), -1, 2)


def push_off(a):
    y = a.sprint
    f = a.y
    p = a.p
    drive = a.strength
    d = impulse()
    g = field()
    v = a.pace_v
    targets = readband(d["limits"], d["speed"], d["taste"], v, p.effort)
    weights = interp(g["speed"], v)[:, :, None] * interp(g["drive"], drive)[:, None, :]
    origin = (
        weights.reshape(len(v), -1) @ d["base"].reshape(weights.shape[1] * weights.shape[2], -1)
    ).reshape(targets.shape)
    keys = d["names"].tolist()
    mask = a.power * p.power_gain

    def adjust(signal, key, neg=1.0, pos=1.0, radius=0.15):
        i = keys.index(key)
        u, v = origin[:, i].T
        # The measured range of the new population and the analytic mean
        # share the same units; only the excursion changes, phase stays free.
        delta = targets[:, i] - origin[:, i]
        w = limit((signal - u) / np.maximum(v - u, 0.025), 0.0, 1.0, 0.022)
        lower = radius * np.tanh(delta[:, 0] / radius)
        upper = radius * np.tanh(delta[:, 1] / radius)
        return (1.0 - w) ** 2 * lower * neg + w**2 * upper * pos

    f["chest_roll"] += mask * adjust(y["chest_roll"], "chest_roll", 0.73, 0.73)
    f["side_bend"] += mask * adjust(y["side_bend"], "side_bend", 0.28, 0.28)
    y["hip_pitch"] = y["hip_pitch"] + p.power_gain * adjust(
        y["hip_pitch"], "hip_pitch", 0.31, 0.24, 0.112
    )
    y["rib_pitch"] = y["rib_pitch"] + p.power_gain * adjust(
        y["rib_pitch"], "rib_pitch", 0.24, 0.66, 0.23
    )
    for side, prefix in [(-1, "l_"), (1, "r_")]:
        phi = (a.phi + (0.50 if side < 0 else 0.0) - 0.146) % 1.0 + 0.146
        rising = smoother(phi, 0.276, 0.472) * (1.0 - smoother(phi, 0.777, 1.047))
        early = smoother(phi, 0.268, 0.38) * (1.0 - smoother(phi, 0.465, 0.616))
        thigh = prefix + "hip_knee"
        knee = prefix + "knee"
        fp = prefix + "footp"
        z = prefix + "az"
        yy = prefix + "ay"
        th0 = f[thigh]
        kn0 = f[knee]
        # Transfer expected changes in thigh and shin independently; only
        # the moving leg is redirected. No corrective drag during contact.
        dth = adjust(y[thigh], "r_hip_knee", 1.27, 1.06, 0.228) * mask * rising
        flex = adjust(y[knee], "r_knee", 1.0, 1.45, 0.216)
        dk = mask * (flex * mix(early, rising, ease(y[knee], 0.59, 1.51)))
        th = th0 + dth
        kn = kn0 + dk
        v0 = th0 - kn0
        v1 = th - kn
        foreZ = 0.5 * (np.sin(th) + np.sin(v1) - np.sin(th0) - np.sin(v0))
        foreY = 0.5 * (np.cos(th0) + np.cos(v0) - np.cos(th) - np.cos(v1))
        f[z] = f[z] + foreZ * 1.34
        f[yy] = f[yy] + foreY * 1.14
        f[thigh] = th
        f[knee] = kn
        ankle = adjust(y[fp], "r_footp", 0.087, 1.186, 0.516)
        f[fp] = f[fp] + mask * ankle * rising
        # Stronger elbow drive at high exertion without folding the wrist.
        fore = prefix + "fore"
        high = prefix + "up_arm"
        arc = adjust(y[fore], "r_fore", 0.05, 0.64, 0.255)
        activity = mask * ease(a.pace_v, 3.34, 5.42)
        f[fore] = f[fore] + arc * mask + activity * ease(f[fore], 0.241, 1.47) * 0.134
        f[high] = f[high] + activity * adjust(y[high], "r_up_arm", 0.456, 0.174, 0.191)
