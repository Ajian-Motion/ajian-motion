"""Running effort response. Replaces only the learned running envelope.
Single- and multi-step deviations, support timing and user route remain shared."""

from functools import lru_cache

import numpy as np
from scipy.interpolate import CubicSpline, PchipInterpolator

from .phase import harmonics, limit, phase_model, time_noise
from .vectors import ease, mix, smooth, smoother
from .weights import group


@lru_cache(1)
def model():
    return group("drive")


def interp(w, v):
    return CubicSpline(w, np.eye(len(w)), axis=0, bc_type="natural")(np.clip(v, *w[[0, -1]]))


def newprior(speed, effort, phi):
    m = model()
    a = interp(m["vel"], speed)
    b = interp(m["drive"], effort)
    h = (m["coeff"].shape[2] - 1) // 2
    v = harmonics(phi, h)
    s = (a[:, :, None] * b[:, None, :]).reshape(len(speed), -1)
    coeff = m["coeff"].reshape(s.shape[1], -1)
    track = (s @ coeff).reshape(len(speed), v.shape[1], -1)
    return np.einsum("nh,nhk->nk", v, track), m["names"].tolist()


def kinetic(a):
    r = a.runs
    v = a.pace_v
    p = a.p
    # Effort is a relative athletic emphasis at the current speed. Keep a
    # usable low-intensity run. Intention modifies all joints coherently.
    g = np.random.default_rng(p.seed + 19171)
    energy = p.effort + 0.07 + 0.94 * smoother(v, 2.83, 5.50)
    energy += time_noise(a.t, g, 1.23, 0.124) * p.life
    energy += np.tanh(np.gradient(smooth(v, 0.129 * p.hz), a.t) * 0.52) * 0.28
    me, a.fields = newprior(v, energy, a.phi)
    a.drive = energy
    table = phase_model(True)
    body = table.ch
    coeff = table.mean(np.clip(v, *table.v[[0, -1]]))
    h = harmonics(a.phi, (coeff.shape[1] - 1) // 2)
    original = np.einsum("nh,nhc->nc", h, coeff)
    delta = getattr(a, "prediction_shift", np.zeros_like(original))
    amp = getattr(p, "amount", 1.0) * getattr(a, "steady", 1.0)
    gain = {
        "pitch": 0.91,
        "hip_yaw": 0.86,
        "chest_yaw": 0.68,
        "hip_roll": 0.56,
        "chest_roll": 0.78,
        "side_bend": 0.56,
        "sway": 0.36,
        "height": 0.31,
        "neckx": 0.48,
        "neckz": 0.41,
        "up_arm": 0.965,
        "fore": 0.94,
        "out_arm": 0.70,
        "out_fore": 0.82,
        "bend": 0.83,
        "handx": 0.78,
        "handz": 0.87,
        "knee": 0.26,
        "pole": 0.43,
        "footp": 0.117,
        "hip_knee": 0.35,
    }
    for j, k in enumerate(a.fields):
        i = body.index(k)
        what = k[2:] if k[:2] in ["l_", "r_"] else k
        # Preserve temporal deviations. A context network trained to minimize
        # squared error tends to pull large excursions towards the median.
        strength = gain.get(what, 0.2)
        correlated = delta[:, i] * amp
        center = me[:, j]
        if what == "pitch":
            center = (center + 0.009) / 0.868
        # A broad amplitude band keeps the new population response while
        # retaining approximately half of the multi-step contextual residual.
        a.y[k] += r * strength * (center - original[:, i] - 0.69 * correlated)
    for side in "lr":
        f = side + "_fore"
        b = side + "_up_arm"
        q = side + "_bend"
        # Flexion is expressed on the real arm plane. The projected pitch
        # difference is not itself elbow flexion.
        lo = a.y[b] + 0.73
        a.y[f] = mix(a.y[f], limit(a.y[f], lo, 2.71, 0.073), r)
        a.y[q] = mix(a.y[q], limit(a.y[q], 0.71, 2.32, 0.05), r)


@lru_cache(1)
def release_data():
    f = group("release")
    speed = f["conditions"]
    return f["time"], CubicSpline(speed, f["curves"], axis=0), speed


def release(a, phase, p, b):
    """Find positive subframe crossings. One complete, unclipped response around each release."""
    grid, table, x = release_data()
    t = a.t
    u = a.pace_v
    active = np.zeros_like(t)
    for j in np.flatnonzero(
        (p[1:] >= 0.523599) & (p[:-1] < 0.523599) & (phase[:-1] > 0.145) & (phase[:-1] < 0.63)
    ):
        if np.max(a.runs[max(0, j - 14) : j + 15]) < 1.0e-6:
            continue
        c = np.interp(0.523599, p[j : j + 2], t[j : j + 2])
        speed = np.interp(c, t, u)
        y = table(np.clip(speed, *x[[0, -1]]))
        l, r = np.searchsorted(t, [c + grid[0], c + grid[-1]])
        q = t[l:r] - c
        val = PchipInterpolator(grid, y)(q)
        active[l:r] += smoother(q, grid[0], -0.072) * (1.0 - smoother(q, 0.084, grid[-1])) * val
    # Do not curl under the floor when the ankle is still level.
    toe = limit(active, 0.0, np.maximum(0.01, p + 0.018), 0.013) * ease(p, -0.014, 0.114)
    toe = smooth(toe, 0.010 * a.p.hz)
    return mix(b, p - toe, a.runs)
