"""Continuous, condition-controlled movement prediction.
A joint latent describes several neighbouring strides; no nearest-take retrieval.
Training-only encoder lives outside this file. Deployable forward pass is NumPy.
"""

import numpy as np
from scipy.interpolate import CubicSpline

from .phase import harmonics
from .weights import group

Z = 12


def motion_inputs(
    v,
    cadence,
    running,
    tilt=0.0,
    turn=0.0,
    side=0.0,
    female=1.0,
    terrain=0.0,
    task=0.0,
    starting=0.0,
    footwear=0.0,
):
    return np.stack(
        np.broadcast_arrays(
            v / 2.0,
            np.sqrt(np.maximum(0.0, v)),
            cadence / 142.0,
            v * 120 / np.maximum(60, cadence) / 1.8,
            running,
            tilt,
            turn,
            side,
            female,
            terrain,
            task,
            starting,
            footwear,
        ),
        axis=-1,
    )


def condition(base, extras, mask):
    return np.concatenate([base, extras * mask, mask], axis=-1)


def dense(z, k, v):
    return z @ v[k + ".weight"].T + v[k + ".bias"]


def act(z):
    return z / (1 + np.exp(-np.clip(z, -40.0, 40.0)))


def numpy_forward(ctx, style, params):
    p = params
    # Shared window encoder. Given only user-controllable context at inference.
    e = act(dense(ctx, "control.0", p))
    h = act(dense(e, "control.2", p))
    a = h.reshape(len(h), -1)
    a = act(dense(a, "middle.0", p))
    b = act(dense(a, "middle.2", p))
    u = dense(b, "baseline", p)
    if "detail.0.weight" in p:
        latent = np.concatenate([b, style], axis=1)
        y = act(dense(latent, "detail.0", p))
        y = act(dense(y, "detail.2", p))
        u = u + dense(y, "detail.4", p)
    return u.reshape(len(u), -1, len(p["scale"]))


def prediction(a):
    p = a.p
    params = group("predict")
    channels = params["channels"].tolist()
    if channels != list(a.y):
        raise ValueError("Mismatched stride coefficients")
    # A route determines the control trajectory several steps before and after the request.
    f = a.phi
    knots = np.arange(np.floor(f[0]) - 1, np.ceil(f[-1]) + 2, 0.5)
    velocity = a.at(a.pace_v, knots)
    rate = a.at(a.cad, knots)
    run = a.at(a.runs, knots)
    heading = a.at(a.heading, knots)
    delta = np.gradient(heading, 0.5)
    x = motion_inputs(velocity, rate, run, turn=np.clip(delta, -0.3, 0.3))
    nature = a.at(a.stats, knots)
    auto = np.column_stack([nature[:, 2], nature[:, 3], nature[:, 4], nature[:, 6]])
    base = (x - params["cm"]) / params["cs"]
    ex = (auto - params["em"]) / params["es"]
    flags = np.ones_like(ex)
    flags[:, 3] = 0
    cond = condition(base, ex, flags)
    at = np.clip(np.arange(len(knots))[:, None] + np.arange(-2, 3)[None, :] * 2, 0, len(knots) - 1)
    # The initial state and correlation time are reused for the whole passage.
    seq = np.random.default_rng(p.seed + 997)
    z = seq.normal(size=(len(knots), Z))
    for i in range(1, len(z)):
        z[i] = 0.924 * z[i - 1] + 0.383 * z[i]
    coeff = numpy_forward(cond[at], np.clip(z, -2, 2) * (0.25 * p.life), params)
    # Continuous interpolation of full Fourier coefficients prevents phase resets.
    h = (coeff.shape[1] - 1) // 2
    basis = harmonics(f, h)
    c = CubicSpline(knots, coeff, axis=0)(f)
    residual = np.einsum("nk,nkj->nj", basis, c) * params["scale"][None, :]
    amp = getattr(p, "amount", 1.0) * getattr(a, "steady", 1.0)
    for j, key in enumerate(channels):
        a.y[key] += amp * residual[:, j]
    a.prediction_shift = residual
