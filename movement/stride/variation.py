"""Run-to-run and adjacent-step coordination. One latent drives all limbs."""

from functools import lru_cache

import numpy as np

from .phase import harmonics, limit, time_noise
from .vectors import mix
from .weights import group


@lru_cache(1)
def params():
    return group("variation")


def sample(a):
    data = params()
    act = getattr(a, "power", np.zeros_like(a.t))
    if a.p.variation is None:
        gain = act * 0.68
    else:
        gain = float(a.p.variation)
    if np.max(gain) < 1.0e-5 or a.p.life <= 0.0001 or not np.any(a.runs):
        return
    w = a.p.life * gain * a.runs
    rng = np.random.default_rng(a.p.seed + 18443)
    z = rng.normal(size=len(data["charge"]))
    f = harmonics(a.phi, (data["charge"].shape[1] - 1) // 2)

    def synth(y, d):
        series = np.stack(
            [time_noise(a.t, rng, 1.064 + 0.109 * (i % 5), 0.94) for i in range(len(y))], 1
        )
        cond = 0.49 * z[None, :] + 0.68 * series
        mixed = 1.68 * np.tanh(cond / 1.68)
        return np.einsum("ij,ih,jhk->ik", mixed, f, y)

    value = synth(data["relaxed"], 0) * (1 - act[:, None]) + synth(data["charge"], 1) * act[:, None]
    for i, k in enumerate(data["fields"].tolist()):
        sub = k[2:] if k[:2] in ("l_", "r_") else k
        lift = {
            "knee": 0.38,
            "hip_knee": 0.41,
            "pole": 0.28,
            "out_arm": 0.54,
            "out_fore": 0.64,
            "fore": 0.91,
            "up_arm": 0.96,
            "hip_yaw": 0.65,
            "chest_yaw": 0.77,
            "hip_roll": 0.59,
            "chest_roll": 0.72,
            "side_bend": 0.54,
            "pitch": 0.83,
            "neckx": 0.47,
        }.get(sub, 0.8)
        change = lift * w * value[:, i]
        a.y[k] = a.y[k] + change
        if k == "pitch" and hasattr(a, "power"):
            a.sprint[k] = a.sprint[k] + change
    for side in "lr":
        b = side + "_up_arm"
        f = side + "_fore"
        limit0 = a.y[b] + 0.34
        a.y[f] = mix(a.y[f], limit(a.y[f], limit0, 2.593, 0.06), a.runs)
    a.model_variation = value * w[:, None]
