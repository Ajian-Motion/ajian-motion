"""Quiet standing and non-periodic preparation and settling for moving gestures.
Only the cross-spectral factors and stance regression are loaded at generation.
"""

from functools import lru_cache

import numpy as np

from .vectors import PI, mix
from .weights import group


@lru_cache(1)
def rest_model():
    return group("quiet")


def stance_signal(t, seed, width, stagger, weight, life=1.0):
    model = rest_model()
    rng = np.random.default_rng(seed + 1883)
    cond = np.stack(
        np.broadcast_arrays(
            (np.asarray(width) - 0.19) / 0.052,
            np.asarray(stagger) / 0.083,
            np.asarray(weight) / 0.037,
            np.ones_like(t),
        ),
        1,
    )
    y = cond @ model["response"]
    m = model["modes"]
    # Jitter subband frequencies, keeping the same random phase for a whole-body mode.
    # Independent frequencies for different modes avoid a perfectly repeating period.
    f = model["hz"][:, None] + rng.uniform(-0.069, 0.069, m.shape[::2])
    a = rng.uniform(-PI, PI, m.shape[::2])
    e = np.exp(1j * (2 * PI * t[:, None, None] * f[None] + a[None]))
    d = np.einsum("thk,hck->tc", e, m).real * np.sqrt(2.0)
    excursion = np.sqrt(np.sum(np.abs(m) ** 2, axis=(0, 2)))
    d = 2.3 * excursion * np.tanh(d / np.maximum(0.00001, 2.3 * excursion))
    y += life * d
    return dict(zip(model["names"].tolist(), y.T))


def apply_stand(a, s, quiet, look=None):
    """Combine the same measured quiet dynamics with takeoff and recovery motions."""
    if look is None:
        look = quiet
    y = a.y
    a.rest_signal = s
    y["hip_yaw"] = mix(y["hip_yaw"], s["hip_yaw"], quiet)
    y["hip_roll"] = mix(y["hip_roll"], s["hip_roll"], quiet)
    y["chest_yaw"] = mix(y["chest_yaw"], s["chest_yaw"], quiet)
    y["chest_roll"] = mix(y["chest_roll"], s["chest_roll"], quiet)
    y["side_bend"] = mix(y["side_bend"], -s["tilt"], quiet)
    y["pitch"] = mix(y["pitch"], s["pitch"], quiet)
    a.add_hip_pitch = a.add_hip_pitch + (s["hip_pitch"] + 0.042) * quiet
    a.head_idle = look
    a.bias = a.bias + quiet * (s["height"] - 0.903)
