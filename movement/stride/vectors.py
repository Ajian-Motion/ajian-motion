"""Vector and orientation operations for the neutral 51-joint skeleton.
Metres, positive Y up and positive Z ahead. Local output rotations use XYZW.
"""

import numpy as np
from scipy.ndimage import gaussian_filter1d
from scipy.spatial.transform import Rotation

from ..neutral import T, par
from ..rig import pack

ID = np.eye(3)
EX, EY, EZ = ID
L = T - T[par]
PI = np.pi
RAD = PI / 180
LEG = float(np.linalg.norm(L[70]) + np.linalg.norm(L[71]))


def tr(a):
    return np.swapaxes(a, -2, -1)


def mv(r, x):
    return np.einsum("...ij,...j->...i", r, x)


def dot(a, b):
    return np.sum(a * b, axis=-1)


def length(a):
    return np.sqrt(np.maximum(0, dot(a, a)))


def unit(a):
    return a / np.maximum(length(a)[..., None], 1e-9)


def V(x, y, z):
    return np.stack(np.broadcast_arrays(x, y, z), axis=-1)


def flat(a):
    return a[..., [0, 2]]


def cross(x, y):
    return np.cross(x, y)


def mix(a, b, u):
    return a + (b - a) * u


def smooth(v, s, axis=0):
    return gaussian_filter1d(v, s, axis=axis, mode="nearest") if s > 0.01 else v


def lin(x, a, b):
    return np.clip((x - a) / (b - a), 0.0, 1.0)


def ease(x, a, b):
    t = lin(x, a, b)
    return t * t * (3 - 2 * t)


def smoother(x, a=0, b=1):
    t = lin(x, a, b)
    return t * t * t * (10 - 15 * t + 6 * t * t)


def wrap(x):
    return (x + PI) % (2 * PI) - PI


def rotvec(r):
    return Rotation.from_matrix(r.reshape(-1, 3, 3)).as_rotvec().reshape(*r.shape[:-2], 3)


def expv(v):
    return Rotation.from_rotvec(v.reshape(-1, 3)).as_matrix().reshape(*v.shape[:-1], 3, 3)


def xyz(x=0, y=0, z=0):
    v = V(x, y, z)
    return Rotation.from_euler("xyz", v.reshape(-1, 3)).as_matrix().reshape(*v.shape[:-1], 3, 3)


def degrees(x=0, y=0, z=0):
    return xyz(np.asarray(x) * RAD, np.asarray(y) * RAD, np.asarray(z) * RAD)


def ry(y):
    c, s = np.cos(y), np.sin(y)
    z = 0 * c
    return np.stack((V(c, z, s), V(z, z + 1, z), V(-s, z, c)), axis=-2)


def mat(q):
    q = np.asarray(q)
    return Rotation.from_quat(q.reshape(-1, 4)).as_matrix().reshape(*q.shape[:-1], 3, 3)


def blend(r, s, a):
    return r @ expv(rotvec(tr(r) @ s) * np.asarray(a)[..., None])


def angle(u, v):
    return np.arccos(np.clip(dot(unit(u), unit(v)), -1.0, 1.0))


def align(a, b):
    a, b = np.broadcast_arrays(unit(a), unit(b))
    v = cross(a, b)
    c = dot(a, b)
    q = np.concatenate([v, (1.0 + c)[..., None]], -1)
    if np.any(c < -0.99999999):
        h = unit(cross(a, ID[np.argmin(np.abs(a), axis=-1)]))
        q = np.where(
            (c < -0.99999999)[..., None], np.concatenate([h, np.zeros_like(c)[..., None]], -1), q
        )
    return mat(q)


def frame(z, hint):
    z = unit(z)
    x = unit(cross(hint, z))
    return np.stack([x, cross(z, x), z], axis=-1)


def basis(u, v, x, y):
    return frame(x, y) @ tr(frame(u, v))


def from_world(root, r):
    return np.column_stack((root, pack(r, len(root)).reshape(len(root), -1)))
