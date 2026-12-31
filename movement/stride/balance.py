"""Simultaneous offline correction of contact, rolling ankles and both knees.

Each instant is joined to its two neighbours. A small residual in ankle placement
is preferable to a sudden knee extension. Minimises changes to learned knee motion,
not total human motion. Banded least squares keeps this inexpensive on CPU.
"""

import numpy as np
from scipy.linalg import solveh_banded

from .feet import rocker
from .phase import limit
from .vectors import EY, EZ, L, V, dot, ease, length, mix, mv, ry, smooth, unit

D = 10


def normal_matrix(n, hz):
    size = n * D
    bands = np.zeros((2 * D + 1, size))
    bands[0] = 1
    lambdas = np.array([0.051, 0.064, 0.047, 0.047, 0.034, 0.034, 0.044, 0.044, 0.050, 0.050])
    curves = np.array([0.038, 0.052, 0.038, 0.038, 0.029, 0.029, 0.031, 0.031, 0.049, 0.049])
    for k, w in enumerate([lambdas, curves]):
        vals = [1.0, -1.0] if not k else [1.0, -2.0, 1.0]
        weights = np.tile((w * hz) ** (2 * (k + 1)), n - k - 1)
        for i, v in enumerate(vals):
            for j in range(i, len(vals)):
                bands[(j - i) * D, i * D : i * D + len(weights)] += weights * v * vals[j]
    return bands


def linear_step(bands, A, b):
    n = len(b)
    block = A.swapaxes(1, 2) @ A
    lhs = bands.copy()
    for offset in range(D):
        lhs[offset].reshape(n, D)[:, : D - offset] += np.diagonal(block, offset, 1, 2)
    rhs = np.einsum("nkd,nk->nd", A, b)
    return solveh_banded(
        lhs, rhs.ravel(), lower=True, overwrite_ab=True, overwrite_b=True, check_finite=False
    ).reshape(n, D)


def prepare(a, f, hip, j):
    v = a.runs
    # The angle-response mask lets a lifted foot roll more easily than one flat on the floor.
    release = ease(f["phase"], 0.37 - 0.12 * v, 0.535 - 0.205 * v)
    locked = 1.0 - f["lock"]
    contact_angle = f.get("relative_pitch", f["p"])
    flex = ease(contact_angle, 0.007, 0.205) * release
    footADJ = (0.26 * locked + 0.97 * flex) * (0.126 + 0.047 * v)
    footADJ += ease(-contact_angle, 0.01, 0.229) * 0.049
    hinge = 1.0 - release * (1.0 - ease(f["phase"], 0.543 - 0.184 * v, 0.678 - 0.161 * v)) * ease(
        contact_angle, 0.05, 0.265
    )
    if np.max(a.runs) > 0.0:
        hinge = mix(hinge, 1.0, v)
    free0 = ease(f["lift"], 0.002, 0.045)
    free = 0.20 * locked + 0.80 * free0
    h, z = rocker(f["p"], f["toe"])
    turns = mv(ry(f["yaw"]), EZ)
    return {
        "u": mv(hip, L[j]),
        "A": length(L[j + 1]),
        "B": length(L[j + 2]),
        "da": footADJ,
        "db": footADJ * hinge,
        "free": free,
        "dz": (0.016 + 0.055 * v) * locked,
        "dy": (0.014 + 0.044 * v) * free,
        "dk": (0.050 + 0.022 * v) * (0.76 + 0.35 * locked),
        "fwd": turns,
        "h": h,
        "z": z,
        "raw": f["ank"],
        "p": f["p"],
        "toe": f["toe"],
        "knee": f["bend"],
    }


def patch(a, d, x, base, idx):
    # Latent scales are in metres and radians per unit of coefficient.
    ang = x[:, 2 + idx]
    up = x[:, 4 + idx]
    step = x[:, 6 + idx]
    bend = x[:, 8 + idx]
    p = d["p"] + d["da"] * ang
    b = d["toe"] + d["db"] * ang
    h, z = rocker(p, b)
    th = (h - d["h"]) + up * d["dy"]
    tz = (z - d["z"]) + step * d["dz"]
    ank = d["raw"] + EY * th[:, None] + d["fwd"] * tz[:, None]
    knee = d["knee"] + d["dk"] * bend
    return p, b, ank, knee


def joint_solve(a, feet, hip, steps=5):
    n = len(a.t)
    v = a.runs
    fore = mv(a.R, EZ)
    dy = (0.0075 + 0.005 * v)[:, None] * EY
    dz = (0.0065 + 0.008 * v)[:, None] * fore
    base = a.path.copy() + mv(a.R, V(a.sway, 0, a.depth))
    base[:, 1] = a.y_info["desired"] + a.path[:, 1]
    inputs = [prepare(a, f, hip, j) for f, j in zip(feet, (69, 83))]
    # When the route supplies a terminal footprint let knee flexion
    # absorb residuals rather than sinking the moving toe back to the floor.
    for f, u in zip(feet, inputs):
        if "explicit" in f:
            vfree = smooth(f["explicit"] * ease(f["lift"], 0.002, 0.024), 0.047 * a.p.hz)
            u["dy"] *= 1.0 - 0.624 * vfree
            u["dk"] *= 1.0 + 0.73 * vfree
            u["dz"] *= 1.0 - 0.33 * vfree
        if "relative_pitch" in f:
            delta = f["roughness"]
            u["da"] *= 0.49 - 0.23 * delta
            u["db"] *= 0.49 - 0.23 * delta
            u["dk"] *= 1.0 + 0.65 * delta
            u["dk"] *= 1.0 - 0.68 * f.get("flexion_keep", 0.0)
            u["fwd"][:, 1] = f["gradient"]
    m = normal_matrix(n, a.p.hz)
    x = np.zeros((n, D))
    tol = (0.00073 + 0.0006 * v)[:, None]
    A = np.zeros((n, 2, D))
    for it in range(steps):
        root = base + dy * x[:, :1] + dz * x[:, 1:2]
        bvec = []
        for k, (f, u) in enumerate(zip(feet, inputs)):
            p, b, ank, knee = patch(a, u, x, base, k)
            limb = ank - root - u["u"]
            direction = unit(limb)
            M, N = u["A"], u["B"]
            real = np.sqrt(M * M + N * N + 2 * M * N * np.cos(knee))
            err = length(limb) - real
            A[:, k, 0] = -dot(direction, dy)
            A[:, k, 1] = -dot(direction, dz)
            forward = dot(direction, u["fwd"])
            eps = 0.00025
            h1, z1 = rocker(p + u["da"] * eps, b + u["db"] * eps)
            h0, z0 = rocker(p - u["da"] * eps, b - u["db"] * eps)
            A[:, k, 2 + k] = ((h1 - h0) * direction[:, 1] + (z1 - z0) * forward) / (2 * eps)
            A[:, k, 4 + k] = u["dy"] * direction[:, 1]
            A[:, k, 6 + k] = u["dz"] * forward
            A[:, k, 8 + k] = (M * N * np.sin(knee) / real) * u["dk"]
            bvec.append(dot(A[:, k, :], x) - err)
        y = linear_step(m, A / tol[:, :, None], np.stack(bvec, axis=1) / tol)
        x = mix(x, y, 0.72 if it < 2 else 0.87)
    root = base + dy * x[:, :1] + dz * x[:, 1:2]
    limits = []
    for k, (f, u) in enumerate(zip(feet, inputs)):
        p, b, ank, knee = patch(a, u, x, base, k)
        # Tiny hinge/input differences at near-straight reach produce visibly large pops.
        # Any remaining sub-mm support discrepancy resolves along the full leg, retaining
        # the smooth two-knee solution instead of a separate frame-by-frame IK clamp.
        knee = limit(knee, 0.113 + 0.054 * v, 2.64, 0.026)
        diff = ank - root - u["u"]
        M, N = u["A"], u["B"]
        dist = np.sqrt(M * M + N * N + 2 * M * N * np.cos(knee))
        f["planned"] = ank
        f["ank"] = root + u["u"] + dist[:, None] * unit(diff)
        f["p"] = p
        f["toe"] = b
        f["residual"] = length(f["ank"] - ank)
        f["newbend"] = knee
        h, _z = rocker(p, b)
        limits.append(h + f.get("y_under", 0.0) - f["ank"][:, 1])
    floor = np.max(limits, axis=0)
    rise = smooth(0.0011 * np.logaddexp(0, floor / 0.0011), a.p.hz * 0.026)
    root[:, 1] += rise
    for f in feet:
        f["ank"][:, 1] += rise
    a.adjust = x
    a.root = root
    a.y_info.update(delta=base[:, 1] - root[:, 1], lift=rise)


def flight_height(root, rotations, power, hz):
    """Share a small correction between the takeoff and landing frames.

    During a sprint, the measured centre of the articulated body can crest
    too abruptly when the knees and arms reverse. Fit one translation for
    the entire figure. Constrain stance positions much more than flight.
    Changes of velocity and acceleration are regularized across both ends.
    """
    from ..rig import T, chain, mv, sole
    from ..support import mass_estimate
    from .vectors import smoother

    p = chain(root, rotations)
    height = mass_estimate(p, rotations)[:, 1]
    patches = []
    for ankle in (71, 85):
        toe = ankle + 1
        tip = p[toe] + mv(rotations[toe], [0.0, 0.002 - T[toe, 1], 0.06])
        patches.extend([sole(p, rotations, ankle)[:, :, 1].min(1), tip[:, 1]])
    clearance = np.minimum.reduce(patches)
    freedom = smoother(clearance, 0.002, 0.017)
    sigma = 0.0002 + 0.0038 * freedom
    inertial = (hz * hz * sigma[1:-1] / 3.4) ** 2 * power[1:-1]
    rhs = inertial * (-9.81 / hz**2 - np.diff(height, 2))
    damping = (0.021 * hz) ** 2
    curvature = inertial + damping**2
    # Diagonals of W + damping * D1.T D1 + D2.T diag(curvature) D2.
    band = np.zeros((3, len(height)))
    band[0] = (0.004 / sigma) ** 2
    band[0, 1:] += damping
    band[0, :-1] += damping
    band[1, :-1] = -damping
    band[0, :-2] += curvature
    band[0, 1:-1] += 4 * curvature
    band[0, 2:] += curvature
    band[1, :-2] -= 2 * curvature
    band[1, 1:-1] -= 2 * curvature
    band[2, :-2] += curvature
    correction = solveh_banded(band, np.diff(np.pad(rhs, 2), 2), lower=True)
    return 0.014 * np.tanh(correction / 0.014)
