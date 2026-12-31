"""Give the portable skeleton a weight: segments, strength, joint range and the points that touch the floor.

Segment masses, centres and radii of gyration follow the female column of de Leva (1996),
"Adjustments to Zatsiorsky-Seluyanov's segment inertia parameters", J. Biomechanics 29(9).
Every quantity is per kilogram of body mass, so the same table serves any total weight.

Twenty-one joints carry the weight. The fingers ride along with the hands.
"""

import numpy as np
from scipy.spatial.transform import Rotation

from . import rig as g

JOINTS = [1, 2, 3, 4, 5, 6, 7, 8, 9, 32, 33, 34, 35, 69, 70, 71, 72, 83, 84, 85, 86]
HINGES = {8, 34, 70, 84, 72, 86}  # elbows, knees and toes bend about one axis

# The relaxed stance that timed scenes start from, feet level. Rotation vectors in degrees, for the left side.
# Every movement here is measured from this pose, so a still body stands exactly like the other clips.
STANCE = {
    "hips": (1.5, 0, 0),
    "spine": (0.4, 0, 0),
    "chest": (0.3, 0, 0),
    "neck": (-0.5, 0, 0),
    "head": (-0.5, 0, 0),
    "Shoulder": (0, 0, 0),
    "UpperArm": (4.9, 15.5, 10.2),
    "LowerArm": (-18.5, 14.3, 13.4),
    "Hand": (5.0, -4.0, -1.5),
    "UpperLeg": (-6.2, -7.0, 0.3),
    "LowerLeg": (7.3, 0.9, -1.2),
    "Foot": (0, -12.0, 0),
    "Toes": (0, 0, 0),
}
# A resting hand, right side: how far each digit joint folds toward the palm.
DIGITS = {
    "Index": (13.7, 13.1, 6.4),
    "Middle": (14.7, 15.2, 7.5),
    "Ring": (15.4, 16.9, 8.4),
    "Little": (16.4, 18.9, 9.5),
    "Thumb": ((5.8, -5.8, 4.3), (2.2, -6.1, -2.9), (0, 0, -5.0)),
}

# Joint range in degrees from the stance, per axis: bend, turn, side. Elbows, knees and toes only bend.
# Forward bend of the arms, hips and elbows is negative about +X, as in the rest of the engine.
RANGE = {
    "spine": [(-24, 34), (-22, 22), (-16, 16)],
    "chest": [(-20, 28), (-22, 22), (-16, 16)],
    "neck": [(-18, 26), (-32, 32), (-16, 16)],
    "head": [(-16, 24), (-32, 32), (-16, 16)],
    "Shoulder": [(-20, 20), (-20, 20), (-26, 26)],
    "UpperArm": [(-172, 62), (-95, 95), (-125, 125)],
    "LowerArm": [(-128, 14)],
    "Hand": [(-38, 38), (-30, 30), (-38, 38)],
    "UpperLeg": [(-124, 30), (-34, 34), (-34, 34)],
    "LowerLeg": [(-5, 136)],
    "Foot": [(-34, 50), (-14, 14), (-14, 14)],
    "Toes": [(-48, 12)],
}

# What an athletic adult can push with, in newton metres per kilogram of body mass.
STRENGTH = {
    "spine": 6.0,
    "chest": 5.0,
    "neck": 1.0,
    "head": 0.8,
    "Shoulder": 2.0,
    "UpperArm": 1.2,
    "LowerArm": 0.9,
    "Hand": 0.3,
    "UpperLeg": 5.0,
    "LowerLeg": 5.0,
    "Foot": 4.0,
    "Toes": 1.0,
}
# How fast an athletic adult turns each joint in a jump or a throw of the arms, in degrees per second.
SPEED = {
    "spine": 260,
    "chest": 260,
    "neck": 300,
    "head": 300,
    "Shoulder": 300,
    "UpperArm": 800,
    "LowerArm": 750,
    "Hand": 400,
    "UpperLeg": 720,
    "LowerLeg": 850,
    "Foot": 700,
    "Toes": 700,
}


def part(joint):
    """Name of a joint without its side."""
    name = g.labels[joint]
    for side in ("left", "right"):
        if name.startswith(side):
            return name[len(side) :]
    return name


def stance(joint):
    """Local rotation of a joint in the relaxed stance."""
    v = np.array(STANCE[part(joint)], float)
    if g.labels[joint].startswith("right"):
        v[1:] *= -1
    if joint in (71, 85):  # soles flat on the floor, turned out with the leg
        leg = stance(1) * stance(joint - 2) * stance(joint - 1)
        return leg.inv() * Rotation.from_rotvec([0, v[1] * g.rad, 0])
    return Rotation.from_rotvec(v * g.rad)


def hinge(joint):
    """Axis of a one-way joint in its parent's rest frame. The elbow bends square to the upper arm."""
    if joint in (8, 34):
        d = g.unit(g.vec(joint))
        return [-d[1], d[0], 0.0]
    return [1.0, 0.0, 0.0]


def digits():
    """Local quaternions of the thirty finger joints at rest, and the axis along which each one folds."""
    out = []
    for j in g.ids:
        name = part(j)
        digit = next((d for d in DIGITS if name.startswith(d)), None)
        if digit is None:
            continue
        side = 1 if g.labels[j].startswith("right") else -1
        k = (j - (36 if side > 0 else 10)) % 3
        if digit == "Thumb":
            v = np.array(DIGITS[digit][k], float) * [1, side, side]
            fold = [0.0, side * 9.0, side * 5.0]
        else:
            v = np.array([0.0, 0.0, -side * DIGITS[digit][k]])
            fold = [0.0, 0.0, -side * (42.0, 52.0, 30.0)[k]]
        out.append(dict(joint=j, rest=(v * g.rad).tolist(), fold=(np.array(fold) * g.rad).tolist()))
    return out


def rod(mass, a, b, at, along, across):
    """A limb between two joints. Centre as a share of its length, radii of gyration likewise."""
    v = b - a
    size = np.linalg.norm(v)
    d = v / size
    spread = np.outer(d, d)
    inertia = (across * size) ** 2 * (np.eye(3) - spread) + (along * size) ** 2 * spread
    return mass, at * v, inertia


def block(mass, centre, size):
    """A box-shaped piece of the trunk, head or foot."""
    x, y, z = size
    inertia = np.diag([y * y + z * z, x * x + z * z, x * x + y * y]) / 12.0
    return mass, np.array(centre, float), inertia


def segments():
    """Mass, centre and inertia about that centre, each in the rest frame of the joint that carries it."""
    T = g.T
    out = {
        1: block(0.1247, [0, 0.02, 0], [0.32, 0.17, 0.20]),
        2: block(0.1465, [0, 0.045, 0], [0.28, 0.17, 0.18]),
        3: block(0.1545, [0, 0.075, 0], [0.33, 0.22, 0.20]),
        5: block(0.0668, [0, 0.075, 0.015], [0.15, 0.24, 0.19]),
    }
    for arm, leg in ((7, 69), (33, 83)):
        out[arm] = rod(0.0255, T[arm], T[arm + 1], 0.5754, 0.148, 0.27)
        out[arm + 1] = rod(0.0138, T[arm + 1], T[arm + 2], 0.4559, 0.094, 0.26)
        out[arm + 2] = rod(0.0056, T[arm + 2], T[arm + 7], 0.75, 0.335, 0.50)
        out[leg] = rod(0.1478, T[leg], T[leg + 1], 0.3612, 0.162, 0.366)
        out[leg + 1] = rod(0.0481, T[leg + 1], T[leg + 2], 0.4416, 0.093, 0.27)
        toe = T[leg + 3] - T[leg + 2]
        out[leg + 2] = block(0.0129, toe * 0.45 + [0, -0.02, 0], [0.08, 0.06, 0.23])
    total = sum(m for m, _, _ in out.values())
    return {j: (m / total, c, i) for j, (m, c, i) in out.items()}


def contacts():
    """Heel, ball and toe on both edges of each sole. The heel and ball sit where rig.sole puts them."""
    out = []
    for foot in (71, 85):
        for edge in (-0.035, 0.035):
            out.append((foot, "heel", [edge, -g.T[foot, 1] + 0.002, -0.028]))
            out.append((foot + 1, "ball", [edge, -g.T[foot + 1, 1] + 0.002, 0.012]))
            out.append((foot + 1, "toe", [edge * 0.8, -g.T[foot + 1, 1] + 0.002, 0.06]))
    return out


def capsules():
    """Rounded limbs that keep the body out of itself: name, joint, both ends in its rest frame, radius."""
    T = g.T
    out = [
        ("head", 5, [0, 0.07, 0.01], [0, 0.115, 0.015], 0.092),
        ("chest", 3, [-0.05, 0.05, 0], [0.05, 0.05, 0], 0.092),
        ("belly", 2, [-0.03, 0.03, 0], [0.03, 0.03, 0], 0.078),
        ("pelvis", 1, [-0.045, 0.01, 0], [0.045, 0.01, 0], 0.08),
    ]
    for side, arm, leg in (("left", 7, 69), ("right", 33, 83)):
        palm = 0.73 * np.mean([T[arm + 2 + k] - T[arm + 2] for k in (1, 4, 7, 10)], axis=0)
        thigh = T[leg + 1] - T[leg]
        out += [
            (side + " upper arm", arm, [0, 0, 0], T[arm + 1] - T[arm], 0.037),
            (side + " forearm", arm + 1, [0, 0, 0], T[arm + 2] - T[arm + 1], 0.030),
            (side + " hand", arm + 2, [0, 0, 0], palm * 1.6, 0.026),
            (side + " thigh", leg, 0.25 * thigh, thigh, 0.056),
            (side + " shin", leg + 1, [0, 0, 0], T[leg + 2] - T[leg + 1], 0.042),
            (side + " foot", leg + 2, [0, 0, 0], T[leg + 3] - T[leg + 2], 0.034),
        ]
    return out


def apart():
    """Pairs of capsules that can meet. Neighbours along a limb always touch and are left out."""
    names = [c[0] for c in capsules()]
    arm, leg = ("upper arm", "forearm", "hand"), ("thigh", "shin", "foot")
    out = []
    for side, other in (("left", "right"), ("right", "left")):
        for a in arm:
            out += [(f"{side} {a}", "head")]
            out += [(f"{side} {a}", f"{s} {b}") for s in (side, other) for b in leg]
        out += [(f"{side} {a}", b) for a in arm[1:] for b in ("chest", "belly", "pelvis")]
        out += [(f"{side} upper arm", b) for b in ("belly", "pelvis")]
        out += [(f"{side} {b}", c) for b in leg[:2] for c in ("head", "chest")]
        out += [(f"{side} forearm", f"{other} upper arm"), (f"{side} hand", f"{other} upper arm")]
        out += [(f"{side} hand", f"{other} forearm"), (f"{side} thigh", f"{other} shin")]
        out += [(f"{side} thigh", f"{other} foot"), (f"{side} shin", f"{other} foot")]
    out += [(f"left {b}", f"right {b}") for b in ("forearm", "hand", *leg)]
    return [[names.index(a), names.index(b)] for a, b in out]


def rounded(x):
    """Nine digits after the point. Every computer then starts the solver with the same numbers and gets the same move."""
    if isinstance(x, dict):
        return {k: rounded(v) for k, v in x.items()}
    if isinstance(x, (list, tuple)):
        return [rounded(v) for v in x]
    return round(x, 9) if isinstance(x, float) else x


def body_info():
    """Plain numbers for runtime/physics.js. The angles are radians, the moments are taken about each joint."""
    index = {j: i for i, j in enumerate(JOINTS)}
    pieces = []
    for j, (m, c, inertia) in segments().items():
        spread = 0.5 * np.trace(inertia) * np.eye(3) - inertia  # second moment about the centre
        pieces.append(
            dict(
                joint=index[j],
                mass=m,
                first=(m * c).tolist(),
                second=(m * (spread + np.outer(c, c))).ravel().tolist(),
            )
        )
    freedom, low, high = [], [], []
    for j in JOINTS[1:]:
        limits = RANGE[part(j)]
        freedom.append(len(limits))
        low += [a * g.rad for a, _ in limits]
        high += [b * g.rad for _, b in limits]
    info = dict(
        joints=JOINTS,
        order=list(g.ids),
        names=[g.labels[j] for j in JOINTS],
        parent=[-1] + [index[g.par[j]] for j in JOINTS[1:]],
        offset=[[0.0, 0.0, 0.0]] + [g.vec(j).tolist() for j in JOINTS[1:]],
        freedom=[6] + freedom,
        low=low,
        high=high,
        stance=[stance(j).as_matrix().ravel().tolist() for j in JOINTS],
        hinge=[hinge(j) if j in HINGES else None for j in JOINTS],
        digits=digits(),
        strength=[0.0] + [STRENGTH[part(j)] for j in JOINTS[1:]],
        speed=[0.0] + [SPEED[part(j)] * g.rad for j in JOINTS[1:]],
        segments=pieces,
        contacts=[dict(joint=index[j], part=name, offset=v) for j, name, v in contacts()],
        capsules=[
            dict(name=name, joint=index[j], ends=[list(map(float, p)), list(map(float, q))], radius=r)
            for name, j, p, q, r in capsules()
        ],
        apart=apart(),
    )
    return rounded(info)


if __name__ == "__main__":  # for the training scripts, which run in Node
    import json
    import sys
    from pathlib import Path

    Path(sys.argv[1]).write_text(json.dumps(body_info()) + "\n", "utf8")
