"""The laws of motion, both ways: read them back from any finished clip, or let runtime/moves.js move by them.

Two things can act on a body in the open: its weight, and the push of the floor on its soles. A clip may also name a
shove it was given. Whatever else a motion needs comes from nowhere. A person sees that as floating, gliding or being
turned by an invisible hand.
"""

import json
import math
import os
import subprocess
from functools import lru_cache

import numpy as np
from scipy.optimize import nnls
from scipy.spatial.transform import Rotation

from . import rig as g
from .body import body_info, contacts, segments
from .format import ROOT

G = 9.81
SPAN = 0.05  # s over which a force is read, short enough to see a landing
NEAR = 0.012  # m above the level of the feet at which a sole point may still push
TRUE = 0.02  # body weights. A solved move that still needs more than this from nowhere is not possible as asked
GRIP = 1.0  # friction the floor may lend. Rubber on a dry floor holds about 1
# The floor pushes up and leans any way its friction allows: eight edges of that cone.
CONE = np.array([[GRIP * math.cos(a), 1.0, GRIP * math.sin(a)] for a in np.arange(8) * np.pi / 4])


def mass_centre(p, D):
    """The mass centre of the whole body in every frame, each limb counted with its own weight."""
    return sum(m * (p[j] + g.mv(D[j], c)) for j, (m, c, _) in segments().items())


@lru_cache(maxsize=1)
def tall():
    """How high the mass centre of the standing body is, in metres."""
    x = np.zeros((1, 207))
    x[:, 6::4] = 1
    p, D = g.unpack(x[:, :3], x[:, 3:])
    return float(mass_centre(p, D)[0, 1] - min((p[j] + g.mv(D[j], np.array(v)))[0, 1] for j, _, v in contacts()))


def need(p, D, dt, gravity=G):
    """Force and twist that move the whole body, for every frame but the first and the last.

    Forces are in body weights. Twists are taken about the mass centre, in body weights times its height in standing.
    The turning of every limb counts, not just the path of the mass centre.
    """
    parts = [(m, j, p[j] + g.mv(D[j], c), inertia) for j, (m, c, inertia) in segments().items()]
    centre = mass_centre(p, D)
    spin = np.zeros((len(centre) - 1, 3))
    for m, j, at, inertia in parts:
        r = at - centre
        spin += m * np.cross(0.5 * (r[1:] + r[:-1]), (r[1:] - r[:-1]) / dt)
        turn = Rotation.from_matrix(D[j][1:] @ g.tr(D[j][:-1])).as_rotvec() / dt
        frame = 0.5 * (D[j][1:] + D[j][:-1])
        spin += m * np.einsum("nij,jk,nlk,nl->ni", frame, inertia, frame, turn)
    push = (centre[2:] - 2 * centre[1:-1] + centre[:-2]) / dt**2 / gravity + [0, 1, 0]
    return push, np.diff(spin, axis=0) / (dt * gravity * tall()), centre


def shoved(track):
    """The shoves a clip was given, for every frame: a force in body weights and the point where it acts, in metres."""
    rows = np.zeros((len(track["poses"]), 6))
    for shove in track.get("shoves") or []:
        part = np.asarray(shove["rows"], float)
        first = shove["from"]
        if type(first) is not int or part.ndim != 2 or part.shape[1] != 6 or not 0 <= first <= len(rows) - len(part) or not np.isfinite(part).all():
            raise ValueError("A shove needs its first frame, and for every frame a force and a point")
        rows[first : first + len(part)] = part
    return rows


@np.errstate(divide="ignore", over="ignore", invalid="ignore")  # false alarms of matrix products on some Macs
def unexplained(p, D, dt, level=0.0, gravity=G, shove=None):
    """Force and twist in every frame that gravity and the floor cannot supply. Zero for a body that only they move.

    The floor may push at every sole point near it, as hard as it likes, but never pull. That is generous to the clip,
    so the rest is the least help it needs. shove: a force and its point in every frame that are known, see shoved().
    """
    push, twist, centre = need(p, D, dt, gravity)
    ask = np.concatenate([push, twist], 1)
    if shove is not None:
        force, at = shove[1:-1, :3], shove[1:-1, 3:]
        ask -= np.concatenate([force, np.cross(at - centre[1:-1], force) / tall()], 1)
    sole = np.stack([p[j] + g.mv(D[j], np.array(v)) for j, _, v in contacts()], 1)
    down = sole[1:-1, :, 1] < level + NEAR
    k = min(len(ask), max(1, round(SPAN / dt)))
    if k > 1:  # over a few frames the floor may push wherever a sole point came near it in any of them
        mean = np.ones(k) / k
        ask = np.stack([np.convolve(v, mean, "same") for v in ask.T], 1)
        down = np.stack([np.convolve(v, np.ones(k), "same") > 0.5 for v in down.T], 1)
    rest = ask.copy()
    for i, touching in enumerate(down):
        if touching.any():
            arm = (sole[i + 1, touching] - centre[i + 1]) / tall()
            ways = np.array([np.r_[d, np.cross(a, d)] for a in arm for d in CONE]).T
            steady = np.vstack([ways, 1e-4 * np.eye(ways.shape[1])])
            rest[i] = ask[i] - ways @ nnls(steady, np.r_[ask[i], np.zeros(ways.shape[1])])[0]
    # Too close to either end to be read. The first and the last frame have no neighbour on one side.
    out = np.full((len(rest) + 2, 2), np.nan)
    inner = slice(k, len(rest) - k)
    out[1:-1][inner] = np.stack([np.linalg.norm(rest[inner, :3], axis=1), np.linalg.norm(rest[inner, 3:], axis=1)], 1)
    return out


def nowhere(p, D, dt, level=0.0, gravity=G, shove=None):
    """The same for a whole clip: the usual force and twist, the most force, and when."""
    return summary(unexplained(p, D, dt, level, gravity, shove), dt)


def summary(rows, dt):
    known = np.flatnonzero(np.isfinite(rows[:, 0]))
    if not len(known):
        return dict(force=0.0, twist=0.0, most=0.0, at=0.0)
    usual = np.sqrt((rows[known] ** 2).mean(0))
    worst = known[np.argmax(rows[known, 0])]
    return dict(force=float(usual[0]), twist=float(usual[1]), most=float(rows[worst, 0]), at=float(worst * dt))


@lru_cache(maxsize=1)
def _body():
    return body_info()


def move(skill=None, settings=None, recipe=None, fps=60, quick=False):
    """Solve one of the built-in skills, a recipe of key poses and floor times, or a list of orders, into a portable clip.

    quick: the body answers orders by reflex. That takes a fraction of a second and is nearly as good.
    """
    packet = dict(mode="physics", fps=fps, body=_body(), skill=skill, settings=settings or {}, recipe=recipe, quick=quick)
    done = subprocess.run(
        [os.environ.get("AJIAN_NODE", "node"), *(str(ROOT / f) for f in ("runtime/render.js", "model/moves.json", "model/gaits.json", "model/reflexes.json"))],
        input=json.dumps(packet, allow_nan=False).encode(),
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        check=False,
    )
    if done.returncode:
        raise ValueError(done.stderr.decode("utf8", "replace").strip() or "The move could not be solved")
    return json.loads(done.stdout)


def parse(pairs):
    """Read height=0.6 travel=-0.3 from the command line."""
    out = {}
    for pair in pairs or ():
        name, sign, value = pair.partition("=")
        try:
            out[name] = float(value)
        except ValueError:
            sign = ""
        if not sign or not name or not math.isfinite(out[name]):
            raise ValueError(f"Write each setting as name=number, not {pair}")
    if len(out) < len(pairs or ()):
        raise ValueError("Give each setting once")
    return out
