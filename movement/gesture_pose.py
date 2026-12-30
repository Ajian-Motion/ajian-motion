"""Apply conversational hand targets to Ajian's open rig."""
import warnings

import numpy as np

from . import rig as g
from .conversational_hands import plan, sample


def plan_scene(events):
    """Reserve authored arms before assigning gestures, regardless of list order."""
    cues, occupied = [], []
    for event in events:
        kind = event['kind']
        if kind == 'gesture':
            cues.append(event)
            continue
        if kind in ('arm', 'wave'):
            side = event['side']
        elif kind == 'rotate' and event['joint'] in (6, 7, 8, 9, 32, 33, 34, 35):
            side = 'left' if event['joint'] < 32 else 'right'
        else:
            continue
        occupied.append((side, event['at'], event['at'] + event['duration']))
    return plan(cues, reserved=occupied)


def _digits(world, wrist, sign, target, weight, stress):
    """Blend each joint in its parent's frame so the palm carries every digit."""
    local = {}
    for j in range(wrist+1, wrist+16):
        local[j] = g.tr(world[g.par[j]]) @ world[j]
    for finger, curl in enumerate(target['curl']):
        first = wrist + 1 + 3*finger
        fan = (finger-1.5)*5*target['spread']
        # Preserve an extended index even when the point carries an accent.
        bend = curl*(1 + .12*stress)
        for k, angle in enumerate((36*bend, 76*bend, 42*bend)):
            local[first+k] = g.blend(local[first+k], g.turn(fan if k == 0 else 0, 0, -sign*angle), weight)
    grip = sum(target['curl'])/4
    for k, angle in enumerate((12 + 22*grip, 6 + 18*grip, 5 + 14*grip)):
        j = wrist + 13 + k
        thumb = g.turn((12 - 8*grip) if k == 0 else 0, -sign*angle, -sign*grip*12)
        local[j] = g.blend(local[j], thumb, weight)
    return local


def apply(events, times, rotations):
    """Update joint-indexed world rotations and mark the affected frames."""
    touched = np.zeros((len(times), len(g.par)), dtype=bool)
    for cue in plan_scene(events):
        if cue['choice'] == 'blocked':
            warnings.warn(f"Gesture at {cue['at']} s blocked: {cue['reason']}", stacklevel=2)
        if not cue['hands']:
            continue
        ix = np.flatnonzero((times > cue['at']) & (times < cue['until']))
        if not len(ix):
            continue
        samples = [sample(cue, t) for t in times[ix]]
        for side, target in cue['hands'].items():
            sign, w = (-1, 9) if side == 'left' else (1, 35)
            weights = {key: np.array([row[side][key] for row in samples])
                       for key in ('upper', 'lower', 'wrist', 'digits', 'stress')}
            world = {j: rotations[j][ix] for j in range(w-2, w+16)}
            local = _digits(world, w, sign, target, weights['digits'], weights['stress'])
            # Define palm orientation from the rig's metacarpals. Share roll
            # with the forearm and interpolate wrist bend in the forearm frame.
            fingers = sum(g.vec(w+i) for i in (1, 4, 7, 10))
            inward = sign*np.cross(fingers, g.vec(w+1)-g.vec(w+10))
            lower = np.array([row[side]['target']['lower'] for row in samples])
            palm = np.array([row[side]['target']['palm'] for row in samples])
            fore = g.swing(g.vec(w), inward, lower, palm)
            hand = g.swing(fingers, inward, lower, palm)
            upper = world[w-2]
            aim = g.align(g.mv(upper, g.vec(w-1)), target['upper']) @ upper
            world[w-2] = g.blend(upper, aim, weights['upper'])
            rest = g.tr(world[w-1]) @ world[w]
            world[w-1] = g.blend(world[w-1], fore, weights['lower'])
            world[w] = world[w-1] @ g.blend(rest, g.tr(fore) @ hand, weights['wrist'])
            for j, rotation in local.items():
                world[j] = world[g.par[j]] @ rotation
            for j, rotation in world.items():
                rotations[j][ix] = rotation
                touched[ix, j] = True
    return touched[:, g.ids]


def overlay(track, events):
    """Sample gestures at output frame rate, independent of the body key grid."""
    from .format import rows

    poses = np.asarray(track['poses'], dtype=float)
    times = np.linspace(0, track['duration'], len(poses))
    local = poses[:, 3:].reshape(len(poses), len(g.ids), 4)
    _, world = g.unpack(poses[:, :3], local)
    touched = apply(events, times, world)
    if not touched.any():
        return track
    # Keep the reconstructed body, reserved arms and frames outside each cue.
    local[touched] = g.pack(world, len(poses))[touched]
    dots = g.dot(local[1:], local[:-1])
    affected = touched[1:] | touched[:-1]
    if np.any(np.abs(dots[affected]) < np.cos(15*g.rad)):
        raise ValueError('joint turns too quickly, lengthen affected event')
    local[1:] *= np.where(dots < 0, -1, 1).cumprod(0)[:, :, None]
    return dict(track, poses=rows(poses))
