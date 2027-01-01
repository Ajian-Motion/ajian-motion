"""Train the reflexes on the lessons of reflex_teacher.js. They never see a recording.

Solving a reaction from scratch takes the solver about thirty steps for each of up to four ways. The reflexes hear how the
body moves, what hit it or what it was told, and the footfalls of one way. They answer at once with what that way will cost
and with every control pose, as the difference from a crude guess: the movement so far fading into the one to come. Two
or three steps of the solver then make it lawful. Everything is seen in a mirror if the left foot would be the next to
land, so there is only one side to learn.

    python learning/reflex_student.py local/reflexes/body.json local/reflexes/one --out local/reflexes/one.json
"""

import argparse
import base64
import json
import time
from pathlib import Path

import numpy as np
import torch
from torch import nn

from moves_student import layout

HEAD, FALLS, CLOCKS = 64, 12, 16
SIDE = [14, 16, 36]      # numbers of the head that change their sign in a mirror: the turns and the shove to the side
FADE = 8                 # control poses over which the crude guess lets go of how the body moved: one step
BEATS = 18               # by how many control poses the next foot can be late


def lessons(folders):
    """All records as arrays, padded to the longest one."""
    found = []
    for folder in folders:
        for f in sorted(Path(folder).glob("*.f32")):
            x, o = np.fromfile(f, np.float32), 0
            while o + HEAD < len(x) and o + int(x[o + 4]) <= len(x):
                found.append(x[o : o + int(x[o + 4])])
                o += int(x[o + 4])
    last = np.array([int(r[23]) for r in found])
    most, n = last.max() + 1, len(found)
    head, falls = np.zeros((n, HEAD), np.float32), np.zeros((n, FALLS, 8), np.float32)
    a, g, s, h = (np.zeros((n, most, k), np.float32) for k in (54, 54, 54, 5))
    for i, r in enumerate(found):
        head[i], falls[i] = r[:HEAD], r[HEAD : HEAD + 8 * FALLS].reshape(FALLS, 8)
        rows = r[HEAD + 8 * FALLS + 2 * CLOCKS :].reshape(last[i] + 1, -1)
        for to, part in ((a, rows[:, :54]), (g, rows[:, 54:108]), (s, rows[:, 108:162]), (h, rows[:, 162:])):
            to[i, : last[i] + 1] = part
            to[i, last[i] + 1 :] = part[-1]
    return dict(head=head, falls=falls, a=a, g=g, s=s, h=h, last=last)


def mirror(d, twin, sign):
    """The next foot to land is the right one. If none will, a shove goes to the right."""
    on, right, there = d["falls"][..., 2], d["falls"][..., 1] > 0, d["falls"][..., 0] > 0
    soon = np.where(there & (on > 0), on, 1e9)
    first = soon.argmin(1)
    lands = soon.min(1) < 1e9
    flip = np.where(lands, ~right[np.arange(len(first)), first], d["head"][:, 16] < 0)
    for k in "ags":
        d[k][flip] = d[k][flip][..., twin] * sign.astype(np.float32)
    d["head"][np.ix_(flip, SIDE)] *= -1
    d["h"][flip, :, 3:] *= -1
    d["falls"][flip, :, 1] = np.where(there[flip], 1 - d["falls"][flip, :, 1], 0)
    return d


def smooth(u):
    return u * u * (3 - 2 * u)


def crude(a, g, path):
    """The movement to come, plus what the body still differs from it, which fades within a step. It knows no more than
    the present, as the movement so far will not go on. The hips travel at a speed that fades in the same way, and their
    path bends with the turn: path is how far its heading still is from the last one."""
    u = ((torch.arange(a.shape[1]) - 3) / FADE).clamp(0, 1)[None, :, None]
    off, rate = (a[:, 3] - g[:, 3])[:, None], ((a[:, 3] - a[:, 2]) - (g[:, 3] - g[:, 2]))[:, None]
    c = g + off * (1 - smooth(u)) + rate * FADE * (u - 2 * u * u + u**3)
    goal, mine, cos, sin = g[:, 1:] - g[:, :-1], (a[:, 3] - a[:, 2])[:, None], path[:, 1:].cos(), path[:, 1:].sin()
    k = smooth(u)[:, 1:, 0]
    c[:, 4:, 0] = ((1 - k) * mine[..., 0] + k * (cos * goal[..., 0] + sin * goal[..., 2]))[:, 3:].cumsum(1)
    c[:, 4:, 2] = ((1 - k) * mine[..., 2] + k * (cos * goal[..., 2] - sin * goal[..., 0]))[:, 3:].cumsum(1)
    c[:, :4] = a[:, :4]
    return c


def describe(d):
    """What the network hears about a way, the crude guess, and where in the walk each control pose is: two steps are
    sixteen poses, and the next foot lands at zero. hear() in reflexes.js does the same."""
    head, falls, a = d["head"], d["falls"], d["a"]
    now = torch.arange(len(a))
    kind = lambda k: nn.functional.one_hot(head[:, k].long(), 3).float()
    col = lambda k, by=1.0: head[:, k : k + 1] * by
    right, there = falls[..., 1] > 0.5, falls[..., 0] > 0.5
    beat = (head[:, 39] - 1) / 3
    feet = []
    row = torch.cat([torch.ones_like(falls[..., :1]), falls[..., 2:].clamp(-48, 48) / 24], -1)
    for side in (True, False):
        order = torch.where(there & (right == side), torch.arange(FALLS), 99).sort(1).values[:, :2]
        for i in order.unbind(1):
            feet.append(torch.where((i < 99)[:, None], row[now, i.clamp(max=FALLS - 1)], 0.0))
    turn, h0 = head[:, 36:37], d["h"][:, 3, 0:1]
    whole = torch.cat([a[:, 3], *((a[:, p] - a[:, p - 1]) / (3 * h0) for p in (3, 2, 1)), a[:, 6] - a[:, 3], a[:, 9] - a[:, 3],
                       kind(9), col(10), col(11), h0 * 50, kind(12), col(13), col(28, 50), turn, turn.cos(), turn.sin(),
                       col(15), col(16), col(17), col(18), col(24, 1 / 24), col(20, 1 / 24), (there & (falls[..., 2] > 0)).sum(1, keepdim=True).float() / 4,
                       nn.functional.one_hot(beat.long().clamp(0, BEATS - 1), BEATS).float(), d["h"][:, 6, 3:4], d["h"][:, 9, 3:4], turn - head[:, 14:15], *feet], 1)
    return whole, crude(a, d["g"], d["h"][..., 4] - turn), (torch.arange(a.shape[1])[None] - 3 - beat[:, None]).long()


def bend(x):
    """A smooth corner that needs no more than a square root."""
    return 0.5 * (x + torch.sqrt(x * x + 1))


class Reflex(nn.Module):
    """Three layers hear about the way. One number is its cost. The poses come as one sheet, mixed from a set of shapes:
    a row for every place in the walk, a column for every freedom, and the pace."""

    def __init__(self, whole, wide, slim, poses, out=55):
        super().__init__()
        self.poses, self.width = poses, out
        self.one, self.two, self.three = nn.Linear(whole, wide), nn.Linear(wide, wide), nn.Linear(wide, wide)
        self.cost, self.mix, self.shapes = nn.Linear(wide, 1), nn.Linear(wide, slim), nn.Linear(slim, poses * out)
        for name, n in (("whole", whole), ("told", out)):
            self.register_buffer(name + "_mean", torch.zeros(n))
            self.register_buffer(name + "_size", torch.ones(n))

    def forward(self, whole, when):
        x = bend(self.one(((whole - self.whole_mean) / self.whole_size).clamp(-6, 6)))
        x = x + bend(self.two(x))
        x = x + bend(self.three(x))
        y = self.shapes(bend(self.mix(x))).reshape(len(x), self.poses, self.width)
        y = y.gather(1, (when + BEATS - 1).clamp(0, self.poses - 1)[..., None].expand(-1, -1, self.width))
        return y * self.told_size + self.told_mean, self.cost(x)[:, 0]


def small(net):
    """The network as a file for reflexes.js: one byte for each weight, and a scale for each row of a layer."""
    sheet = lambda x: x.detach().cpu().numpy().astype("<f4")
    layers, numbers, weights = [], [sheet(getattr(net, k)) for k in ("whole_mean", "whole_size", "told_mean", "told_size")], []
    for name in ("one", "two", "three", "cost", "mix", "shapes"):
        layer = getattr(net, name)
        w = sheet(layer.weight)
        scale = np.abs(w).max(1) / 127
        layers.append([name, *w.shape])
        numbers += [scale.astype("<f4"), sheet(layer.bias)]
        weights.append(np.round(w / scale[:, None]).astype(np.int8))
    pack = lambda parts: base64.b64encode(b"".join(x.tobytes() for x in parts)).decode()
    return dict(version=1, about="Written by learning/reflex_student.py from solved reactions, no recording was used", poses=net.poses, layers=layers, numbers=pack(numbers), weights=pack(weights))


def main():
    ask = argparse.ArgumentParser()
    ask.add_argument("body")
    ask.add_argument("lessons", nargs="+", help="folders")
    ask.add_argument("--out", required=True, help="the .json that the reflexes read")
    ask.add_argument("--wide", type=int, default=768)
    ask.add_argument("--slim", type=int, default=256)
    ask.add_argument("--jolt", type=float, default=2, help="how much a change of the error from pose to pose counts")
    ask.add_argument("--decay", type=float, default=0.2)
    ask.add_argument("--steps", type=int, default=12000)
    ask.add_argument("--batch", type=int, default=512)
    ask.add_argument("--rate", type=float, default=1e-3)
    o = ask.parse_args()
    dev = "mps" if torch.backends.mps.is_available() else "cuda" if torch.cuda.is_available() else "cpu"
    twin, sign, reach = layout(json.loads(Path(o.body).read_text("utf8")))
    d = mirror(lessons(o.lessons), twin, sign)
    n = len(d["last"])
    # Whole sessions are held back, every tenth one.
    session = d["head"][:, 0].astype(int)
    ids = np.unique(session)
    held = torch.tensor(np.isin(session, ids[::10]))
    d = {k: torch.tensor(v) for k, v in d.items()}
    with torch.no_grad():
        parts = [describe({k: v[i : i + 4096] for k, v in d.items()}) for i in range(0, n, 4096)]
    whole, c, when = (torch.cat([p[i] for p in parts]) for i in range(3))
    p = torch.arange(c.shape[1])
    free = ((p[None] >= 4) & (p[None] <= d["last"][:, None])).float()
    told = torch.cat([d["s"] - c, torch.log(d["h"][..., 2:3] / d["h"][..., 1:2])], -1)
    real = d["head"][:, 5]
    fine = (d["head"][:, 6] < 0.03) & (told.abs().amax((1, 2)) < 3)
    train, test = ~held & fine, held
    print(f"{n} ways, {len(ids)} sessions, {int(train.sum())} to learn from, {int(test.sum())} held back, {int((~fine).sum())} unlawful, {whole.shape[1]} numbers in", flush=True)
    # How much worse a way is than the best one of its happening. Nobody asks for the poses of a way that is not taken.
    event = d["head"][:, 0].long() * 100 + d["head"][:, 1].long()
    _, place = event.unique(return_inverse=True)
    worse = real - torch.full((int(place.max()) + 1,), 1e9).scatter_reduce(0, place, real, "amin")[place]
    chosen = worse < 1e-6
    torch.manual_seed(0)
    net = Reflex(whole.shape[1], o.wide, o.slim, c.shape[1] + 14)
    for name, x in (("whole", whole[train]), ("told", told[free.bool() & train[:, None]])):
        getattr(net, name + "_mean").copy_(x.mean(0))
        getattr(net, name + "_size").copy_(x.std(0).clamp(min=1e-3))
    net.to(dev)
    weight = torch.tensor(np.append(reach, 0.3), dtype=torch.float32)
    weight[:3] = 1
    weight = weight.to(dev)
    slow = {k: v.detach().clone() for k, v in net.state_dict().items()}
    pick = train.nonzero()[:, 0]
    whole_, told_, free_, cost_, matter_, when_ = (x.to(dev) for x in (whole, told, free, torch.asinh(real / 2), (-worse / 3).exp() + 0.05, when))
    opt = torch.optim.AdamW(net.parameters(), lr=o.rate, weight_decay=o.decay)
    rng, start = np.random.default_rng(0), time.time()
    for step in range(o.steps):
        for group in opt.param_groups:
            group["lr"] = o.rate * min(1, step / 200) * (0.5 + 0.5 * np.cos(np.pi * step / o.steps)) + 1e-6
        i = pick[torch.tensor(rng.integers(0, len(pick), o.batch))].to(dev)
        y, e = net(whole_[i], when_[i])
        far = (y - told_[i]) * weight * (free_[i] * matter_[i][:, None].sqrt())[..., None]
        jolt = (far[:, 1:] - far[:, :-1]) * (free_[i][:, 1:] * free_[i][:, :-1])[..., None]
        loss = ((far**2).sum((1, 2)).mean() + o.jolt * (jolt**2).sum((1, 2)).mean()) / 20 + 0.02 * nn.functional.huber_loss(e, cost_[i])
        opt.zero_grad()
        loss.backward()
        nn.utils.clip_grad_norm_(net.parameters(), 1.0)
        opt.step()
        with torch.no_grad():
            for k, v in net.state_dict().items():
                slow[k].lerp_(v, 1 - min(0.999, (step + 1) / (step + 21)))
        if step % 1000 == 999:
            print(f"  step {step + 1} loss {loss.item():.4f} {time.time() - start:.0f} s", flush=True)
    net.load_state_dict(slow)
    net.eval()

    def answers(mask):
        with torch.no_grad():
            found = [net(whole_[i.to(dev)], when_[i.to(dev)]) for i in mask.nonzero()[:, 0].split(1024)]
        return (torch.cat([f[k].cpu() for f in found]) for k in (0, 1))

    groups = {"hips place": [0, 1, 2], "hips turn": [3, 4, 5], "trunk": list(range(6, 12)), "head": list(range(12, 18)), "arms": list(range(18, 38)), "legs": list(range(38, 54)), "pace": [54]}
    shoved, rest = d["head"][:, 15] > 0, d["head"][:, 11] > 0
    for name, mask in {"learnt": train & (torch.rand(n) < 0.2), "held back": test & fine, "held back, shoved while walking or running": test & fine & shoved & ~rest,
                       "held back, shoved at rest": test & fine & shoved & rest, "held back, an order": test & fine & ~shoved}.items():
        mask = mask & chosen
        if mask.any():
            y, _ = answers(mask)
            on = free[mask].bool()
            err, size = (y - told[mask])[on], told[mask][on]
            print(f"{name}, {int(mask.sum())} ways: " + ", ".join(f"{k} {err[:, v].pow(2).mean().sqrt():.4f} of {size[:, v].pow(2).mean().sqrt():.3f}" for k, v in groups.items()))
    # Does it pick the right way? What is lost by believing it, in the solver's own cost.
    _, guess = answers(test)
    table = {}
    for key, r, e in zip(event[test].tolist(), real[test].tolist(), guess.tolist()):
        table.setdefault(key, []).append((r, e))
    lost = np.array([min(w, key=lambda r: r[1])[0] - min(r[0] for r in w) for w in table.values() if len(w) > 1])
    print(f"ways: {len(lost)} choices, right {np.mean(lost < 1e-6):.0%}, lost on average {lost.mean():.3f}, 9 of 10 below {np.quantile(lost, 0.9):.3f}, 99 of 100 below {np.quantile(lost, 0.99):.3f}")
    Path(o.out).write_text(json.dumps(small(net)) + "\n", "utf8")
    print(f"{sum(p.numel() for p in net.parameters())} weights, {o.steps} steps, wrote {o.out}")


if __name__ == "__main__":
    main()
