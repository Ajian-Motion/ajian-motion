"""Train one small expert per skill on the lessons of moves_teacher.js. It never sees a recording.

An expert hears the settings, the flight time and the six habits. It answers with the whole movement: 54 numbers at
61 moments, first the place of the mass centre and then the pose around it. Its last layer is a fixed set of movement
shapes found in the lessons, the layers before it learn how to mix them. Part of the lessons is held back and written to
--exam together with two simple rivals, the nearest known move and a quadratic fit, so that moves_exam.js can tell
whether the network earns its place.

    python learning/moves_student.py local/moves/body.json local/moves/1 --out local/moves/1.json
"""

import argparse
import base64
import json
from pathlib import Path

import numpy as np
import torch
from torch import nn

SKILLS = ("jump", "backflip", "frontflip", "sideflip", "spin")
SIDED = {"backflip": 3, "spin": 1, "sideflip": 1}  # which input is the turn, twist or travel to one side


def layout(body):
    """For every one of the 54 freedoms: its twin in a mirror, the sign it takes there, and how far it reaches."""
    first = np.cumsum([0, *body["freedom"]])
    names, parent, offset = body["names"], body["parent"], np.array(body["offset"])
    reach = np.full(len(names), 0.09)
    for j in range(len(names) - 1, 0, -1):
        reach[parent[j]] = max(reach[parent[j]], reach[j] + np.linalg.norm(offset[j]))
    twin, sign, weight = np.zeros(54, int), np.ones(54), np.ones(54)
    for j, name in enumerate(names):
        other = name.replace("left", "right") if name.startswith("left") else name.replace("right", "left")
        o = names.index(other)
        for k in range(body["freedom"][j]):
            turn = k if j else k - 3
            twin[first[j] + k] = first[o] + k
            sign[first[j] + k] = (1 if k else -1) if turn < 0 else (-1 if turn else 1)
            weight[first[j] + k] = 1 if turn < 0 else reach[j]
    return twin, sign, weight


def lessons(folders, skill):
    x, y = [], []
    for folder in folders:
        for f in sorted(Path(folder).glob(f"{skill}-*.json")):
            data = json.loads(f.read_text("utf8"))
            for one in data["lessons"]:
                x.append(one["x"])
                y.append(np.frombuffer(base64.b64decode(one["y"]), np.float32))
    return np.array(x), np.array(y, float)


class Expert(nn.Module):
    def __init__(self, inputs, shapes, width):
        super().__init__()
        self.first = nn.Linear(inputs, width)
        self.second = nn.Linear(width, width)
        self.third = nn.Linear(width, shapes)
        self.plain = nn.Linear(inputs, shapes)
        nn.init.zeros_(self.third.weight)
        nn.init.zeros_(self.third.bias)

    def forward(self, x):
        a = nn.functional.silu(self.first(x))
        return self.third(a + nn.functional.silu(self.second(a))) + self.plain(x)


def quadratic(x):
    i, j = np.triu_indices(x.shape[1])
    return np.concatenate([np.ones((len(x), 1)), x, x[:, i] * x[:, j]], 1)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("body", type=Path)
    p.add_argument("lessons", type=Path, nargs="+")
    p.add_argument("--out", type=Path, required=True)
    p.add_argument("--exam", type=Path)
    p.add_argument("--shapes", type=int, default=40)
    p.add_argument("--width", type=int, default=64)
    p.add_argument("--steps", type=int, default=600)
    p.add_argument("--decay", type=float, default=0.3, help="How strongly the weights are held back")
    p.add_argument("--noise", type=float, default=0.1, help="Blur of the settings during practice")
    p.add_argument("--held", type=float, default=0.15, help="Share of the lessons kept for the exam")
    p.add_argument("--first", type=int, help="Use only so many lessons, to see how much practice matters")
    args = p.parse_args()
    twin, sign, weight = layout(json.loads(args.body.read_text("utf8")))
    tables, blob, exam = [], [], {}

    def keep(name, values):
        v = np.asarray(values, float).ravel()
        scale = max(np.abs(v).max(), 1e-9) / 32767
        tables.append([name, int(sum(map(len, blob))), len(v), float(f"{scale:.8g}")])
        blob.append(np.round(v / scale).astype("<i2"))

    for skill in SKILLS:
        x, y = lessons(args.lessons, skill)
        if not len(x):
            continue
        rng = np.random.default_rng(1)
        order = rng.permutation(len(x))
        test, train = order[: int(args.held * len(x))], order[int(args.held * len(x)) :]
        if args.first:
            train = train[: args.first]
        X, Y = x[train], y[train]
        # Moves without a side count twice, once in the mirror.
        flat = np.ones(len(X), bool) if skill not in SIDED else X[:, SIDED[skill]] < -0.999
        frames = Y[flat].reshape(-1, 61, 54)
        Xm = X[flat].copy()
        Xm[:, -6:] *= -1
        X = np.concatenate([X, Xm])
        Y = np.concatenate([Y, (frames[:, :, twin] * sign).reshape(-1, 61 * 54)])
        w = np.tile(weight, 61)
        mean = Y.mean(0)
        _, s, V = np.linalg.svd((Y - mean) * w, full_matrices=False)
        r = min(args.shapes, len(X) - 1)
        shapes, size = V[:r], s[:r] / np.sqrt(len(X))
        Z = ((Y - mean) * w) @ shapes.T / size
        torch.manual_seed(1)
        net = Expert(X.shape[1], r, args.width)
        a, b, share = (torch.tensor(v, dtype=torch.float32) for v in (X, Z, size / size[0]))
        opt = torch.optim.AdamW(net.parameters(), lr=4e-3, weight_decay=args.decay)
        plan = torch.optim.lr_scheduler.CosineAnnealingLR(opt, args.steps)
        for _ in range(args.steps):
            opt.zero_grad()
            (((net(a + args.noise * torch.randn_like(a)) - b) * share) ** 2).sum(1).mean().backward()
            opt.step()
            plan.step()
        with torch.no_grad():
            answer = net(torch.tensor(x[test], dtype=torch.float32)).numpy() * size @ shapes / w + mean
        fit = np.linalg.solve(quadratic(X).T @ quadratic(X) + 1e-2 * np.eye(quadratic(X).shape[1]), quadratic(X).T @ Z)
        curve = quadratic(x[test]) @ fit * size @ shapes / w + mean
        far = ((x[test][:, None] - X[None]) ** 2 * np.r_[np.ones(x.shape[1] - 6), np.full(6, 0.15)]).sum(2)
        near = Y[far.argmin(1)]
        off = lambda g: 100 * np.sqrt((((g - y[test]) * w) ** 2).mean())
        print(f"{skill:10s} {len(train)} lessons, {len(test)} held back | error network {off(answer):.2f} quadratic {off(curve):.2f} nearest {off(near):.2f} always the average {off(np.broadcast_to(mean, y[test].shape)):.2f} (cm) | {r} shapes leave {off(((y[test] - mean) * w) @ shapes.T @ shapes / w + mean):.2f}")
        exam[skill] = dict(x=x[test].tolist(), truth=np.round(y[test], 5).tolist(), quadratic=np.round(curve, 5).tolist(), nearest=np.round(near, 5).tolist())
        for name, layer in net.named_children():
            scale = size if name in ("third", "plain") else None
            W, B = layer.weight.detach().numpy(), layer.bias.detach().numpy()
            keep(f"{skill}.{name}.weight", W if scale is None else W * scale[:, None])
            keep(f"{skill}.{name}.bias", B if scale is None else B * scale)
        keep(f"{skill}.last.weight", shapes / w)
        keep(f"{skill}.last.bias", mean)
    data = np.concatenate(blob)
    args.out.write_text(json.dumps(dict(format=1, names=tables, count=len(data), weights=base64.b64encode(data.tobytes()).decode()), separators=(",", ":")) + "\n", "utf8")
    print("wrote", args.out, f"{args.out.stat().st_size / 1e6:.2f} MB, {len(data)} numbers")
    if args.exam:
        args.exam.write_text(json.dumps(exam, separators=(",", ":")), "utf8")


if __name__ == "__main__":
    main()
