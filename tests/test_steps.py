"""The body that chooses its own steps: orders to stand, walk, run, turn and be shoved."""

import json
import os
import subprocess
import sys
import unittest
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from movement import physics
from movement import rig as g
from movement.body import body_info
from movement.check import measure
from movement.format import read

FPS = 60


def joints(clip):
    x = np.array(clip["poses"])
    return g.unpack(x[:, :3], x[:, 3:])


def node(check):
    run = [os.environ.get("AJIAN_NODE", "node"), str(ROOT / "tests/steps.js"), *check.split()]
    return json.loads(subprocess.run(run, input=json.dumps(body_info()).encode(), stdout=subprocess.PIPE, check=True).stdout)


class Solver(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        names = ("slopes", "gaits", "twins", "memory", "dropped", "restless air", "restless floor", "restless off", "turning", "interrupted", "ways", "orders")
        with ThreadPoolExecutor(min(6, os.cpu_count() or 1)) as pool:
            cls.found = dict(zip(names, pool.map(node, names)))

    def test_slopes(self):
        for case, worst in self.found["slopes"].items():
            with self.subTest(case):
                self.assertLess(worst["poses"], 1e-5)
                self.assertLess(worst["clocks"], 1e-5)

    def test_gaits(self):
        paces = {}
        for m in self.found["gaits"]:
            with self.subTest(m["kind"], speed=m["speed"]):
                self.assertLess(m["rough"], 0.05)
                self.assertLess(m["force"], 0.005)
                self.assertLess(m["twist"], 0.005)
                self.assertAlmostEqual(m["front"], m["speed"], places=9)
                self.assertAlmostEqual(m["side"], 0, places=9)
                self.assertLess(m["repeats"], 1e-9)
                paces.setdefault(m["kind"], []).append(m["pace"])
        # At these speeds, whoever goes faster takes more steps a minute.
        for kind in ("walk", "run"):
            self.assertEqual(paces[kind], sorted(paces[kind]), kind)

    def test_twins(self):
        right, left = self.found["twins"]["cost"]
        self.assertAlmostEqual(left / right, 1, places=6)
        right, left = self.found["twins"]["names"]
        self.assertEqual([name.replace("right", "left") for name in right], left)

    def test_memory(self):
        m = self.found["memory"]
        self.assertGreater(m["first"], 1)
        self.assertEqual(m["again"], 0)
        self.assertTrue(m["same"])
        self.assertGreater(m["second"], 1)
        self.assertLessEqual(m["second"], 4)
        self.assertEqual(m["before"], 0)
        self.assertTrue(m["cheapest"])
        self.assertAlmostEqual(m["at"][1], m["wanted"], delta=0.05)

    def test_dropped(self):
        self.assertTrue(self.found["dropped"]["same"])
        self.assertLess(self.found["dropped"]["rest"], 0.7)

    def test_restless(self):
        for name in ("air", "floor", "off"):
            with self.subTest(name):
                c = self.found["restless " + name]
                self.assertAlmostEqual(c["after"], c["wait"], delta=0.05)
                self.assertTrue(c["same"])
                self.assertLess(c["force"], 0.01)
        self.assertIn("stands after", self.found["restless air"]["way"])
        self.assertIn("foot first", self.found["restless floor"]["way"])

    def test_turning(self):
        for m in self.found["turning"]:
            self.assertLess(m["jump"], 2 * m["calm"])
            self.assertAlmostEqual(m["end"], 2, places=9)

    def test_interrupted(self):
        m = self.found["interrupted"]
        self.assertAlmostEqual(m["whole"], 0.5, places=9)
        self.assertGreater(m["rest"], 0.1)
        for now, due in ((m["kept"], m["rest"]), (m["added"], m["rest"] + 0.3), (m["felt"], m["rest"])):
            self.assertAlmostEqual(now, due, places=6)
        self.assertIsNone(m["later"])
        self.assertLess(max(m["force"]), 0.01)

    def test_ways(self):
        self.assertEqual(self.found["ways"]["most"], 4)

    def test_orders(self):
        self.assertEqual(self.found["orders"]["wrong"], [])
        self.assertEqual(self.found["orders"]["taken"], "")
        shove = {"front": 1}
        self.assertEqual(
            self.found["orders"]["cuts"],
            [
                [{"stand": 1, "seconds": 0.4}, {"shove": shove, "stand": 0.8}],
                [{"stand": 1}, {"run": 3, "seconds": 1.25}, {"shove": shove, "steps": 6}],
                [{"stand": 1}, {"run": 3, "steps": 4}, {"steps": 2}, {"stand": 0.5, "seconds": 0.5}, {"shove": shove, "stand": 0.8}],
            ],
        )


class Journeys(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.catalog = [e for e in read(ROOT / "examples/index.json") if e["number"] >= 44]
        with ThreadPoolExecutor(3) as pool:
            cls.clips = dict(zip((e["id"] for e in cls.catalog), pool.map(cls.solve, cls.catalog)))

    @staticmethod
    def solve(entry):
        if "move" in entry:
            return physics.move(recipe=read(ROOT / entry["move"]))
        return physics.move(entry["skill"], entry["settings"])

    def test_examples(self):
        self.assertEqual([e["number"] for e in self.catalog], list(range(44, 50)))
        for entry in self.catalog:
            clip, saved = self.clips[entry["id"]], read(ROOT / entry["path"])
            with self.subTest(entry["id"]):
                self.assertAlmostEqual(entry["seconds"], saved["duration"], places=5)
                for one in (clip, saved):
                    self.assertEqual(len(one["poses"]), round(one["duration"] * FPS) + 1)
                    self.assertEqual(len(one["floor"]), len(one["poses"]))
                    self.assertLess(one["move"]["nowhere"]["force"], physics.TRUE)
                    m = measure(one)
                    self.assertEqual(m["found"], [])
                    self.assertLess(m["nowhere"]["force"], 0.01)
                    self.assertLess(m["nowhere"]["twist"], 0.01)
                    self.press(one)
                    for chosen in one["move"]["chose"]:
                        costs = [cost for _, cost in chosen["tried"]]
                        self.assertEqual(costs, sorted(costs))
                        self.assertEqual(chosen["way"], chosen["tried"][0][0])
                p, q = (joints(one)[0] for one in (clip, saved))
                self.assertLess(np.mean([np.linalg.norm(p[j] - q[j], axis=1) for j in p]), 0.05)

    def press(self, clip):
        """The floor and the shove, as the file gives them, must move the body, from inside the soles and the chest."""
        p, D = joints(clip)
        floor, shove = np.array(clip["floor"]).reshape(-1, 2, 6), physics.shoved(clip)
        push = physics.need(p, D, 1 / FPS)[0] - shove[1:-1, :3]
        self.assertLess(np.sqrt(np.mean((floor[1:-1, :, :3].sum(1) - push) ** 2)), 0.02)
        for foot, side in enumerate(("left", "right")):
            sole = np.stack([p[j] + g.mv(D[j], np.array(v)) for j, _, v in physics.contacts() if g.labels[j].startswith(side)], 1)
            down = floor[:, foot, 1] > 0.01
            where = floor[down, foot, 3:]
            self.assertTrue((where >= sole[down].min(1) - 1e-3).all() and (where <= sole[down].max(1) + 1e-3).all())
        hit = shove[:, :3].any(1)
        self.assertTrue((np.linalg.norm(shove[hit, 3:] - p[3][hit], axis=1) < 0.12).all())

    def test_shove(self):
        # A shove of so many metres a second is exactly that, however the body moves meanwhile.
        for name in ("shove", "shove-side", "shove-run"):
            clip, wanted = self.clips[name], next(e for e in self.catalog if e["id"] == name)["settings"]
            total = physics.shoved(clip)[:, :3].sum(0) / FPS * physics.G
            with self.subTest(name):
                self.assertAlmostEqual(np.linalg.norm(total), wanted["strength"], delta=0.03 * wanted["strength"])
                self.assertAlmostEqual(np.degrees(np.arctan2(total[0], total[2])), wanted["direction"], delta=1)
                # A checker that is not told about it finds a force from nowhere, and nothing else to blame.
                blind = measure({k: v for k, v in clip.items() if k != "shoves"})
                self.assertGreater(blind["nowhere"]["most"], 0.3)
                self.assertGreater(blind["nowhere"]["most"], 10 * measure(clip)["nowhere"]["most"])
                self.assertEqual(len(measure(clip)["shoves"]), 1)

    def test_obeys(self):
        # Both arms and both legs tell which way it faces.
        def facing(clip, rows):
            p, _ = joints(clip)
            right = sum((p[a] - p[b])[rows].mean(0) for a, b in ((33, 7), (83, 69)))
            return np.degrees(np.arctan2(-right[2], right[0]))

        turned = self.clips["walk-turn"]
        self.assertAlmostEqual(facing(turned, slice(-20, None)), 120, delta=3)
        for name in ("walk-turn", "run-stop", "errand", "shove-side"):
            with self.subTest(name):
                centre = physics.mass_centre(*joints(self.clips[name]))
                self.assertLess(np.linalg.norm(centre[-1] - centre[-10]), 0.02)  # it came to rest
        # Six steps of running at 3.4 m/s, the last of them long before it slows down.
        run = physics.mass_centre(*joints(self.clips["run-stop"]))
        speed = np.linalg.norm(run[24:, [0, 2]] - run[:-24, [0, 2]], axis=1) / 0.4
        self.assertAlmostEqual(speed.max(), 3.4, delta=0.15)

    def test_threads(self):
        # Alone or with helpers, the answer is the same to the last digit.
        entry = next(e for e in self.catalog if e["id"] == "shove")
        packet = json.dumps(dict(mode="physics", fps=FPS, body=body_info(), skill=entry["skill"], settings=entry["settings"]))
        run = [os.environ.get("AJIAN_NODE", "node"), *(str(ROOT / f) for f in ("runtime/render.js", "model/moves.json", "model/gaits.json"))]
        ways = [subprocess.run(run, input=packet.encode(), stdout=subprocess.PIPE, check=True, env={**os.environ, "AJIAN_THREADS": n}).stdout for n in ("1", "3")]
        self.assertEqual(*ways)

    def test_bad_shoves(self):
        clip = self.clips["shove"]
        rows = clip["shoves"][0]["rows"]
        for wrong in ([{"from": 1e6, "rows": rows}], [{"from": 0.5, "rows": rows}], [{"from": 0, "rows": [[1, 2]]}], [{"from": 0, "rows": [[float("nan")] * 6]}]):
            with self.subTest(str(wrong)[:40]), self.assertRaises(ValueError):
                physics.shoved({**clip, "shoves": wrong})


if __name__ == "__main__":
    unittest.main()
