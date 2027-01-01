"""The physics solver, its experts, and the measure of force from nowhere."""

import io
import json
import os
import subprocess
import sys
import tempfile
import unittest
from concurrent.futures import ThreadPoolExecutor
from contextlib import redirect_stdout
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import build_viewer
from movement import physics
from movement import rig as g
from movement.body import body_info
from movement.check import measure
from movement.format import read

G = 9.81
FPS = 60


def rows(count, height=0.91):
    """The rest pose, standing still."""
    x = np.zeros((count, 207))
    x[:, 1] = height
    x[:, 6::4] = 1
    return x


def joints(x):
    return g.unpack(x[:, :3], x[:, 3:])


def nowhere(x):
    return physics.nowhere(*joints(x), 1 / FPS)


class Laws(unittest.TestCase):
    """Clips whose answer is known without the solver."""

    def test_body(self):
        body = body_info()
        self.assertAlmostEqual(sum(s["mass"] for s in body["segments"]), 1.0, places=7)
        for name, strength, freedom in zip(body["names"], body["strength"], body["freedom"]):
            self.assertTrue(strength > 0 or name == "hips", name)
            self.assertIn(freedom, (1, 3, 6))

    def test_standing(self):
        m = nowhere(rows(61))
        self.assertLess(m["force"], 1e-3)
        self.assertLess(m["twist"], 2e-2)

    def test_hovering(self):
        # Nothing holds a body that rests in the air, so its whole weight comes from nowhere.
        self.assertAlmostEqual(nowhere(rows(61, 1.6))["force"], 1.0, places=3)

    def thrown(self, pull, brake=0.0):
        """The rest pose thrown up while it turns over forward about its mass centre."""
        t = np.arange(49) / FPS
        x = rows(len(t))
        still = physics.need(*joints(rows(3)), 1 / FPS)[2][0]
        turn = Rotation.from_rotvec(np.outer(5 * t - 0.5 * brake * t**2, [1, 0, 0]))
        rise = np.stack([0.4 * t, 1.2 + 3.6 * t - 0.5 * pull * G * t**2, 0.9 * t], 1)
        x[:, :3] = rise - turn.apply(still - rows(1)[0, :3])
        x[:, 3:7] = turn.as_quat()
        return nowhere(x)

    def test_free_fall(self):
        m = self.thrown(1.0)
        self.assertLess(m["force"], 2e-3)
        self.assertLess(m["twist"], 2e-3)
        self.assertAlmostEqual(self.thrown(1.3)["force"], 0.3, places=2)
        # The path of the mass centre is right in both, but nothing in the air can slow the turning of a stiff body.
        slowed = self.thrown(1.0, brake=4.0)
        self.assertLess(slowed["force"], 2e-3)
        self.assertGreater(slowed["twist"], 0.02)

    def test_level(self):
        # The floor may lie anywhere.
        clip = read(ROOT / "examples/sit.json")
        here = measure(clip)["nowhere"]
        for row in clip["poses"]:
            row[1] += 2
        there = measure(clip)["nowhere"]
        for part in ("force", "twist"):
            self.assertAlmostEqual(here[part], there[part], places=3)

    def test_leaning(self):
        # A stiff body stands on flat feet and leans until its mass centre is some centimetres beyond the toes.
        x = rows(61)
        p, D = joints(x)
        ankle = 0.5 * (p[71][0] + p[85][0])
        toes = max((p[j] + g.mv(D[j], np.array(v)))[0, 2] for j, _, v in physics.contacts())
        centre = physics.mass_centre(p, D)[0]
        for beyond, falls in ((-0.02, False), (0.06, True), (0.09, True)):
            lean = Rotation.from_rotvec([np.arcsin((toes + beyond - centre[2]) / (centre[1] - ankle[1])), 0, 0])
            y = x.copy()
            y[:, :3] = ankle + lean.apply(x[0, :3] - ankle)
            y[:, 3:7] = lean.as_quat()
            for foot in (71, 85):
                k = 3 + 4 * list(g.ids).index(foot)
                y[:, k : k + 4] = lean.inv().as_quat()
            found = [f["kind"] for f in measure(dict(duration=1.0, poses=y.tolist()))["found"]]
            with self.subTest(beyond):
                self.assertEqual("balance" in found, falls)


class Moves(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.catalog = [e for e in read(ROOT / "examples/index.json") if 36 <= e["number"] < 44]

    def test_solver(self):
        done = subprocess.run(
            [os.environ.get("AJIAN_NODE", "node"), str(ROOT / "tests/physics.js")],
            input=json.dumps(body_info()).encode(),
            stdout=subprocess.PIPE,
            check=True,
        )
        found = json.loads(done.stdout)
        self.assertLess(max(found["slopes"]), 5e-6)
        self.assertEqual(set(found["starts"]), {"jump", "backflip", "frontflip", "sideflip", "spin"})
        for skill, start in found["starts"].items():
            self.assertLess(start["expert"], 0.25 * start["written"], skill)
            self.assertLess(start["falls"], 1e-5, skill)
        self.assertLess(found["twins"], 1e-6)
        self.assertLess(max(found["lessons"]), 0.015)
        self.assertGreater(found["lost"], physics.TRUE)
        self.assertLess(found["found"], physics.TRUE)
        self.assertEqual(found["taken"], "")
        self.assertEqual(found["refused"], [])
        self.assertTrue(all(g.labels[g.ids[i]].startswith("right") for i in found["fists"]))
        self.assertEqual(len(found["fists"]), 15)

    def solve(self, entry):
        if "move" in entry:
            return physics.move(recipe=read(ROOT / entry["move"]))
        return physics.move(entry["skill"], entry["settings"])

    def press(self, clip):
        """The file says how the floor pushed. That push must move the body, from inside the soles."""
        p, D = joints(np.array(clip["poses"]))
        floor = np.array(clip["floor"]).reshape(-1, 2, 6)
        push = physics.need(p, D, 1 / FPS, clip["move"]["gravity"])[0]
        self.assertLess(np.sqrt(np.mean((floor[1:-1, :, :3].sum(1) - push) ** 2)), 0.02)
        for foot, side in enumerate(("left", "right")):
            sole = np.stack([p[j] + g.mv(D[j], np.array(v)) for j, name, v in physics.contacts() if g.labels[j].startswith(side)], 1)
            down = floor[:, foot, 1] > 0.01
            where = floor[down, foot, 3:]
            self.assertTrue((where >= sole[down].min(1) - 1e-3).all() and (where <= sole[down].max(1) + 1e-3).all())

    def test_examples(self):
        self.assertEqual([e["solver"] for e in self.catalog], ["physics"] * 8)
        with ThreadPoolExecutor(4) as pool:
            clips = list(pool.map(self.solve, self.catalog))
        for entry, clip in zip(self.catalog, clips):
            with self.subTest(entry["id"]):
                saved = read(ROOT / entry["path"])
                self.assertEqual(measure(saved)["found"], [])
                for one in (clip, saved):
                    x = np.array(one["poses"])
                    self.assertEqual(x.shape, (round(one["duration"] * FPS) + 1, 207))
                    self.assertEqual(len(one["floor"]), len(x))
                    self.assertLess(one["move"]["nowhere"]["force"], physics.TRUE)
                    m = measure(one)
                    self.assertLess(m["nowhere"]["force"], 0.01)
                    self.assertLess(m["nowhere"]["twist"], 0.01)
                    self.assertEqual(m["flights"], 1)
                    self.assertAlmostEqual(m["flight"], 1.0, delta=0.01)
                    self.assertLess(m["fall"], 1.05)
                    self.press(one)
                # The same version of Node repeats a clip exactly. Another may differ in the last digit of a sine
                # and stop a step sooner or later.
                p, q = (joints(np.array(one["poses"]))[0] for one in (clip, saved))
                self.assertLess(np.mean([np.linalg.norm(p[j] - q[j], axis=1) for j in p]), 0.05)

    def test_other_worlds(self):
        clip = physics.move("jump", dict(height=0.3, gravity=3.71, seed=9))
        self.assertEqual(clip["move"]["gravity"], 3.71)
        m = measure(clip)
        self.assertLess(m["nowhere"]["force"], 0.01)
        self.assertAlmostEqual(m["flight"], 1.0, delta=0.02)

    def test_settings(self):
        self.assertEqual(physics.parse(["height=0.6", "travel=-0.3"]), dict(height=0.6, travel=-0.3))
        for wrong in (["height"], ["height="], ["=3"], ["height=nan"], ["height=1", "height=1"], ["height=1", "height=2"]):
            with self.subTest(wrong), self.assertRaises(ValueError):
                physics.parse(wrong)
        for skill, settings in (("backflip", dict(height=2)), ("backflip", dict(hight=0.5)), ("cartwheel", {})):
            with self.subTest(skill), self.assertRaises(ValueError):
                physics.move(skill, settings)


class Page(unittest.TestCase):
    def test_panel(self):
        """What the sliders of the viewer do, without a browser."""
        with tempfile.TemporaryDirectory() as folder, redirect_stdout(io.StringIO()):
            page = Path(folder) / "index.html"
            build_viewer.main(page)
            run = [os.environ.get("AJIAN_NODE", "node"), str(ROOT / "tests/page.js"), str(page)]
            found = {e["id"]: e["seen"] for e in json.loads(subprocess.run(run, stdout=subprocess.PIPE, check=True).stdout)}
        catalog = [e for e in read(ROOT / "examples/index.json") if e["number"] >= 36]
        self.assertEqual(set(found), {e["id"] for e in catalog} | {"solved shove"})
        for name, seen in found.items():
            with self.subTest(name):
                self.assertFalse(any(s["solving"] for s in seen))
                self.assertLess(seen[-1]["force"], physics.TRUE)
                if len(seen) > 1:
                    written, expert, solved = seen
                    self.assertLess(expert["force"], written["force"])
                    self.assertLess(solved["force"], expert["force"])
                    self.assertGreater(solved["shown"], 2)          # better and better while it plays


if __name__ == "__main__":
    unittest.main()
