"""The body that answers by reflex, and the one to play with."""

import json
import os
import subprocess
import sys
import tempfile
import unittest
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from movement import physics
from movement.body import body_info
from movement.check import measure
from movement.format import read


def node(check):
    run = [os.environ.get("AJIAN_NODE", "node"), str(ROOT / "tests/reflexes.js"), *check.split()]
    return json.loads(subprocess.run(run, input=json.dumps(body_info()).encode(), stdout=subprocess.PIPE, check=True).stdout)


class Reflexes(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        names = ("layers", "lawful 1", "lawful 2", "brief", "live", "late", "threads")
        with ThreadPoolExecutor(min(6, os.cpu_count() or 1)) as pool:
            cls.found = dict(zip(names, pool.map(node, names)))

    def smooth(self, seen):
        self.assertLess(seen["joints"], 400)        # metres a second squared, for the fastest hand or foot
        self.assertLess(seen["drift"], 0.02)
        self.assertLess(seen["sink"], 0.02)
        self.assertLess(seen["force"], 0.05)

    def test_layers(self):
        m = self.found["layers"]
        self.assertGreater(m["ways"], 1)
        self.assertLess(m["far"], 1e-3)
        self.assertEqual(m["bytes"], sum(rows * cols for _, rows, cols in m["layers"]))

    def test_lawful(self):
        found = self.found["lawful 1"] + self.found["lawful 2"]
        forces = sorted(r["force"] for r in found)
        self.assertLess(forces[len(forces) // 2], 0.01)
        self.assertLess(forces[int(0.9 * len(forces))], physics.TRUE)
        self.assertLess(forces[-1], 0.1)
        self.assertLessEqual(max(r["steps"] for r in found), 6)

    def test_brief(self):
        for m in self.found["brief"]:
            self.assertEqual(*m["ways"])
            self.assertLess(m["far"], 1e-5)

    def test_live(self):
        m = self.found["live"]
        self.smooth(m)
        self.assertGreater(m["answers"], 15)
        self.assertEqual(m["kind"], "stand")
        self.assertLess(m["turned"], 0.1)
        # The separate checker knows the shoves and finds hardly any other force that the floor cannot explain.
        found = measure(m["clip"])
        self.assertEqual(len(found["shoves"]), len(m["clip"]["shoves"]))
        self.assertGreater(len(found["shoves"]), 4)
        self.assertLess(found["nowhere"]["force"], 0.01)
        self.assertLess(found["nowhere"]["most"], 0.2)
        self.assertLess(found["dip"], 0.01)

    def test_late(self):
        m = self.found["late"]
        self.smooth(m)
        self.assertEqual((m["kind"], m["speed"]), ("run", 3))

    def test_threads(self):
        m = self.found["threads"]
        self.assertTrue(m["same"])
        self.assertTrue(m["trouble"])
        self.assertTrue(m["after"])


class Quick(unittest.TestCase):
    def test_journeys(self):
        """The same journeys by reflex. The separate checker has little to say about them."""
        catalog = [e for e in read(ROOT / "examples/index.json") if e["number"] >= 44]

        def go(e):
            return physics.move(recipe=read(ROOT / e["move"]), quick=True) if "move" in e else physics.move(e["skill"], e["settings"], quick=True)

        with ThreadPoolExecutor(3) as pool:
            for entry, clip in zip(catalog, pool.map(go, catalog)):
                with self.subTest(entry["id"]):
                    self.assertLess(clip["move"]["nowhere"]["force"], physics.TRUE)
                    m = measure(clip)
                    self.assertLess(m["nowhere"]["force"], physics.TRUE)
                    self.assertLess(m["slide"], 0.03)
                    self.assertEqual([f for f in m["found"] if f["kind"] != "slide"], [])
                    saved = read(ROOT / entry["path"])
                    self.assertAlmostEqual(clip["duration"], saved["duration"], delta=1)
                    self.assertEqual([c["order"] for c in clip["move"]["chose"]], [c["order"] for c in saved["move"]["chose"]])


class OneFile(unittest.TestCase):
    def test_game(self):
        """ajian-live.js as a game uses it, and its pose on a strange character."""
        with tempfile.TemporaryDirectory() as folder:
            subprocess.run([sys.executable, str(ROOT / "build_live.py"), "--out", folder], stdout=subprocess.PIPE, check=True)
            self.assertTrue((Path(folder) / "crowd.html").exists())
            run = [os.environ.get("AJIAN_NODE", "node"), str(ROOT / "tests/live.js"), str(Path(folder) / "ajian-live.js")]
            m = json.loads(subprocess.run(run, stdout=subprocess.PIPE, check=True).stdout)
        self.assertEqual((m["kind"], m["other"]), ("run", "stand"))
        self.assertAlmostEqual(m["speed"], 3.05, delta=0.06)
        self.assertAlmostEqual(m["load"], 1, delta=0.02)          # who stands still weighs as much as it weighs
        self.assertLess(m["same"], 1e-6)
        for worn in m["worn"]:
            self.assertAlmostEqual(worn["size"], 1, places=6)
            self.assertLess(worn["limbs"], 1e-6)
            self.assertLess(worn["fingers"], 0.02)
        self.assertIn("x must be a number", m["wrong"])


if __name__ == "__main__":
    unittest.main()
