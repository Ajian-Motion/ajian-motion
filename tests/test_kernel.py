"""The compiled solver: the same steps as the readable one in physics.js, only sooner."""

import json
import os
import subprocess
import sys
import unittest
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import build_kernel
from movement.body import body_info


def node(check):
    run = [os.environ.get("AJIAN_NODE", "node"), str(ROOT / "tests/kernel.js"), *check.split()]
    return json.loads(subprocess.run(run, input=json.dumps(body_info()).encode(), stdout=subprocess.PIPE, check=True).stdout)


class Kernel(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        names = ("same walk", "same run", "same shove", "same faster", "same start", "same stop", "moves jump", "moves backflip", "turns", "loose", "nonsense")
        with ThreadPoolExecutor(min(6, os.cpu_count() or 1)) as pool:
            cls.found = dict(zip(names, pool.map(node, names)))

    def test_compiled_from_this_source(self):
        """kernel.wasm is what build_kernel.py makes of the kernel.c beside it."""
        self.assertTrue((ROOT / "runtime/kernel.wasm").read_bytes().endswith(build_kernel.source()), "kernel.c has changed: run python build_kernel.py")

    def test_same_steps(self):
        """Poses, forces, clocks and remembered effort agree, whatever a plan holds."""
        for name, found in self.found.items():
            if name.startswith("same"):
                with self.subTest(name):
                    for part, far in found.items():
                        self.assertLess(far, {"forces": 1e-3, "cost": 1e-4, "effort": 1e-4}.get(part, 2e-6), part)

    def test_same_moves(self):
        for skill in ("jump", "backflip"):
            found = self.found["moves " + skill]
            self.assertLess(found["poses"], 1e-5, skill)
            self.assertEqual(found["steps"], 0, skill)

    def test_takes_turns(self):
        self.assertEqual(self.found["turns"]["far"], 0)

    def test_part_of_the_body(self):
        """With only hips and legs loose the rest keeps still, and a slightly wrong movement is lawful after four steps."""
        loose = self.found["loose"]
        self.assertEqual(loose["held"], 0)
        self.assertGreater(loose["moved"], 0.005)
        self.assertLess(loose["force"], 0.01)

    def test_refuses_nonsense(self):
        self.assertIn("not a number", self.found["nonsense"]["said"])


if __name__ == "__main__":
    unittest.main()
