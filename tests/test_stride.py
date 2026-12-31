"""Regenerate the public locomotion presets and exercise their controls."""

import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from movement.check import measure
from movement.format import read
from movement.stride import generate, route


class Locomotion(unittest.TestCase):
    def validate(self, clip):
        a = np.array(clip["poses"])
        self.assertEqual(a.shape, (round(clip["duration"] * 60) + 1, 207))
        self.assertTrue(np.isfinite(a).all())
        q = a[:, 3:].reshape(-1, 51, 4)
        np.testing.assert_allclose(np.linalg.norm(q, axis=-1), 1.0, atol=2e-6)
        self.assertGreater((q[:-1] * q[1:]).sum(axis=-1).min(), 0.95)
        self.assertLess(np.linalg.norm(np.diff(a[:, :3], axis=0), axis=-1).max(), 0.13)
        return a

    def test_presets(self):
        gaits = [e for e in read(ROOT / "examples/index.json") if e["solver"] == "gait"]
        self.assertEqual([e["number"] for e in gaits], [8, 9, 10])
        for entry in gaits:
            self.assertEqual(set(entry["turns"]), {"left", "right"})
            for side, path in dict(straight=entry["path"], **entry["turns"]).items():
                with self.subTest(path=path):
                    saved = read(ROOT / path)
                    recipe = saved["stride"].copy()
                    self.assertEqual(recipe.pop("version"), 1)
                    self.assertEqual(recipe["kind"], entry["id"])
                    if side == "straight":
                        self.assertEqual(recipe, entry["recipe"])
                    clip = generate(**recipe)
                    a = self.validate(clip)
                    np.testing.assert_allclose(a, saved["poses"], atol=1e-4, rtol=1e-5)
                    self.assertEqual(measure(clip)["found"], [])
                    delta = a[-1, :3] - a[0, :3]
                    self.assertGreater(delta[2], 2)
                    if side == "straight":
                        self.assertLess(abs(delta[0]), 0.1)
                    else:
                        sign = 1 if side == "right" else -1
                        self.assertGreater(delta[0] * sign, 1.0)
                        self.assertGreater(recipe["turn"] * sign, 0)

    def test_new_settings(self):
        options = {"kind": "run", "speed": 3.1, "seconds": 2.64, "turn": -33, "seed": 903}
        a = generate(**options)
        self.validate(a)
        self.assertEqual(a, generate(**options))
        self.assertNotEqual(a["poses"], generate(**dict(options, seed=904))["poses"])

    def test_variable_pace(self):
        path = ROOT / "docs/day1-route.json"
        clip = route(read(path))
        a = self.validate(clip)
        self.assertEqual(measure(clip)["found"], [])
        self.assertEqual(clip["controller"], "route")
        self.assertEqual(clip["stride"]["route"], read(path))
        # Horizontal displacement over quarter seconds shows the start and stop.
        speed = np.linalg.norm((a[15:] - a[:-15])[:, [0, 2]], axis=-1) * 4
        self.assertGreater(speed.max(), 5)
        self.assertLess(max(speed[0], speed[-1]), 0.3)
        self.assertGreater(min(a[-1, 0], a[-1, 2]), 10)

    def test_starts(self):
        # The stride network used to pull the body down in a quick start.
        turns = [[0, 0], [0.25, 0], [0.75, 60], [1, 60]]
        for extra in ({}, {"turns": turns}):
            for seed in (101, 102, 103):
                with self.subTest(turn=bool(extra), seed=seed):
                    clip = route({"levels": [[0, 0.5], [4.2, 2], [0, 0.8]], **extra}, seed=seed)
                    self.assertLess(measure(clip)["fall"], 1.5)

    def test_bad_inputs(self):
        for kwargs in [{"seed": -1}, {"turn": 181}, {"speed": float("nan")}, {"seconds": 10}]:
            with self.assertRaises(ValueError):
                generate("walk", **kwargs)
        ok = [[1, 1], [3, 2]]
        for plan in [
            {"levels": [[0, 0], [0, 2]]},
            {"levels": [[1, 1], [0.25, 1]]},
            {"levels": ok, "turns": [[0.8, 20], [0.7, 21]]},
            {"levels": ok, "turns": [[0.5, 0], [0.505, 180]]},
            {"levels": ok, "lead": "unknown"},
        ]:
            with self.assertRaises(ValueError):
                route(plan)

    def test_cli(self):
        with tempfile.TemporaryDirectory() as tmp:

            def run(*args):
                return subprocess.run(
                    [sys.executable, "-B", str(ROOT / "motion.py"), *args],
                    cwd=tmp,
                    check=False,
                    capture_output=True,
                    text=True,
                )

            out = Path(tmp) / "route.bvh"
            src = ROOT / "docs/day1-route.json"
            result = run("--route", str(src), "--seed", "5", "--out", str(out))
            self.assertEqual(result.returncode, 0, result.stderr)
            data = out.read_text("ascii")
            self.assertIn("Frames: 588", data)
            self.assertEqual(data.count("JOINT "), 50)
            self.assertNotEqual(run("--example", "walk", "--out", str(out)).returncode, 0)
            self.assertEqual(out.read_text("ascii"), data)
            for args in [
                ("--example", "06-wave", "--turn", "-20"),
                ("--route", str(src), "--seconds", "6"),
            ]:
                err = run(*args, "--out", "invalid.json")
                self.assertNotEqual(err.returncode, 0)
                self.assertFalse((Path(tmp) / "invalid.json").exists())


if __name__ == "__main__":
    unittest.main()
