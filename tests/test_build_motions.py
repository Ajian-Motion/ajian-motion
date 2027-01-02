"""Focused build checks with no dependency on the published exports."""
from pathlib import Path
import json
import sys
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from tools.build_motions import build


class MotionBuild(unittest.TestCase):
    def test_one_stair_clip_and_a_clean_rerun(self):
        with tempfile.TemporaryDirectory() as tmp:
            key = "stairFlow/ArmDownFree"
            first = build([key], Path(tmp))
            second = build([key], Path(tmp))
            self.assertNotEqual(first, second)
            for run in (first, second):
                files = {p.relative_to(run).as_posix() for p in run.rglob("*") if p.is_file()}
                self.assertEqual(files, {f"Motions/JSON/{key}.json", f"Motions/BVH/{key}.bvh"})
                raw = (run / "Motions/JSON" / (key + ".json")).read_text(encoding="utf-8")
                clip = json.loads(raw)
                self.assertEqual(clip["preset"], key)
                self.assertIn("environment", clip["props"])
                lines = (run / "Motions/BVH" / (key + ".bvh")).read_text().splitlines()
                self.assertIn(f"Frames: {len(clip['poses'])}", lines)

    def test_paths_cannot_leave_the_build(self):
        for key in ("../example", "a/b/c", "/tmp/id", "a/../b", r"a\bad"):
            with self.subTest(key=key), tempfile.TemporaryDirectory() as tmp:
                with self.assertRaises(ValueError):
                    build([key], Path(tmp))
                self.assertEqual(list(Path(tmp).iterdir()), [])


if __name__ == "__main__":
    unittest.main()
