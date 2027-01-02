"""Integration tests for the portable full-body runner."""
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[1]

def read(name):
    return json.loads((ROOT / name).read_text(encoding='utf8'))

class FullBody(unittest.TestCase):
    def generate(self, *args):
        with tempfile.TemporaryDirectory() as d:
            file = Path(d) / 'out.json'
            subprocess.run([sys.executable, '-B', str(ROOT / 'motion.py'), *args,
                            '--out', str(file)], cwd=d, check=True, stdout=subprocess.PIPE)
            clip = json.loads(file.read_text(encoding='utf8'))
            x = np.array(clip['poses'])
            self.assertTrue(np.isfinite(x).all())
            self.assertEqual(x.shape[1],207)
            self.assertLess(np.abs(np.linalg.norm(x[:,3:].reshape(-1,4),axis=1)-1).max(),1e-4)
            return clip

    def test_library(self):
        presets = read('skills65/presets.json')
        self.assertEqual(len(presets),500)
        self.assertEqual(set(presets),{v['key'] for v in read('skills65/library.json')})
        examples = read('examples/expanded/index.json')
        self.assertEqual(len(examples),30)
        for row in examples:
            self.assertIn(row['preset'],presets)
            self.assertEqual(read(row['path'])['preset'],row['preset'])
        self.assertFalse(any(k.startswith(('luggage','pail/','brace/','carryForce/')) for k in presets))

    def test_collection(self):
        catalog = read('skills65/library.json')
        additions = {item['key'] for item in catalog if item.get('edition') == 'stars'}
        self.assertEqual(len(additions), 311)
        self.assertTrue({'aquatic/Voyage', 'basketball/LeftCorner', 'room/BenchRead'} <= additions)
        files = ROOT / 'Motions'
        if not files.is_dir():
            files = ROOT.parent / 'Motions'
        if files.is_dir():
            for key in additions:
                self.assertTrue((files / 'JSON' / (key+'.json')).is_file())
                self.assertTrue((files / 'BVH' / (key+'.bvh')).is_file())

    def test_resident(self):
        items = read('skills65/library.json')
        self.assertEqual(sum(v.get('section') == 'npc' for v in items), 180)
        take = self.generate('--preset','home/Balloon','--set','tempo=1.12')
        self.assertEqual(take['settings']['tempo'],1.12)
        self.assertTrue(any(len(set(tuple(t) for t in p.get('scale',[])))>8 for p in take['props'].values()))

    def test_old_id(self):
        compat = read('skills65/compatibility.json')
        published = read('skills65/presets.json')
        self.assertEqual(len(compat), 11)
        self.assertTrue(set(compat).isdisjoint(published))
        for record in compat.values():
            self.assertIn(record['representative'], published)
        key = 'move/Trail'
        saved = self.generate('--preset', key)
        self.assertEqual(saved['preset'], key)
        self.assertEqual(saved['settings'], compat[key]['recipe']['params'])

    def test_riding_preset(self):
        preset = 'ride/SeatedPedal'
        clip = self.generate('--preset', preset, '--set', 'rpm=76')
        self.assertEqual(clip['preset'], preset)
        self.assertEqual(clip['settings']['rpm'], 76)
        self.assertTrue(clip['props'])

    def test_fixed_preset(self):
        self.assertEqual(self.generate('--preset','life/DrinkWater')['preset'], 'life/DrinkWater')

    def test_stairs(self):
        value = self.generate('--preset','stairFlow/ArmDownFree','--set','seed=731')
        self.assertEqual(value['settings']['seed'],731)
        self.assertIn('environment',value['props'])

    def test_on_demand(self):
        clip = self.generate('--generate','suitcase','--set','weight=0.14','--set','side=-1')
        self.assertEqual(clip['settings']['side'],-1)
        self.assertTrue(clip['props'])
        self.assertNotIn(clip['preset'],read('skills65/presets.json'))

if __name__ == '__main__':
    unittest.main()
