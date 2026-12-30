"""Exercise the open rig, including the public planted-foot reconstruction."""
import unittest

import numpy as np

from motion import rebuild
from movement import rig
from movement.check import measure
from movement.compose import author
from movement.format import ROOT, read
from movement.gesture_pose import plan_scene


def scene(*events):
    return author(dict(label='test', seconds=2.4, events=list(events)))


def gesture(form, **options):
    return dict(kind='gesture', at=.25, duration=1.8, form=form, **options)


def unpack(track):
    rows = np.array(track['poses'])
    return rig.unpack(rows[:, :3], rows[:, 3:])


class GesturePoseTests(unittest.TestCase):
    def test_point_moves_the_index_with_the_palm_and_curls_the_other_digits(self):
        for side, sign, w in [('left', -1, 9), ('right', 1, 35)]:
            raw = scene(gesture('point', visibility='visible', locus=side))
            for clip in (raw, rebuild(raw)):
                self.assertFalse(measure(clip)['found'])
                p, _ = unpack(clip)
                middle = len(clip['poses'])//2
                def direction(j):
                    return rig.unit(p[j+1][middle] - p[j][middle])
                index = direction(w+1)
                self.assertGreater(sign*index[0], .3)
                self.assertGreater(index @ direction(w-1), .97)
                self.assertLess(index @ direction(w+5), .3)

    def test_extent_is_bilateral_and_range_changes_width(self):
        widths = []
        for scale in (0, 1):
            p, _ = unpack(scene(gesture('extent', range=scale)))
            widths.append(p[35][72, 0] - p[9][72, 0])
            self.assertTrue(min(p[35][72, 2], p[9][72, 2]) > .2)
        self.assertGreater(widths[1]-widths[0], .2)

    def test_existing_controls_keep_their_hand(self):
        for fields in [dict(kind='arm', side='left', lift=25),
                       dict(kind='wave', side='left'),
                       dict(kind='rotate', joint=9, xyz=[5, 2, 4])]:
            reserved = dict(at=.4, duration=1.5, **fields)
            auto = gesture('palm', locus='left')
            self.assertEqual(plan_scene([auto, reserved])[0]['lead'], 'right')
            before = scene(reserved)
            _, a = unpack(before)
            _, b = unpack(scene(auto, reserved))
            for joint in range(6, 25):
                np.testing.assert_allclose(a[joint], b[joint])
            with self.assertWarnsRegex(UserWarning, 'blocked'):
                self.assertEqual(before, scene(gesture('extent'), reserved))

    def test_stillness_does_not_modify_an_existing_scene(self):
        look = dict(kind='look', at=.4, duration=1.1, yaw=-15)
        self.assertEqual(scene(look), scene(look, gesture('point', visibility='hidden', locus='left')))

    def test_documented_recipe(self):
        spec = read(ROOT/'docs/hands.json')
        self.assertEqual([d['choice'] for d in plan_scene(spec['events'])],
                         ['launch', 'hold', 'launch', 'quiet'])
        out = rebuild(author(spec))
        self.assertEqual(np.shape(out['poses']), (361, 207))
        self.assertFalse(measure(out)['found'])
        p, _ = unpack(out)
        self.assertLess(rig.mag(p[9][60] - p[9][108]), .02)
        self.assertGreater(p[35][216, 2], .28)
        self.assertLess(p[35][324, 2], .13)


if __name__ == '__main__':
    unittest.main()
