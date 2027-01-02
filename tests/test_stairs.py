"""Foot placement on stairs."""
import unittest

import numpy as np

from movement import presets, rig


# Allow small vertical deviations when identifying loaded frames. Measure
# forward drift separately across those frames to catch a sliding plant.
CONTACT_HEIGHT_TOLERANCE_M = 0.004
MAX_FORWARD_DRIFT_M = 0.01


class StairContactTests(unittest.TestCase):
    def test_uphill_forefoot_contact(self):
        clip = presets.render('stairFlow/ArmFlowFree', [])
        settings = clip['settings']
        poses = np.asarray(clip['poses'])
        positions, rotations = rig.unpack(poses[:, :3], poses[:, 3:])
        times = np.arange(len(poses)) / settings['hz']
        start, brake = (event[1] for event in clip['events'][:2])
        uphill = (times >= start) & (times < brake)

        # This preset takes two stairs per stride, starting with the left foot.
        joint_ids = {name: joint for joint, name in rig.labels.items()}
        for foot, tread in (('leftFoot', 2), ('rightFoot', 4)):
            with self.subTest(foot=foot, tread=tread):
                ankle = joint_ids[foot]
                heel, ball = rig.sole(positions, rotations, ankle).transpose(1, 0, 2)
                edge = (tread - 1) * settings['tread']
                height = tread * settings['rise']
                down = uphill & (abs(ball[:, 1] - height) < CONTACT_HEIGHT_TOLERANCE_M)

                self.assertGreater(down.sum(), 1)
                self.assertLess(heel[down, 2].max(), edge)
                self.assertGreater(ball[down, 2].min(), edge)
                self.assertLess(np.ptp(ball[down, 2]), MAX_FORWARD_DRIFT_M)
