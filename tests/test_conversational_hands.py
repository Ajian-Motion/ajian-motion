"""Rig-independent gesture decisions and timing."""
import json
from math import dist, hypot
import unittest

from movement.conversational_hands import FORMS, SIDES, plan, sample


def cue(at=0, form='auto', **options):
    return dict(at=at, duration=1.5, form=form, **options)


class PlannerTests(unittest.TestCase):
    def test_no_guessed_points_or_history_between_speakers(self):
        a = cue(form='point', referent='gate', locus='left', visibility='visible')
        b = dict(a, at=2, locus='unknown')
        c = dict(b, at=4, visibility='hidden')
        self.assertEqual(plan([b])[0]['choice'], 'quiet')
        one, two, three = plan([a, b, c])
        self.assertEqual((one['lead'], two['locus'], two['lead']), ('left', 'left', 'left'))
        self.assertEqual(three['choice'], 'quiet')
        self.assertEqual(plan([b])[0]['choice'], 'quiet')
        self.assertEqual(b['locus'], 'unknown')

    def test_moving_the_reference_overrides_habit(self):
        point = cue(form='point', referent='gate', locus='right', visibility='visible')
        moved = dict(point, at=2, locus='left')
        self.assertEqual([d['lead'] for d in plan([point, moved])], ['right', 'left'])

    def test_auto_remembers_features_only_after_success(self):
        a = cue(form='extent', referent='Gate', feature='Width')
        b = cue(2, referent=' gate ', feature='width')
        self.assertEqual(plan([a, b])[1]['choice'], 'quiet')
        self.assertEqual(plan([a, dict(b, feature='height')])[1]['choice'], 'launch')
        self.assertEqual(plan([a, dict(b, knowledge='disputed')])[1]['choice'], 'launch')
        first, second = plan([a, b], reserved=[('left', 1, 2)])
        self.assertEqual([first['choice'], second['choice']], ['blocked', 'launch'])
        self.assertFalse(first['hands'])

    def test_arbitration_and_exact_boundaries(self):
        a, b = cue(side='right'), cue(1.5, side='right')
        first, second = plan([b, a], reserved=[('right', 0, 1.5)])
        self.assertEqual((first['index'], first['choice']), (1, 'blocked'))
        self.assertEqual(second['lead'], 'right')
        one, two, three = plan([cue(), cue(), cue()], preferred='left')
        self.assertEqual((one['lead'], two['lead'], three['choice']), ('left', 'right', 'blocked'))
        self.assertEqual(plan([cue(form='landmark')], reserved=[('right', 1, 3)])[0]['choice'], 'blocked')

    def test_hold_extends_without_restarting(self):
        a, b = cue(form='extent'), cue(1.5, 'hold')
        first, hold = plan([a, b])
        self.assertEqual(hold['extends'], 0)
        self.assertEqual(sample(first, .3), sample(plan([a])[0], .3))
        self.assertEqual(sample(first, 1.5), sample(first, 2))
        self.assertFalse(sample(hold, 2))
        blocked, lost = plan([a, b], reserved=[('left', 2, 3)])
        self.assertEqual((blocked['until'], lost['choice']), (1.5, 'blocked'))
        self.assertEqual(plan([b])[0]['choice'], 'quiet')

    def test_context_and_emphasis(self):
        self.assertEqual(plan([cue(knowledge='shared')])[0]['choice'], 'quiet')
        self.assertEqual(plan([cue(purpose='emphasize')])[0]['form'], 'beat')
        self.assertEqual(plan([cue(purpose='correct', visibility='visible', locus='right')])[0]['form'], 'point')
        item = plan([cue(form='landmark', side='left', emphasis=1)])[0]
        a, b = sample(item, .5), sample(item, .9)
        self.assertEqual(a['right']['target'], b['right']['target'])
        self.assertGreater(dist(a['left']['target']['lower'], b['left']['target']['lower']), .2)
        self.assertGreater(a['left']['stress'], 0)
        self.assertEqual(a['right']['stress'], 0)

    def test_geometry_and_timing(self):
        for form in FORMS[1:-1]:
            for side in SIDES:
                for extent in (0, 1):
                    item = plan([cue(form=form, side=side, range=extent,
                                     visibility='visible', locus=side)])[0]
                    self.assertFalse(sample(item, 0))
                    self.assertFalse(sample(item, 1.5))
                    for t in (.2, .5, .9, 1.3):
                        frame = sample(item, t)
                        json.dumps(frame, allow_nan=False)
                        for hand in frame.values():
                            g = hand['target']
                            for key in ('upper', 'lower', 'palm'):
                                self.assertAlmostEqual(hypot(*g[key]), 1)
                            self.assertAlmostEqual(sum(a*b for a, b in zip(g['lower'], g['palm'])), 0)
                            for key in ('upper', 'lower', 'wrist', 'digits', 'stress'):
                                self.assertTrue(0 <= hand[key] <= 1)

    def test_bad_input_is_rejected_even_on_quiet_cues(self):
        for change in (dict(at=-1), dict(duration=.3), dict(duration=float('nan')),
                       dict(side='both'), dict(visibility='yes'), dict(range=True),
                       dict(feature=' '), dict(emphasis=2), dict(unknown=True)):
            with self.subTest(change=change), self.assertRaises(ValueError):
                plan([dict(cue(purpose='quiet'), **change)])


if __name__ == '__main__':
    unittest.main()
