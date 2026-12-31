"""Regression checks for both physical pusher profiles, speed gates and clearances."""
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'chess'))
try:
    import cv2
    import numpy as np
except ImportError:
    raise unittest.SkipTest('requires Python 3 OpenCV and NumPy')

from geometry import ROOT, configure, load, settings
from simulate import Pitch, historical_wide_settings
from strategy import Piece, choose, mirror, other, wall
from tactics import special_plan
from contact import predict


class RaceTests(unittest.TestCase):
    def setUp(self):
        self.cfg = settings(True)

    def test_dimensions_speed_and_confirmation(self):
        base = settings()
        self.assertEqual(self.cfg['pushrod_mode'], 'continuous')
        self.assertEqual(self.cfg['side_rod_length'], 0.)
        self.assertAlmostEqual(self.cfg['bar_width'], .11258)
        self.assertAlmostEqual(base['body_radius'], .212)
        self.assertAlmostEqual(self.cfg['body_radius'], .212)
        self.assertGreaterEqual(self.cfg['body_radius'], math.hypot(.15, self.cfg['bar_width']/2))
        for key in ('travel_speed', 'push_speed', 'capture_speed', 'yaw_speed'):
            self.assertGreater(self.cfg[key], base[key])
        raw = load(ROOT/'settings.json')
        raw['measured'], raw['race']['measured'] = False, True
        self.assertFalse(configure(raw, True)['measured'])
        raw['measured'], raw['race']['measured'] = True, False
        self.assertTrue(configure(raw)['measured'])
        self.assertFalse(configure(raw, True)['measured'])
        raw['race']['measured'] = True
        self.assertTrue(configure(raw, True)['measured'])
        for key, val in [('travel_speed', .71), ('push_speed', .41), ('capture_speed', .20), ('side_rod_length', .10),
                         ('side_rod_length', -.01), ('body_radius', .18), ('yaw_speed', 1.81)]:
            with self.assertRaises(ValueError):
                configure(dict(raw, race=dict(raw['race'], **{key: val})), True)

    def test_two_extensions_actually_push_four_discs(self):
        self.cfg = historical_wide_settings()
        self.assertAlmostEqual(self.cfg['bar_width'], settings()['bar_width']+2*.080)
        for team in ('red', 'white'):
            pieces = [Piece(mirror((1.58, 1.+k*.072), team), team)
                      for k in (-1.5, -.5, .5, 1.5)]
            pose = mirror((2.10, 1.), team)+(math.pi if team == 'red' else 0.,)
            plan = choose(pose, pieces, team, self.cfg)
            self.assertEqual(len(plan.group), 4)
            self.assertEqual(len(plan.forecast), 4)
            # Run the independent contact solver, not the estimated forecast.
            car = Pitch(team, self.cfg, 0, error=0.)
            car.initial = pieces
            car.pair = np.triu_indices(4, 1)
            car.xy = np.array([p.xy for p in pieces])
            car.q = plan.stage+(plan.yaw,)
            car.announce(plan)
            car.phase = 'push'
            for _ in range(190):
                car.advance((.2, 0., 0.))
            self.assertEqual(car.peak, 4)
            self.assertGreater(car.multi_seconds, 5.)
            self.assertEqual(car.scored(), 4)
            narrow = choose(pose, pieces, team, settings())
            self.assertLess(len(narrow.group), 4)

    def test_group_clear_and_recovery_with_mixed_row_in_opposing_goal(self):
        self.cfg = historical_wide_settings()
        for team in ('red', 'white'):
            for task in ('clear', 'recover'):
                target = other(team) if task == 'clear' else team
                y = 1. if task == 'clear' else .64
                discs = [Piece(mirror((x, y), target), target) for x in (.22, .29, .36)]
                pose = mirror((.87, 1.), target)+(0.,)
                plan = special_plan(pose, discs, team, self.cfg, .42, task)
                self.assertEqual(len(plan.group), 3)
                self.assertGreaterEqual(wall(plan.stage), self.cfg['body_radius']+self.cfg['clearance'])
                if task == 'clear':
                    discs[1] = Piece(discs[1].xy, team)
                    mixed = special_plan(pose, discs, team, self.cfg, .42, task)
                    self.assertEqual((len(mixed.group), mixed.own), (3, 1))
                    self.assertAlmostEqual(mixed.value, 1.8)
                    self.assertIsNone(special_plan(pose, [discs[1]], team, self.cfg, .42, task))

    def test_no_false_contact_from_remote_static_row(self):
        pieces = [Piece((1.5, 1.), 'red')]
        plan = choose((2., 1., math.pi), pieces, 'red', self.cfg)
        row = [Piece((2.72, y), 'white') for y in (1., 1.064)]
        self.assertTrue(predict([plan], pieces+row, 'red', self.cfg, protect=True)[0])
        obstacle = [Piece((.30, 1.), 'red')]
        self.assertIsNone(predict([plan], pieces+obstacle, 'red', self.cfg, protect=True)[0])


if __name__ == '__main__':
    unittest.main()
