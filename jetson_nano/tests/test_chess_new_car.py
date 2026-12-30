import math
import unittest
from pathlib import Path
import sys
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'chess'))

from geometry import simulation_settings
from contact import predict
from simulate import Pitch, centerline_settings, new_car_settings, simulate
from strategy import Piece, WING_RETURN_STANDOFF, choose, dist, local, pushrod_support
from wings import PlateContacts
from servo import Guidance


class NewCarTests(unittest.TestCase):
    def test_dual_centreline_geometry(self):
        cfg = centerline_settings(simulation_settings(True))
        self.assertEqual(cfg['pushrod_mode'], 'dual_centerline')
        self.assertEqual(cfg['pushrod_offsets'], (-.025, .025))
        self.assertAlmostEqual(cfg['pushrod_spacing'], .05)
        self.assertAlmostEqual(cfg['pushrod_support_margin'], cfg['piece_radius'])
        self.assertLess(cfg['body_radius'], .19)

    def test_brackets_and_turning_envelope(self):
        base = simulation_settings()
        cfg = new_car_settings(base)
        self.assertFalse(cfg['measured'])
        self.assertEqual(base['pushrod_mode'], 'continuous')
        self.assertEqual(cfg['pushrod_mode'], 'side_wings')
        self.assertEqual(len(cfg['wing_edges']), 4)
        self.assertAlmostEqual(cfg['bar_width'], .247)
        self.assertTrue(pushrod_support(.089, cfg))
        self.assertFalse(pushrod_support(.091, cfg))
        for a, b in cfg['front_edges']+cfg['wing_edges']+cfg['rear_edges']:
            for pt in (a, b):
                self.assertLessEqual(math.hypot(*pt)+cfg['wing_thickness']/2, cfg['body_radius'])
        self.assertEqual(cfg['body_radius'], .226)
        self.assertEqual(new_car_settings(simulation_settings(False))['push_speed'], .14)
        for bad in (dict(wing_spacing=.05), dict(wing_right=.04), dict(wing_root_x=.16)):
            with self.assertRaises(ValueError):
                new_car_settings(dict(base, new_car=dict(base['new_car'], **bad)))

    def test_open_front_finite_and_asymmetric_tips(self):
        cfg = new_car_settings(simulation_settings())
        plates = PlateContacts(cfg)
        # Same forward coordinate. The centre is open and the right plate
        # ends sooner. Only the left tip touches a disc at x=210 mm.
        result = plates.project(np.array([.210]*3), np.array([0., .125, -.125]))
        np.testing.assert_array_equal(result[0][0], [1])
        self.assertGreater(result[1][0], 0.)
        # Moving sideways can also touch the outside of a longitudinal plate.
        car = Pitch('red', cfg, 0, error=0.)
        car.q = (1., 1., 0.)
        car.xy = np.array([[1.14, 1.15]])
        car.pair = np.triu_indices(1, 1)
        car.phase = 'retreat'
        car.resolve()
        self.assertEqual(car.touched, {0})
        self.assertAlmostEqual(car.xy[0, 1], 1.16)

    def test_three_discs_seat_at_different_depths(self):
        cfg = new_car_settings(simulation_settings())
        row = [Piece((1.53, y), 'red') for y in (.92, 1., 1.08)]
        plan = choose((2.1, 1., math.pi), row, 'red', cfg)
        self.assertCountEqual(plan.forecast, row)
        obstacle = Piece((.23, 1.09), 'red')
        self.assertIsNone(predict([plan], row+[obstacle], 'red', cfg, protect=True)[0])
        car = Pitch('red', cfg, 0, error=0.)
        car.initial, car.pair = row, np.triu_indices(3, 1)
        car.xy = np.array([p.xy for p in row])
        car.q = plan.stage+(plan.yaw,)
        car.announce(plan)
        car.phase = 'push'
        for _ in range(round(dist(plan.stage, plan.stop)/.008)):
            car.integrate((.2, 0., 0.))
            car.resolve()
        self.assertEqual((car.peak, car.scored()), (3, 3))
        left, middle, right = [local(p, car.q) for p in car.xy]
        self.assertGreater(middle[0]-max(left[0], right[0]), .05)
        self.assertAlmostEqual(left[1], cfg['capture_half'], places=3)
        self.assertAlmostEqual(right[1], -cfg['capture_half'], places=3)

    def test_slow_capture_and_own_piece_priority(self):
        cfg = new_car_settings(simulation_settings())
        start = (2.1, 1., math.pi)
        white = [Piece((1.53, 1.), 'white')]
        self.assertIsNone(choose(start, white, 'red', cfg))
        plan = choose(start, [Piece((1.53, 1.), 'red')], 'red', cfg)
        guide = Guidance(plan, cfg, .33)
        def speed(distance):
            pose = (1.53+distance, 1., math.pi)
            return guide.command(pose, (0., 0., 0.), 'push')[0]
        self.assertAlmostEqual(speed(.13), cfg['capture_speed'])
        self.assertAlmostEqual(speed(.06), cfg['push_speed'])

    def test_return_leaves_the_first_deposit_in_place(self):
        cfg = new_car_settings(simulation_settings())
        target = Piece((1.53, 1.), 'red')
        stored = Piece((.15, 1.), 'red')
        plan = choose((2.2, 1., math.pi), [target, stored], 'red', cfg,
                      WING_RETURN_STANDOFF, reserve=[(1.5, 1.)])
        self.assertEqual(plan.forecast, (target,))
        self.assertAlmostEqual(plan.aim[0], .315)
        self.assertGreater(dist(stored.xy, plan.stop), cfg['body_radius']+cfg['piece_radius'])

    def test_one_trip_finishes_without_nonpush_contact(self):
        cfg = new_car_settings(simulation_settings(True))
        pitch, reason = simulate('red', cfg, 0, 1)
        self.assertEqual(reason, 'Finished')
        self.assertGreater(pitch.scored(), 0)
        self.assertFalse(pitch.touched)
        self.assertTrue(pitch.errors)
        self.assertLessEqual(max(pitch.errors), 15.)


if __name__ == '__main__':
    unittest.main()
