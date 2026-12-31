"""Tests for the image-only boundary and the motion feedback controller."""
import math
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'chess'))
try:
    import cv2
    import numpy as np
except ImportError:
    raise unittest.SkipTest('camera tests require Python 3 OpenCV and NumPy')

from geometry import settings
from match import Match
from play import Vehicle
from servo import Guidance, Halt, LostTarget, View, interpolate, map_pieces
from sim_camera import SyntheticCamera
from simulate import Pitch
from strategy import Piece, choose, dist, local


class FeedbackTests(unittest.TestCase):
    def setUp(self):
        self.cfg = settings()
        self.lead = Piece((1.55, 1.), 'red')
        self.plan = choose((2.18, 1., math.pi), [self.lead], 'red', self.cfg)
        self.pose = self.plan.stage+(self.plan.yaw,)

    def test_null_image_hides_truth(self):
        robot = Pitch('red', self.cfg, 0)
        self.assertFalse(robot.view.pieces)
        self.assertEqual(len(robot.pieces()), 32)
        robot.camera.render = lambda *unused: np.zeros((720, 1280), np.uint8)
        result = Match(robot, 'red', self.cfg).run(1)
        self.assertEqual(result, 'No reachable target')
        self.assertFalse(robot.sweeps)
        self.assertTrue(any(phase == 'search' for phase, pose in robot.track))
        self.assertFalse(any(phase in ('bypass', 'push') for phase, pose in robot.track))

    def test_pixels_not_map_positions(self):
        sensor = SyntheticCamera(self.cfg, 0, 0.)
        view = sensor.capture(1., self.pose, self.pose, [self.lead, Piece((2.8, 1.), 'white')])
        self.assertEqual(len(view.pieces), 1)
        self.assertEqual(len(view.boxes), 1)
        self.assertLess(dist(map_pieces(view, self.cfg)[0].xy, self.lead.xy), .004)
        shifted = list(self.pose)
        shifted[1] += .02
        # Same raster and local target, but inaccurate localization on purpose.
        alt = sensor.capture(1., self.pose, tuple(shifted), [self.lead])
        self.assertEqual(alt.pieces, view.pieces)
        self.assertAlmostEqual(map_pieces(alt, self.cfg)[0].xy[1]-map_pieces(view, self.cfg)[0].xy[1], .02)

    def test_clipped_boxes_do_not_change_noise_on_next_frame(self):
        sensor = SyntheticCamera(self.cfg, 0, 1.)
        clipped = np.zeros((100, 100), np.uint8)
        clipped[40:60, :16] = clipped[40:60, -16:] = 90
        clipped[:16, 40:60] = clipped[-16:, 40:60] = 230
        self.assertEqual(sensor.detect(clipped), [])
        clean = np.zeros_like(clipped)
        clean[40:60, 40:60] = 90
        reference = SyntheticCamera(self.cfg, 0, 1.).detect(clean)
        self.assertEqual(len(reference), 1)
        np.testing.assert_array_equal(sensor.detect(clean)[0][1], reference[0][1])

    def test_fresh_frame_corrects_both_sides(self):
        x, y = local(self.lead.xy, self.pose)
        for sign in (-1, 1):
            g = Guidance(self.plan, self.cfg, .33)
            pieces = [Piece((x+.01, y+sign*.025), 'red')]
            view = View(2., self.pose, pieces, [])
            g.update(view, self.pose, 2.12, 'align')
            g.update(view, self.pose, 2.15, 'align')
            self.assertEqual(g.updates, 1)
            self.assertTrue(g.confirmed)
            self.assertGreater(g.shift*sign, .005)
            self.assertGreater(g.forward, 0.)
            cmd = g.command(self.pose, (.14, 0., 0.), 'push')
            self.assertGreater(cmd[1]*sign, 0.)
            self.assertLessEqual(math.hypot(*cmd[:2]), self.cfg['push_speed'])
            with self.assertRaises(Halt):
                g.update(view, self.pose, 2.9, 'push')

    def test_lost_wrong_colour_and_blind_zone(self):
        g = Guidance(self.plan, self.cfg, .33)
        x, y = local(self.lead.xy, self.pose)
        g.update(View(1., self.pose, [Piece((x, y), 'red')], []), self.pose, 1.1, 'align')
        g.update(View(1.2, self.pose, [Piece((x, y), 'white')], []), self.pose, 1.3, 'push')
        self.assertEqual(g.command(self.pose, (.14, 0., 0.), 'push'), (0., 0., 0.))
        with self.assertRaises(LostTarget):
            g.update(View(1.7, self.pose, [], []), self.pose, 1.8, 'push')
        g = Guidance(self.plan, self.cfg, .33)
        g.update(View(2., self.pose, [Piece((x, y), 'red')], []), self.pose, 2.1, 'align')
        close = self.pose[0]-.2, self.pose[1], self.pose[2]
        g.update(View(2.5, close, [], []), close, 2.6, 'push')
        self.assertEqual(g.mode, 'blind')

    def test_time_alignment(self):
        track = [(0., (0., 1., math.pi-.04)), (.1, (.02, 1., -math.pi+.04))]
        x, y, yaw = interpolate(track, .05)
        self.assertAlmostEqual(x, .01)
        self.assertAlmostEqual(yaw, math.pi)
        self.assertIsNone(interpolate(track, .11))
        self.assertIsNone(interpolate([track[0], (.5, track[1][1])], .15))

    def test_simulated_slip(self):
        actual = Pitch('red', self.cfg, 0, 1.)
        ideal = Pitch('red', self.cfg, 0, 0.)
        for robot in (actual, ideal):
            for _ in range(50):
                robot.step((.2, 0., 0.))
        self.assertGreater(dist(actual.q, ideal.q), .045)
        self.assertGreater(abs(actual.q[2]-ideal.q[2]), .04)
        self.assertGreater(dist(actual.pose(), actual.q), .002)

    def test_faster_camera_waits_for_next_tf(self):
        car = Vehicle.__new__(Vehicle)
        car.history, car.pending, car.view = [], [], None
        car.video, car.parent = Mock(), Mock()
        car.driving, car.cfg = False, self.cfg
        car.now = Mock(return_value=10.)
        car.video.check.return_value = (9.99, [self.lead], [])
        car.parent.recv.return_value = json.dumps([[1., 1., 0.], True, .04]).encode()
        car.exchange()
        self.assertIsNone(car.view)
        car.now.return_value = 10.06
        car.video.check.return_value = (10.05, [], [])
        car.parent.recv.return_value = json.dumps([[1.02, 1., 0.], True, .04]).encode()
        car.exchange()
        self.assertEqual(car.view.stamp, 9.99)
        self.assertAlmostEqual(car.view.pose[0], 1.01)
        self.assertEqual(car.view.pieces, [self.lead])
        car.now.return_value = 11.
        with self.assertRaises(Halt):
            car.exchange((.1, 0., 0.))
        self.assertEqual(car.parent.send.call_count, 2)


if __name__ == '__main__':
    unittest.main()
