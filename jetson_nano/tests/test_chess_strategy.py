import math
from pathlib import Path
import sys
import unittest
from types import SimpleNamespace

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'chess'))
try:
    import cv2
    import numpy as np
except ImportError:
    raise unittest.SkipTest('chess tests require Python 3 OpenCV and NumPy')

from strategy import (Piece, choose, clear, dist, dot, in_goal,
                      local, route, sub, to_map, unit, wall)
from match import Halt, Match, refresh, velocity
from simulate import Pitch, simulate
from geometry import settings
from servo import consensus
from vision import detect
from ros_bridge import check_status, obstacle, Bridge


class StrategyTests(unittest.TestCase):
    def setUp(self):
        self.cfg = settings()
        self.pose = (2.15, 1., math.pi)
        self.pieces = [Piece((1.52, .74), 'white'), Piece((1.44, .74), 'white'),
                       Piece((1.53, 1.27), 'red')]

    def test_weight_team_and_alignment(self):
        for team, w, n, own in [('red', 0., 2, 0), ('red', 1., 1, 1), ('white', 1., 2, 2)]:
            cfg = dict(self.cfg, own_weight=w)
            plan = choose(self.pose, self.pieces, team, cfg)
            self.assertEqual((len(plan.group), plan.own), (n, own))
            self.assertEqual(len(plan.forecast), n)
            self.assertTrue(in_goal(plan.aim, team, cfg['piece_radius']))
            self.assertAlmostEqual(dot(sub(plan.stop, plan.stage), unit(plan.yaw)),
                                   dist(plan.stop, plan.stage))
            for p in plan.group:
                x, y = local(p.xy, plan.stage+(plan.yaw,))
                self.assertGreater(x, cfg['bar_x'])
                self.assertLessEqual(abs(y), cfg['bar_width']/2-cfg['edge_margin'])
            self.assertIsNone(refresh(plan, plan.stage, [], team, cfg, .42))
        self.assertIsNone(choose(self.pose, self.pieces[:2], 'red', dict(self.cfg, own_weight=1.)))

    def test_geometry_and_goal(self):
        pose = (.3, .4, math.pi/2)
        np.testing.assert_allclose(to_map((.4, .1), pose), (.2, .8))
        np.testing.assert_allclose(local((.2, .8), pose), (.4, .1))
        self.assertFalse(in_goal((.38, 1.), 'red', .0335))
        self.assertFalse(in_goal((.3, 1.2665), 'red', .0335))
        self.assertTrue(in_goal((2.7, 1.), 'white', .0335))
        self.assertIsNone(choose(self.pose, [Piece((.3, 1.), 'red')], 'red', self.cfg))

    def test_route_around_pile(self):
        obstacles = [(.9, 1.), (1., 1.1), (1.1, 1.05)]
        a, b = (.4, 1.), (1.9, 1.)
        path = route(a, b, obstacles, self.cfg)
        self.assertGreater(len(path), 1)
        for end in path:
            self.assertGreaterEqual(wall(end), .215)
            self.assertTrue(clear(a, end, obstacles, .2485))
            a = end
        self.assertEqual(a, b)
        self.assertIsNone(route(a, obstacles[0], obstacles, self.cfg))

    def test_all_32_both_teams(self):
        for team in ('red', 'white'):
            pitch, result = simulate(team, self.cfg, 0, 1)
            self.assertEqual(result, 'Finished')
            self.assertEqual(len(pitch.sweeps), 1)
            self.assertEqual(len(pitch.initial), 32)
            self.assertEqual(sum(q.color == 'white' for q in pitch.initial), 16)
            self.assertFalse(pitch.touched)
            self.assertGreater(pitch.scored(), 0)
            self.assertLess(pitch.now(), 120)
            self.assertTrue(all(abs(p.xy[0]-1.5) < .267 and abs(p.xy[1]-1.) < .267
                                for p in pitch.initial))

    def test_reacquire_and_timeout(self):
        pitch = Pitch('red', self.cfg, 0)
        observations = iter([pitch.pieces()])
        pitch.observe = lambda: next(observations, [])
        match = Match(pitch, 'red', self.cfg)
        match.run(1)
        self.assertFalse(pitch.sweeps)
        pitch = Pitch('red', self.cfg, 0)
        pitch.step = lambda cmd: pitch.advance((0., 0., 0.))
        # Closed-loop retries are bounded by the leg deadline even if odometry freezes.
        with self.assertRaisesRegex(Halt, 'Time limit during depart'):
            Match(pitch, 'red', self.cfg).run(1)
        self.assertLess(pitch.now(), 8.)
        for yaw in (-.5, .5):
            vx, vy, omega = velocity((0, 0, yaw), (1., 0.), 0., .15, .6, True)
            self.assertLess(yaw*omega, 0.)
            self.assertLessEqual(abs(omega), .6)
            self.assertLessEqual(math.hypot(vx, vy), .15 + 1e-9)

    def test_detections_letterbox_nms_and_stability(self):
        def model(blob):
            self.assertEqual(blob.shape, (1, 3, 640, 640))
            y = np.zeros((1, 6, 8400))
            y[0, :, 0] = (320, 320, 80, 40, .9, .05)
            y[0, :, 1] = (321, 320, 80, 40, .75, .25)
            return y
        boxes = detect(model, np.zeros((720, 1280, 3), np.uint8), .5)
        self.assertEqual(len(boxes), 1)
        self.assertEqual(boxes[0][0], 'red')
        np.testing.assert_allclose(boxes[0][1], [560, 320, 720, 400])
        self.assertEqual(consensus([self.pieces, self.pieces[:2], []]), self.pieces[:2])
        self.assertEqual(consensus([[self.pieces[0], self.pieces[0]], []]), [])

    def test_laser_and_localization_interlocks(self):
        scan = SimpleNamespace(angle_min=0, angle_increment=math.pi/180,
                               range_min=.12, range_max=10., ranges=[1.]*360)
        args = (scan, (.09, 0., 0.), (.6, 1., 0.), (.2, 0., 0.), .17)
        self.assertFalse(obstacle(*args))
        scan.ranges[0] = .18
        self.assertTrue(obstacle(*args))
        scan.ranges = [float('nan')]*360
        self.assertTrue(obstacle(*args))
        for state, started in [('READY', False), ('waiting for standstill', True)]:
            check_status('amcl | %s | last=idle | x,y,yaw=1,2,3 std=0.01,0.01,0.02 match=90%%' %
                         state, started)
        for state in ('nav | READY |', 'amcl | waiting for standstill |',
                      'amcl | stale scan/TF |', 'amcl | READY | limited start'):
            with self.assertRaises(RuntimeError):
                check_status(state+' std=0.01,0.01,0.02', False)
        with self.assertRaises(RuntimeError):
            check_status('amcl | READY | std=0.30,0.01,0.01', True)

    def test_bridge_state_blocks_stale_motion(self):
        from ros_bridge import now
        b = Bridge.__new__(Bridge)
        b.race = False
        b.error = None
        b.started = b.grid_ok = True
        b.idle_since = None
        b.ros = SimpleNamespace(is_shutdown=lambda: False, get_time=lambda: 30.)
        b.pub = SimpleNamespace(get_num_connections=lambda: 1)
        b.transform = lambda *args: (0., 0., 0.) if args[0] == 'base_link' else (1., 1., 0.)
        header = lambda frame: SimpleNamespace(frame_id=frame, stamp=SimpleNamespace(to_sec=lambda: 30.))
        scan = SimpleNamespace(header=header('laser_link'), angle_min=0, angle_increment=math.pi/180,
                               range_min=.12, range_max=10., ranges=[1.]*360)
        status = SimpleNamespace(data='amcl | waiting for standstill | std=0.01,0.01,0.02')
        odom = SimpleNamespace(header=header('odom'), child_frame_id='base_link')
        b.frames = {k: (now(), v) for k, v in [('owners', True), ('/scan', scan),
                    ('/odom', odom), ('/navigation/status', status), ('/chassis/diag', True)]}
        b.state((.15, 0., 0.), .17)
        with self.assertRaisesRegex(RuntimeError, 'Speed limit'):
            b.state((.70, 0., 0.), .17)
        b.race = True
        b.state((.42, .56, 1.8), .205)
        for cmd in ((.7, .01, 0.), (0., 0., 1.81)):
            with self.assertRaisesRegex(RuntimeError, 'Speed limit'):
                b.state(cmd, .205)
        for topic in list(b.frames):
            frame = b.frames[topic]
            b.frames[topic] = (now()-2., frame[1])
            with self.assertRaisesRegex(RuntimeError, 'Stale'):
                b.state((.15, 0., 0.), .17)
            b.frames[topic] = frame

    def test_walls_allow_opening_and_stop_for_intruder(self):
        # Synthetic N10 in a 3 x 2 m enclosure, laser 9 cm ahead of base_link.
        for team, race in (('red', False), ('white', False), ('red', True), ('white', True)):
            cfg = settings(race)
            pitch = Pitch(team, cfg, 0)
            original = pitch.step

            def scan_step(cmd):
                pose = pitch.pose()
                a = np.arange(360)*math.pi/180+pose[2]
                x, y = to_map((.09, 0.), pose)
                u, v = np.cos(a), np.sin(a)
                rays = np.minimum(np.where(u > 0, 3.-x, x)/np.maximum(1.e-8, abs(u)),
                                  np.where(v > 0, 2.-y, y)/np.maximum(1.e-8, abs(v)))
                scan = SimpleNamespace(angle_min=0, angle_increment=math.pi/180,
                                       range_min=.12, range_max=10., ranges=rays)
                self.assertFalse(obstacle(scan, (.09, 0., 0.), pose, cmd, cfg['body_radius']))
                if pitch.phase == 'push':
                    scan.ranges[0] = .17
                    # A dropped lead detection already requests a zero Twist.
                    self.assertEqual(obstacle(scan, (.09, 0., 0.), pose, cmd, cfg['body_radius']), any(cmd))
                original(cmd)

            pitch.step = scan_step
            Match(pitch, team, cfg).run(1)
            self.assertEqual(len(pitch.sweeps), 1)


if __name__ == '__main__':
    unittest.main()
