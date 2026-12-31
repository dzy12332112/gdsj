"""No remote goal information, no special trip home, and independent outcome accounting."""
from pathlib import Path
from types import SimpleNamespace
import math
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'chess'))
try:
    import cv2
    import numpy
except ImportError:
    raise unittest.SkipTest('requires Python 3 OpenCV and NumPy')

from geometry import settings, simulation_settings
from match import Match, RouteOccupied
from servo import AmbiguousView, Halt, LostTarget, View
from simulate import Pitch
from strategy import Piece, local, mirror


class ReturnTests(unittest.TestCase):
    def setUp(self):
        self.cfg = dict(simulation_settings(), attack_enabled=False)
        self.car = Pitch('red', self.cfg, 0, error=0.)
        self.game = Match(self.car, 'red', self.cfg)
        self.plan = SimpleNamespace(task='score', stage=(2., 1.), aim=(.30, 1.))
        self.pose = (1., 1., math.pi)
        self.out = Piece((.46, 1.24), 'red')

    def see(self, stamp, pieces, pose=None):
        q = pose or self.pose
        view = View(stamp, q, [Piece(local(p.xy, q), p.color) for p in pieces], [])
        self.game.glance(view, self.plan)

    def test_no_timer_route_or_remote_response(self):
        for team in ('red', 'white'):
            robot = Pitch(team, self.cfg, 0, error=0.)
            game = Match(robot, team, self.cfg)
            robot.q = mirror((2.14, .92), team)+(0.,)
            robot.t = 64.
            robot.xy[int(team == 'white')] = mirror((.46, 1.), team)
            game.plans.append(self.plan)
            game.move = lambda *a: self.fail('Timer must not move the car')
            self.assertEqual(game.tactic([]), (None, []))
            self.assertEqual(game.events, [])
        self.see(5., [self.out], (1.48, 1., math.pi))
        self.see(5.16, [self.out], (1.48, 1., math.pi))
        self.assertFalse(self.game.edge_hint[0])
        self.assertFalse(self.game.events)

    def test_glance_in_motion_uses_two_distinct_onboard_frames(self):
        self.see(1., [self.out])
        self.see(1., [self.out])
        self.assertFalse(self.game.edge_hint[0])
        self.see(1.16, [self.out], (.95, 1., math.pi))
        self.assertEqual(len(self.game.edge_hint[0]), 1)
        self.assertEqual(self.game.events[0][1], 'glance')
        self.car.q, self.car.t = (.83, 1., math.pi), 2.
        plan, _ = self.game.tactic([])
        self.assertEqual(plan.task, 'recover')
        self.assertIsNone(self.game.special([], 'recover', plan))

    def test_no_recovery_of_own_load_inside_or_enemy(self):
        pieces = [Piece((.45, 1.), 'red'), Piece((.29, 1.23), 'red'), Piece((.43, .73), 'white')]
        self.see(1., pieces)
        self.see(1.16, pieces)
        self.assertFalse(self.game.edge_hint[0])
        self.assertEqual(len(self.game.events), 1)
        self.see(1.32, [self.out])
        self.see(1.48, [self.out])
        self.car.q, self.car.t = self.pose, 6.
        self.assertEqual(self.game.tactic([]), (None, []))

    def test_shared_control_profiles(self):
        for race in (True, False):
            vehicle = settings(race)
            self.assertEqual(simulation_settings(race), dict(vehicle, measured=False))
        keys = ('travel_speed', 'push_speed', 'capture_speed', 'yaw_speed')
        self.assertEqual(tuple(settings(True)[k] for k in keys), (.70, .40, .19, 1.80))

    def test_opening_wait_is_bounded_and_requires_a_laser_block(self):
        for error, expected in ((RouteOccupied, 1), (LostTarget, 0)):
            car = Pitch('red', self.cfg, 0, error=0., servo=False)
            car.q = (2., 1., math.pi)
            car.observe = lambda: [Piece((1.5, 1.), 'red')]
            game = Match(car, 'red', self.cfg)
            game.start = lambda: None
            game.inspect = lambda pieces: True
            game.reposition = lambda pieces, reserve: False

            def move(goal, yaw, phase, guide=None):
                if phase == 'push':
                    raise error('Blocked')
                car.q = tuple(goal)+(yaw,)

            game.move = move
            self.assertEqual(game.run(1), 'Target repeatedly lost')
            self.assertEqual(sum(e[1] == 'reacquire' for e in car.events), expected)
            self.assertFalse(game.plans)

    def test_new_arrivals_require_completion_and_contact(self):
        q = SimpleNamespace(task='score', group=[self.out], stage=(.88, 1.24), yaw=math.pi)
        self.car.xy[0] = (.22, 1.)
        self.car.announce(q)
        self.car.xy[1] = (.31, 1.12)
        self.car.finish_push()
        self.assertEqual(self.car.indicators[-1]['delivered'], 0)
        self.car.announce(q)
        self.car.indicators[-1]['peak'] = 2
        self.car.xy[2] = (.28, .92)
        self.assertEqual(self.car.indicators[-1]['delivered'], 0)
        self.car.finish_push()
        self.assertEqual(self.car.indicators[-1]['delivered'], 1)
        self.assertEqual(self.car.indicators[-1]['own_new'], 1)

    def test_match_reopens_after_blocked_series_without_resetting_deadline(self):
        game, car = self.game, self.car
        starts, rounds = [], []
        game.start = lambda: starts.append(car.t)
        game.deadline = 18.
        def one_round(trips):
            rounds.append(car.t)
            car.t += 2.
            if len(rounds) % 2:
                raise RouteOccupied('Obstacle behind vehicle')
            return 'No reachable target'
        game.play_round = one_round
        game.find_view = lambda: car.observe()
        self.assertEqual(game.run(), 'Time limit')
        self.assertGreater(len(rounds), 5)
        self.assertEqual(starts, [0.])
        self.assertEqual(game.deadline, 18.)
        self.assertGreaterEqual(car.t, game.deadline)
        self.assertFalse(car.sweeps)

    def test_fault_is_terminal_even_in_full_match(self):
        self.game.start = lambda: None
        def fault(trips):
            raise Halt('Camera inference stale')
        self.game.play_round = fault
        with self.assertRaisesRegex(Halt, 'Camera inference stale'):
            self.game.run()
        self.assertFalse(self.car.events)

    def test_overlap_rechecks_stationary_then_fails_closed(self):
        from unittest.mock import Mock
        self.car.observe = Mock(side_effect=[AmbiguousView(), [self.out]])
        self.assertEqual(self.game.observe(), [self.out])
        self.assertEqual(self.car.observe.call_count, 2)
        self.assertGreater(self.car.now(), .15)
        self.car.observe = Mock(side_effect=AmbiguousView())
        with self.assertRaises(AmbiguousView):
            self.game.observe()
        self.assertEqual(self.car.observe.call_count, 3)
        self.assertFalse(self.car.sweeps)

    def test_retrace_needs_a_clear_observed_trail(self):
        self.cfg.update(rival_policy='defensive', ignore_rival_lidar=False)
        game, car = self.game, self.car
        car.q = (1.53, 1., math.pi)
        self.assertFalse(game.release_lane([]))
        game.trail = [(1.53+i*.08, 1.) for i in reversed(range(8))]
        self.assertFalse(game.release_lane([Piece((1.82, 1.), 'red')]))
        car.rival = (2., 1.)
        self.assertFalse(game.release_lane([]))
        car.rival = None
        self.assertTrue(game.release_lane([]))
        self.assertGreater(car.q[0], 1.8)
        self.assertAlmostEqual(car.q[2], math.pi)


if __name__ == '__main__':
    unittest.main()
