"""Approach feedback, yielding and isolated reruns of the missed mixed-colour row."""
import math
from pathlib import Path
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'chess'))
try:
    import cv2
    import numpy
except ImportError:
    raise unittest.SkipTest('requires Python 3 OpenCV and NumPy')

from geometry import simulation_settings
from match import Match, refresh
from servo import Guidance, Halt, View, row_matches
from simulate import Pitch, mixed_scene
from strategy import Piece, choose, local, other
from tactics import authorized_clear, special_plan


class TacticsTests(unittest.TestCase):
    def setUp(self):
        self.cfg = simulation_settings()
        self.pieces = [Piece((1.52, y), 'red') for y in (.92, 1., 1.08)]
        self.plan = choose((2., 1., math.pi), self.pieces, 'red', self.cfg)
        self.pose = self.plan.stage+(self.plan.yaw,)

    def view(self, stamp, pieces):
        return View(stamp, self.pose, [Piece(local(p.xy, self.pose), p.color) for p in pieces], [])

    def test_repeat_or_stale_frame_is_not_a_confirmation(self):
        g = Guidance(self.plan, self.cfg, .33)
        for _ in range(2):
            g.sample(self.view(.8, self.pieces), .94)
        self.assertFalse(g.moving_observation(.94))
        g.sample(self.view(.96, self.pieces), 1.1)
        self.assertEqual(len(g.moving_observation(1.1)), 3)
        self.assertFalse(g.moving_observation(1.6))
        g.sample(self.view(1.12, []), 1.26)
        self.assertFalse(g.moving_observation(1.26))

    def test_group_lock_tolerates_hidden_lead_without_jumping_to_a_neighbour(self):
        group = self.plan.group
        self.assertEqual(len(group), 3)
        self.assertTrue(row_matches(group, group[1:]))
        self.assertFalse(row_matches(group, group[1:2]))
        self.assertFalse(row_matches(group, [Piece(p.xy, 'white') for p in group]))
        self.assertTrue(row_matches(group, [Piece((group[0].xy[0]+.036, group[0].xy[1]), 'red')]))
        self.assertFalse(row_matches(group, [Piece((group[0].xy[0]+.065, group[0].xy[1]), 'red')]))
        self.assertIsNotNone(refresh(self.plan, self.pose, group[1:], 'red', self.cfg, .42))
        g = Guidance(self.plan, self.cfg, .33)
        g.update(self.view(1., group[1:]), self.pose, 1.12, 'align')
        self.assertTrue(g.confirmed)
        g.update(self.view(1.16, group[1:]), self.pose, 1.28, 'push')
        self.assertIsNone(g.missing)
        g.update(self.view(1.32, []), self.pose, 1.44, 'push')
        self.assertEqual(g.command(self.pose, (.1, 0., 0.), 'push'), (0., 0., 0.))

    def test_mixed_clear_is_local_and_requires_positive_gain(self):
        trio = [Piece((2.786, .849), 'white'), Piece((2.804, .914), 'white'),
                Piece((2.824, .977), 'red')]
        q = (2.141, 1., .218)
        p = special_plan(q, trio, 'red', self.cfg, .42, 'clear')
        self.assertAlmostEqual(p.value, 1.8)
        self.assertTrue(all(authorized_clear(p, x, 'red', self.cfg) for x in trio))
        self.assertFalse(authorized_clear(p, Piece((.3, 1.), 'red'), 'red', self.cfg))
        self.assertFalse(authorized_clear(p, Piece(trio[2].xy, 'white'), 'red', self.cfg))
        self.assertFalse(authorized_clear(self.plan, trio[2], 'red', self.cfg))
        self.assertIsNone(special_plan(q, trio[1:], 'red',
                                      dict(self.cfg, clear_friendly_cost=1.), .42, 'clear'))
        self.assertIsNone(special_plan(p.stage+(p.yaw,), trio[2:], 'red', self.cfg, .42,
                                      'clear', original=p))

    def test_both_teams_sweep_the_original_mixed_row_using_pixels(self):
        for team in ('red', 'white'):
            for seed in (0, 1, 2):
                with self.subTest(team=team, seed=seed):
                    car, why = mixed_scene(team, seed)
                    self.assertEqual(why, 'Finished')
                    self.assertGreater(car.locks, 0)
                    self.assertEqual(car.sweeps[0].task, 'clear')
                    self.assertEqual(car.sweeps[0].own, 1)
                    self.assertEqual(car.indicators[0]['ejected'], 2)

    def test_repeated_attack_needs_new_sighting_and_respects_cooldown(self):
        robot = Pitch('red', self.cfg, 0, error=0.)
        game = Match(robot, 'red', self.cfg)
        robot.q = (2.141, 1., .218)
        row = [Piece((2.72, 1.), other('red'))]
        robot.t = 40.
        self.assertEqual(game.tactic(row)[0].task, 'clear')
        robot.t += self.cfg['attack_cooldown_s']-.01
        self.assertIsNone(game.tactic(row)[0])
        robot.t += .02
        self.assertEqual(game.tactic(row)[0].task, 'clear')
        robot.q = (.87, 1., math.pi)
        robot.t += self.cfg['attack_cooldown_s']
        self.assertIsNone(game.tactic([])[0])

    def test_static_vehicle_does_not_trigger_repeated_long_waits(self):
        robot = Pitch('red', self.cfg, 0, error=0.)
        robot.q = (2.16, .71, math.pi)
        robot.rival = (1.4, .92)
        game = Match(robot, 'red', self.cfg)
        game.plans.append(self.plan)
        self.assertFalse(game.wait_clear((.5, 1.), .5))
        self.assertLessEqual(robot.t, self.cfg['yield_s']+.041)
        self.assertTrue(game.give_way([], game.reserve()))
        start = robot.t
        self.assertFalse(game.give_way([], game.reserve()))
        self.assertEqual(robot.t, start)
        self.assertIsNone(choose(self.pose, self.pieces, 'red', self.cfg, rival=(1.4, 1.)))
        robot.vision = lambda: None
        with self.assertRaises(Halt):
            game.wait_clear((.5, 1.), .5)


if __name__ == '__main__':
    unittest.main()
