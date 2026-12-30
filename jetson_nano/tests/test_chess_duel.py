"""Independent sensors, tactical triggers and recovery of displaced pieces."""
import hashlib
import json
import math
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'chess'))
try:
    import cv2
    import numpy as np
except ImportError:
    raise unittest.SkipTest('requires Python 3 OpenCV and NumPy')

from build_engine import current
from compare import verify
from duel import duel, laser_observation
from geometry import settings
from match import Match
from simulate import Pitch, new_car_settings
from sim_camera import SyntheticCamera
from strategy import Piece, choose, dist, in_goal, other, mirror
from tactics import GoalBook, special_plan


class DuelTests(unittest.TestCase):
    def setUp(self):
        self.cfg = settings()

    def test_trigger_independent_and_no_double_count(self):
        book = GoalBook('red', dict(self.cfg, attack_after_s=75, attack_remaining=30))
        home = Piece((.30, 1.), 'red')
        away = Piece((2.72, .85), 'white')
        for _ in range(3):
            book.update([home], (.85, 1., math.pi), .33, 1.068)
        self.assertEqual(book.remaining, 31)
        self.assertFalse(book.should_attack(74.99))
        book.update([away], (2.15, 1., 0.), .33, 1.068)
        self.assertTrue(book.should_attack(74.99))
        self.assertEqual(book.trigger, 'remaining')
        late = GoalBook('white', self.cfg)
        self.assertTrue(late.should_attack(self.cfg['attack_after_s']))
        self.assertEqual(late.trigger, 'time')
        self.assertFalse(GoalBook('red', dict(self.cfg, attack_enabled=False)).should_attack(119.))

    def test_clear_priority_last_ten_seconds_and_opponent_majority(self):
        cfg = dict(self.cfg, clear_last_s=10, clear_opponent_threshold=16)
        majority = GoalBook('red', cfg)
        enemy_goal = [Piece((2.72, .75+.03*i), 'white') for i in range(16)]
        majority.update(enemy_goal, (2.15, 1., 0.), .33, 1.068)
        self.assertEqual(majority.opponent_goal_count, 16)
        self.assertTrue(majority.should_attack(20., remaining_time=100.))
        self.assertEqual(majority.trigger, 'opponent_majority')

        late = GoalBook('red', cfg)
        self.assertTrue(late.should_attack(110., remaining_time=10.))
        self.assertEqual(late.trigger, 'last_chance')

    def test_locked_pieces_and_opposite_goal_exception(self):
        for team in ('red', 'white'):
            enemy = other(team)
            pose = mirror((.87, 1.), enemy)+(0.,)
            target = Piece(mirror((.30, 1.), enemy), enemy)
            mine = Piece(target.xy, team)
            locked = Piece(mirror((.30, 1.), team), team)
            self.assertIsNone(choose(pose, [target, mine, locked], team,
                                     dict(self.cfg, own_weight=0.)))
            for p in (mine, locked):
                self.assertIsNone(special_plan(pose, [p], team, self.cfg, .42, 'clear'))
            plan = special_plan(pose, [target], team, self.cfg, .42, 'clear')
            self.assertFalse(in_goal(plan.aim, enemy, self.cfg['piece_radius']))
            self.assertEqual(plan.group, (target,))
            self.assertIsNone(special_plan(pose, [], team, self.cfg, .42, 'clear', original=plan))
            self.assertIsNone(special_plan(pose, [locked], team, self.cfg, .42, 'recover'))

    def test_normal_push_cannot_cross_stored_score(self):
        book = GoalBook('red', self.cfg)
        pose = (.90, 1., math.pi)
        book.update([Piece((.298, 1.), 'red')], pose, .33, 1.068)
        for i in range(2):
            book.update([], pose, .33, 1.068, inspect=True)
            self.assertEqual(len(book.locked), 1-i)
        guard = [Piece((.31, y), 'red') for y in (.82, .91, 1., 1.09, 1.18)]
        self.assertIsNone(choose((2., 1., math.pi), guard+[Piece((1.5, 1.), 'red')],
                                 'red', self.cfg))

    def test_shared_world_different_views(self):
        short = dict(self.cfg, seconds=2)
        first, _ = duel('red', short, 0)
        a, b = first.arena.cars
        self.assertIs(a.xy, b.xy)
        self.assertIsNot(a.camera, b.camera)
        self.assertGreater(dist(a.q, a.track[0][1]), .10)
        self.assertGreater(dist(b.q, b.track[0][1]), .10)
        self.assertEqual(a.t, b.t)
        self.assertAlmostEqual(a.t, 2.)
        self.assertEqual(a.interlocks, 0)
        a.q, b.q = (.6, 1., 0.), (1.1, 1., math.pi)
        self.assertLess(dist(laser_observation(a, b), b.q), .05)

    def test_end_check_detects_padded_ticks_on_either_side(self):
        row = dict(race=True, ended=120., opponent_end=120., reason='Time limit',
                   opponent_reason='Time limit', bumper_ticks=0, idle_tail=.32)
        for bad in (dict(ended=48.), dict(opponent_end=52.), dict(idle_tail=35.),
                    dict(opponent_reason='Camera inference stale'), dict(bumper_ticks=1)):
            with self.assertRaises(ValueError):
                verify([dict(row, **bad)])

    def test_body_occlusion_does_not_generate_white_piece(self):
        sensor = SyntheticCamera(self.cfg, 1, 0.)
        pose = (.5, 1., 0.)
        pieces = [Piece((1.31, 1.), 'red')]
        self.assertEqual(len(sensor.capture(1., pose, pose, pieces).pieces), 1)
        sensor.occluder = (1., 1., 0.)
        self.assertFalse(sensor.capture(2., pose, pose, pieces).pieces)

    def test_recovery_from_camera_and_actual_contact(self):
        for team in ('red', 'white'):
            car = Pitch(team, self.cfg, 0, error=0.)
            index = int(team == 'white')
            car.xy[index] = mirror((.46, 1.), team)
            car.q = mirror((.87, 1.), team)+(math.pi if team == 'red' else 0.,)
            game = Match(car, team, self.cfg)
            game.last_patrol = -40.
            game.start = lambda: None
            game.inspect = lambda pieces: True
            game.plans.append(None)  # start directly after a previous scoring trip
            self.assertEqual(game.run(2), 'Finished')
            self.assertEqual(car.sweeps[0].task, 'recover')
            self.assertEqual(car.scored(), 1)
            self.assertGreater(car.locks, 0)

    def test_new_car_ignores_rival_lidar_and_recovers_contact(self):
        cfg = new_car_settings(self.cfg, 'balanced')
        car = Pitch('red', cfg, 0, error=0.)
        car.rival = (1.40, 1.00)
        game = Match(car, 'red', cfg)
        self.assertIsNone(game.contact())
        self.assertIsNone(game.recover_collision('test', 'test'))
        self.assertIn('collision_recovery', [event[1] for event in car.events])

    def test_old_tensorrt_engine_never_reused(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            (root/'chess.engine').write_bytes(b'engine')
            (root/'chess.onnx').write_bytes(b'model')
            self.assertFalse(current(root))
            info = {'onnx_sha256': hashlib.sha256(b'model').hexdigest(),
                    'engine_sha256': hashlib.sha256(b'engine').hexdigest()}
            for name in ('engine.json', 'model.json'):
                (root/name).write_text(json.dumps(info), encoding='utf8')
            self.assertTrue(current(root))
            (root/'chess.onnx').write_bytes(b'new epoch')
            self.assertFalse(current(root))


if __name__ == '__main__':
    unittest.main()
