import unittest
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'chess'))

from geometry import simulation_settings
from simulate import new_car_settings, simulate


class NewCarTests(unittest.TestCase):
    def test_dual_centreline_geometry(self):
        cfg = new_car_settings(simulation_settings(True))
        self.assertEqual(cfg['pushrod_mode'], 'dual_centerline')
        self.assertEqual(cfg['pushrod_offsets'], (-.025, .025))
        self.assertAlmostEqual(cfg['pushrod_spacing'], .05)
        self.assertAlmostEqual(cfg['pushrod_support_margin'], cfg['piece_radius'])
        self.assertLess(cfg['body_radius'], .19)

    def test_one_trip_finishes_without_nonpush_contact(self):
        cfg = new_car_settings(simulation_settings(True))
        pitch, reason = simulate('red', cfg, 0, 1)
        self.assertEqual(reason, 'Finished')
        self.assertGreater(pitch.scored(), 0)
        self.assertFalse(pitch.touched)
        self.assertLessEqual(max(pitch.errors or [0.]), 15.)


if __name__ == '__main__':
    unittest.main()
