"""Map recovery without ROS or a live map server."""
import math
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace as NS

from mapping_snapshot import save_grid


class MappingSnapshot(unittest.TestCase):
    def grid(self):
        origin = NS(position=NS(x=-1., y=-2.),
                    orientation=NS(x=0., y=0., z=math.sqrt(.5), w=math.sqrt(.5)))
        info = NS(width=4, height=2, resolution=.05, origin=origin)
        return NS(info=info, data=(-1, 0, 25, 26, 64, 65, 99, 100))

    def test_map_server_encoding_and_relative_path(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/'room_test.yaml'
            save_grid(self.grid(), str(path))
            pgm = path.with_suffix('.pgm').read_bytes()
            self.assertEqual(pgm.split(b'\n', 4)[2:], [
                b'4 2', b'255', bytes([205, 0, 0, 0, 205, 254, 254, 205])])
            metadata = path.read_text()
            self.assertIn('image: room_test.pgm\n', metadata)
            self.assertIn('resolution: 0.050000\n', metadata)
            self.assertIn('origin: [-1.000000, -2.000000, 1.570796]', metadata)

    def test_incomplete_grid_never_becomes_a_navigation_map(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/'room_test.yaml'
            grid = self.grid()
            grid.data = grid.data[:-1]
            with self.assertRaises(ValueError):
                save_grid(grid, str(path))
            self.assertFalse(path.exists())
            self.assertFalse(path.with_suffix('.pgm').exists())
