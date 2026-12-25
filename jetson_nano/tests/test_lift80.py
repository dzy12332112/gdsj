import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch
from contextlib import redirect_stdout
import io
import csv
import lift80
from tests.test_cal3 import Port

class Fake(Port):
    def readline(self):
        return super().readline().replace(b'fw=cal3',b'fw=full1,lift=1')

class SweepTest(unittest.TestCase):
    @patch('cal3.time.sleep')
    def test_selected_only(self, sleep):
        with tempfile.TemporaryDirectory() as tmp, redirect_stdout(io.StringIO()):
            for extended in (False, True):
                p = Fake()
                lift80.run(Path(tmp)/str(extended), p, extended, [2,3])
                pulses = [b for b in p.writes if b != b'V,0,0,0\n']
                self.assertEqual(len(pulses),128)
                self.assertEqual({b.split(b',')[1] for b in pulses},{b'2',b'3'})
                self.assertTrue(all(abs(int(b.split(b',')[2]))<=800 for b in pulses))

    @patch('cal3.time.sleep')
    def test_cancel_stalled_pulse(self, sleep):
        with tempfile.TemporaryDirectory() as tmp:
            p = Fake(True)
            with self.assertRaisesRegex(RuntimeError,'no rotation M2'):
                lift80.run(Path(tmp),p,True,[2,3])
            self.assertEqual(p.writes,[b'L600,2,+080\n']+[b'V,0,0,0\n']*3)

    @patch('cal3.time.sleep')
    def test_both_durations(self, sleep):
        with tempfile.TemporaryDirectory() as tmp, redirect_stdout(io.StringIO()):
            for extended in (False,True):
                p=Fake()
                root=Path(tmp)/str(extended)
                lift80.run(root,p,extended)
                with (root/'rpm.csv').open() as f:
                    rows=list(csv.DictReader(f))
                self.assertEqual(len(rows),192)
                self.assertEqual({r['frames'] for r in rows},{'12' if extended else '8'})
                n=len(p.writes)
                lift80.run(root,p,extended)
                self.assertEqual(len(p.writes),n)
