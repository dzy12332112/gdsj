import json
import tempfile
import unittest
from pathlib import Path
import fit_ground as fg


class GroundFit(unittest.TestCase):
    def trial(self, reverse=False, stall=False, fault=False):
        direction=-1 if reverse else 1
        lines=[]
        for n in range(10):
            count=(n*direction*270) % 2**32 if not stall else 0
            d=('D,V=0.13/0.12/0,up=%d,sum=%d/0/0,M1=%d/0/%d%%/0,'
               'M2=0/0/0%%/0,M3=0/0/0%%/0,fault=%d,bad=0,err=0,ov=0'%(
                 n*50,count,direction*43,direction*(21 if n==0 else 16),int(fault)))
            lines.append(json.dumps([0,'O,0,0,0',d]))
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'sample.jsonl'
            path.write_text('\n'.join(lines))
            return list(fg.samples(path))

    def test_separate_directions_and_rollover(self):
        for reverse in (False,True):
            self.assertEqual(self.trial(reverse), [((1,int(reverse),43),(21.,16.))])

    def test_discard_bad_runs(self):
        self.assertFalse(self.trial(stall=True))
        self.assertFalse(self.trial(fault=True))

    def test_bad_curve(self):
        with self.assertRaises(ValueError):
            fg.header([(1,0,43,10.,9.,5,5)])
