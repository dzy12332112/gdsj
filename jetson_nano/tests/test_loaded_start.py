import io
import math
import unittest
from unittest.mock import patch

import loaded_start as ls
from tests.test_short_ground import Port


class Sim(Port):
    def readline(self):
        line = super().readline()
        if line.startswith(b'D,'):
            v = (self.writes or [ls.sg.zero])[-1].decode().strip()[2:]
            x, y, w = map(float, v.split(','))
            duties = []
            for i in range(3):
                a = -2*math.pi*i/3
                rpm = (-math.sin(a)*x + math.cos(a)*y + .13*w)*60/(2*math.pi*.028)
                duties.append(0 if abs(rpm)<.5 else (80 if rpm>0 else -80))
                line = line.replace(('M%d=0/' % (i+1)).encode(),
                                    ('M%d=%.1f/' % (i+1, rpm)).encode())
            line = line.replace(b'ccr=1/1/1', ('ccr=%d/%d/%d' % tuple(duties)).encode())
            line = line.rstrip()+b',m2rev=9,gcal=3,lift=0,ground=2,m1raw=0,m2raw=0,m2dir=0,age=50\n'
            line = line.replace(b'age=50', ('age=%d' % (50*(self.n-getattr(self, 'start', 12)))).encode())
        return line


class Trials(unittest.TestCase):
    @patch('short_ground.time.sleep')
    def test_v12(self,_):
        class V12(Sim):
            def readline(self):
                return super().readline().replace(b'm2rev=9',b'm2rev=12')
        self.assertTrue(ls.trial(V12(),io.StringIO(),2,-16))
        ls.verify(dict(m2rev='12',age='80',ccr='0/-180/0',M1='0/0',M2='-16/0',M3='0/0'),2,-16)

    def test_v11_reverse_start_window(self):
        info=dict(m2rev='11',age='100',ccr='0/-180/0',M1='0/0',M2='-16/0',M3='0/0')
        ls.verify(info,2,-16)
        for change in (dict(age='150'),dict(m2rev='10'),dict(ccr='0/-181/0'),
                       dict(age='-1'),dict(ccr='0/180/0',M2='16/0')):
            with self.assertRaisesRegex(RuntimeError,'unexpected output'):
                ls.verify(dict(info,**change),2,16 if 'M2' in change else -16)

    @patch('short_ground.time.sleep')
    def test_v11(self,_):
        class V11(Sim):
            def readline(self):
                return super().readline().replace(b'm2rev=9',b'm2rev=11')
        self.assertTrue(ls.trial(V11(),io.StringIO(),2,-16))

    @patch('short_ground.time.sleep')
    def test_v10(self,_):
        class V10(Sim):
            def readline(self):
                return super().readline().replace(b'm2rev=9',b'm2rev=10')
        self.assertTrue(ls.trial(V10(),io.StringIO(),2,-16))

    def test_transient_is_not_sustained(self):
        for wheel, counts, expected in [(2,[0,92,87,85,85],-.16),
                                        (2,[0,27,44,44,44],0),
                                        (1,[0,81,83,132,202],9.46),
                                        (1,[0,109,174,213,234],4.77)]:
            samples = [((2**32-100+i*50) % 2**32, n) for i,n in enumerate(counts)]
            self.assertAlmostEqual(ls.tail_rpm(wheel, samples), expected, places=2)
        self.assertIsNone(ls.tail_rpm(1, [(0,0),(50,120)]))

    @patch('short_ground.time.sleep')
    def test_isolation_and_stop(self, _):
        for wheel in (2, 1):
            for rpm in (16, -16):
                s = Sim()
                self.assertTrue(ls.trial(s, io.StringIO(), wheel, rpm))
                self.assertEqual(s.writes[1:], [ls.sg.zero]*4)

    @patch('short_ground.time.sleep')
    def test_fault_stops(self, _):
        s = Sim(fault_at=14)
        with self.assertRaisesRegex(RuntimeError, 'controller not ready'):
            ls.trial(s, io.StringIO(), 1, 16)
        self.assertEqual(s.writes[1:], [ls.sg.zero]*4)

    def test_cross_drive(self):
        with self.assertRaisesRegex(RuntimeError, 'other wheel'):
            ls.verify(dict(ccr='1/70/0', M1='0/0', M2='16/0', M3='0/0'), 2, 16)

    @patch('short_ground.time.sleep')
    def test_settle_and_insufficient_start(self, _):
        class Quiet(Sim):
            def write(self, cmd):
                if cmd != ls.sg.zero:
                    self.start = self.n
                super().write(cmd)

            def readline(self):
                self.counts = [0., 0., 0.]
                if self.n == 6 and not self.pending:
                    self.counts[0] = 1.
                line = super().readline()
                if self.writes and line.startswith(b'D,'):
                    a, b = line.split(b'sum=')
                    line = a+b'sum=0/0/0,'+b.split(b',', 1)[1]
                return line

        s = Quiet()
        self.assertFalse(ls.trial(s, io.StringIO(), 2, 16))
        self.assertEqual(s.start, 19)
        self.assertEqual(s.writes[1:], [ls.sg.zero]*4)
