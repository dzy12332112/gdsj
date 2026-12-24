"""No device access. Simulated wheel counter, gyro outage and command echo."""
import io
import math
import unittest
from unittest.mock import patch
from contextlib import redirect_stdout

import short_ground as sg


class Port:
    def __init__(self, fault_at=None, drops=()):
        self.writes=[]
        self.up=0
        self.n=0
        self.counts=[0.0]*3
        self.drops=drops
        self.fault_at=fault_at
        self.pending=None

    def write(self,cmd):
        self.writes.append(cmd)

    def readline(self):
        if self.pending:
            d,self.pending=self.pending,None
            return d
        self.n+=1
        ms=100 if self.n in self.drops else 50
        self.up+=ms
        fault=4 if self.fault_at and self.n>=self.fault_at else 0
        v=(self.writes or [sg.zero])[-1].decode().strip()[2:]
        x,y,w=map(float,v.split(','))
        if fault:
            x=y=w=0
        for i in range(3):
            angle=-2*math.pi*i/3
            vel=-math.sin(angle)*x+math.cos(angle)*y+.13*w
            self.counts[i]+=vel*ms*.001*sg.COUNTS[i]/(2*math.pi*.028)
        total='/'.join(str(round(n)%2**32) for n in self.counts)
        ccr='1/1/1' if (x or y or w) else '0/0/0'
        self.pending=('D,up=%d,wd=450/0,err=0,bad=0,ov=0,imu=3,fault=%d,V=%s,sum=%s,ccr=%s,'
                      'M1=0/0/0/0,M2=0/0/0/0,M3=0/0/0/0\n'%(self.up,fault,v.replace(',','/'),total,ccr)).encode()
        return ('O,%g,%g,%g\n'%(x,y,w)).encode()


class GroundTests(unittest.TestCase):
    def test_terminal_bias_is_directional(self):
        for key in 'FBLR':
            a,b=sg.directions[key]
            self.assertEqual(sg.translation(a,b,sg.origin,0)[2],0)
            angle=sg.translation(a,b,sg.Pose(.43*a,.43*b,0),0)[2]
            self.assertEqual(angle>0,key in 'BR')
            self.assertLess(angle,.11)

    def test_reverse_trim_only_reduces_drive(self):
        for v,x in [(0.,-.18),(.18,-.18),(.20,-.167),(.33,-.145)]:
            self.assertEqual(sg.translation(-1,0,sg.origin,0,v)[0],x)

    def test_diagonal_profile(self):
        for key in 'QZEC':
            a,b=sg.directions[key]
            for angle in (-.14,-.02,0,.02,.14):
                x,y,w=sg.translation(a,b,sg.Pose(.07,-.04,angle),angle*5)
                self.assertEqual(abs(x),abs(y))
                self.assertLessEqual(abs(w),.14)
                self.assertLessEqual(w*angle,0)

    def setUp(self):
        for cm in (patch.object(sg.time,'sleep'),redirect_stdout(io.StringIO())):
            cm.__enter__()
            self.addCleanup(cm.__exit__,None,None,None)

    def test_all_directions_with_periodic_loss(self):
        world=sg.origin
        for key in 'FBLRQZECAW':
            port=Port(drops=(15,54))
            before=world
            world=sg.run(port,io.StringIO(),key,world)
            if key in 'AW':
                self.assertAlmostEqual(abs(world.yaw-before.yaw),.40,delta=.04)
            else:
                a,b=sg.directions[key]
                lead=sg.LEAD[key]
                # Commands are relative to the heading at each new start.
                dx,dy=world.x-before.x,world.y-before.y
                c,s=math.cos(before.yaw),math.sin(before.yaw)
                self.assertAlmostEqual(c*dx+s*dy,(.5-lead)*a,delta=.01)
                self.assertAlmostEqual(-s*dx+c*dy,(.5-lead)*b,delta=.01)
            self.assertEqual(port.writes[-1],sg.zero)
        self.assertLess(math.hypot(world.x,world.y),.04)

    def test_stop_can_confirm_latched_fault(self):
        port=Port(fault_at=15)
        with self.assertRaisesRegex(RuntimeError,'controller not ready'):
            sg.run(port,io.StringIO(),'L',sg.origin)
        self.assertGreaterEqual(port.n,20)
        self.assertEqual(port.writes[-4:],[sg.zero]*4)
        before=len(port.writes)
        with self.assertRaisesRegex(RuntimeError,'controller not ready'):
            sg.run(port,io.StringIO(),'R',sg.origin)
        self.assertEqual(before,len(port.writes))

    def test_burst_loss_stops(self):
        port=Port(drops=(14,15))
        with self.assertRaisesRegex(RuntimeError,'repeated missing'):
            sg.run(port,io.StringIO(),'F',sg.origin)
        self.assertEqual(port.writes[-1],sg.zero)

    def test_wrap_and_reset(self):
        port=Port()
        a=sg.sample(port,io.StringIO())._replace(up=2**32-20,counts=(0,2**32-10,10))
        b=a._replace(up=30,counts=(0,10,2**32-10))
        x,y,_,ms,enc=sg.advance(a,b)
        self.assertTrue(enc)
        self.assertEqual(ms,50)
        self.assertGreater(x,0)
        self.assertLess(abs(y),1e-6)
        with self.assertRaises(RuntimeError):
            sg.advance(b,a)


if __name__=='__main__':
    unittest.main()
