import unittest
import tempfile
from pathlib import Path
from unittest.mock import patch
import cal3


class Port:
    def __init__(self, stall=False):
        self.stall=stall
        self.t=1000
        self.cmd=None
        self.n=0
        self.total=[0]*3
        self.writes=[]

    def reset_input_buffer(self):
        pass

    def write(self,b):
        self.writes.append(b)
        self.cmd=None if b==cal3.ZERO else b.decode().strip().split(',')
        self.n=0

    def readline(self):
        self.t+=50
        self.n+=1
        c=[0]*3
        v='0/0/0'
        if self.cmd and self.cmd[0] in ('LIFT','L600') and self.n<=(12 if self.cmd[0]=='L600' else 8):
            c[int(self.cmd[1])-1]=int(self.cmd[2])
        elif self.cmd and self.cmd[0]=='V':
            v='/'.join(self.cmd[1:])
            c=[100,-100,0]
        line=('D,fw=cal3,imu=2,dirtest=0,gcal=2,wd=450/0,fault=0,bad=0,err=0,ov=0,'
              'pk=0/0/0,adc=1180,V='+v+',ccr='+'/'.join(map(str,c)))
        for i,x in enumerate(c):
            count=0 if self.stall else x*5
            self.total[i]=(self.total[i]+count)%2**32
            line+=',M%d=%d/%d/%.1f%%/0'%(i+1,x,count//5,x/10)
        line+=',sum='+('/'.join(map(str,self.total)))
        line+=',up=%d,us=%d,io=%d/7\n'%(self.t,self.t*1000,7 if any(c) else 0)
        return line.encode()


class TestCal(unittest.TestCase):
    def test_v9_refuses_duty_before_write(self):
        import io
        class ClosedPort(Port):
            def readline(self):
                return super().readline().replace(b'gcal=2',b'gcal=3,lift=0,m2rev=9')
        p=ClosedPort()
        runner=cal3.Runner(p,io.StringIO())
        runner.settle()
        for runner.extended in (False,True):
            with self.assertRaisesRegex(RuntimeError,'legacy PWM'):
                runner.measure('old',(1,-100))
        self.assertEqual(p.writes,[])

    def test_570_synthetic_telemetry(self):
        self.check_synthetic_telemetry(570)

    def test_1150_synthetic_telemetry(self):
        self.check_synthetic_telemetry(1150)

    def check_synthetic_telemetry(self, target):
        # No serial access. Model 10 ms timer collection, 50 ms UART publication,
        # and both 16-bit timer and 32-bit accumulator rollover.
        for direction in (1,-1):
            counters=[65500]*3
            totals=[2**32-10 if direction>0 else 10]*3
            prev=None
            for n in range(101):
                if n:
                    for i,cpr in enumerate(cal3.CPR):
                        ticks=target*cpr/6000
                        step=round(n*ticks)-round((n-1)*ticks)
                        nxt=(counters[i]+step)%65536
                        totals[i]=(totals[i]+direction*((nxt-counters[i])%65536))%2**32
                        counters[i]=nxt
                if n%5:
                    continue
                raw=Port().readline().decode().strip().split(',')
                frame=dict(x.split('=',1) for x in raw[1:])
                frame['sum']='/'.join(map(str,totals))
                frame['us']=str((2**32-240000+n*10000)%2**32)
                frame['pk']='/'.join(['%.1f'%target]*3)
                for i in range(3):
                    frame['M%d'%(i+1)]='0/%.1f/0%%/%d'%(direction*target,direction*round(target*cal3.CPR[i]/6000))
                d=cal3.fields('D,'+','.join(k+'='+v for k,v in frame.items()))
                self.assertEqual(d['rpm'],(direction*target,)*3)
                self.assertEqual(d['pk'],(target,)*3)
                if prev:
                    for rpm in cal3.interval(prev,d):
                        self.assertLess(abs(rpm-direction*target),.17)
                prev=d

    def test_wrap(self):
        a=dict(us=4294960000,sum=(0,5,0))
        b=dict(us=42704,sum=(4294967295,6,0))
        self.assertLess(cal3.interval(a,b)[0],0)
        with self.assertRaises(RuntimeError):
            cal3.interval(a,a)

    def test_run(self):
        for mode,n in [('idle',0),('stand',6),('ground',18)]:
            with tempfile.TemporaryDirectory() as root, patch('cal3.time.sleep'), patch('cal3.time.monotonic',side_effect=lambda:p.t/1000):
                p=Port()
                cal3.run(p,Path(root),mode)
                cal3.run(p,Path(root),mode)
                self.assertEqual(len(p.writes),4*n)
                self.assertTrue(all(b==cal3.ZERO for b in p.writes[-3:]))

    def test_stall(self):
        with tempfile.TemporaryDirectory() as root, patch('cal3.time.sleep'):
            p=Port(True)
            with self.assertRaisesRegex(RuntimeError,'stall'):
                cal3.run(p,Path(root),'stand')
            self.assertEqual(p.writes[-3:],[cal3.ZERO]*3)

if __name__=='__main__':
    unittest.main()
