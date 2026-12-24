import tempfile
from unittest.mock import patch
from pathlib import Path
import lift_batch as b
class Port:
    def __init__(self):
        self.left=0
        self.commands=[]
        self.version=1
        self.peak=250
    def reset_input_buffer(self): pass
    def write(self,data):
        if data==b.ZERO:
            self.left=0
            return
        assert len(data) in (12,13)
        self.commands.append(data)
        _,m,d=data.decode().split(',')
        self.i=int(m)-1
        self.d=int(d)
        self.left=8
    def readline(self):
        c=[0]*3
        r=[0]*3
        if self.left:
            c[self.i]=self.d
            r[self.i]=self.peak if self.d>0 else -self.peak
            self.left-=1
        return ('D,lift=%d,gcal=2,dirtest=0,fault=0,imu=3,V=0/0/0,bad=0,err=0,ov=0,ccr=%d/%d/%d,M1=0/%d/0/0,M2=0/%d/0/0,M3=0/%d/0/0\n'%tuple([self.version]+c+r)).encode()

def fail(root,p,reason):
    try: b.batch(root,p)
    except RuntimeError as e: assert reason in str(e)
    else: raise AssertionError(reason)

with tempfile.TemporaryDirectory() as temp, patch('time.sleep'), patch('builtins.print'):
    root=Path(temp)
    p=Port()
    p.version=0
    fail(root,p,'firmware')
    assert not p.commands
    p.version=1
    # Bad data still aborts the batch and uncompleted samples can be retried.
    p.peak=250
    original=p.readline
    p.readline=lambda: original().replace(b'lift=1,', b'lift=1,pk=-1/0/0,')
    fail(root,p,'invalid peak')
    assert len(b.batch(root))==24
    p=Port()
    p.peak=1150
    original=p.readline
    p.readline=lambda: original().replace(b'lift=1,', b'lift=1,pk=1200/0/0,')
    assert b.batch(root,p)==[]
    assert len(p.commands)==24 and p.commands[0]==b'LIFT,1,+082\n'
    assert b.batch(root,p)==[] and len(p.commands)==24
    assert '1200.0' in (root/'lift_frames_pk.csv').read_text()
    import csv,io
    rig=b.Bench(p)
    log=csv.writer(io.StringIO())
    for duty in (1000,-1000):
        result=rig.pulse(2,duty,log)
        assert result[1]==duty and abs(result[3])==1150
        assert p.commands[-1]==('LIFT,2,%+d\n'%duty).encode()
    for duty in (-1001,0,1001):
        try: rig.pulse(1,duty,log)
        except ValueError: pass
        else: raise AssertionError('invalid duty accepted')
    assert len(p.commands)==26
print('OK: 24 pulses, high RPM, full duty, bad feedback, resume, firmware check')
