#!/usr/bin/env python3
"""落地短测。每段检查零速、反馈连续性和停车结果。"""
import math
import csv, os, sys, time, signal, threading, serial, re, statistics
stages={'low':(.19,.18,.75),'mid':(.28,.28,1.2),'fast':(.38,.38,1.6),'high':(.5,.5,2.)}
if sys.argv[1:] == ['--ground-ready']:
    tests=[('forward',.28,0,0),('back',-.28,0,0)]
elif len(sys.argv)==3 and sys.argv[1]=='--ground-ready' and sys.argv[2] in stages:
    x,y,w=stages[sys.argv[2]]
    tests=[('forward',x,0,0),('back',-x,0,0),('left',0,y,0),('right',0,-y,0),
           ('ccw',0,0,w),('cw',0,0,-w)]
else:
    sys.exit('Clear space, keep power switch accessible, pass --ground-ready')
port=os.getenv('BASE_PORT','/dev/ttyUSB0')
p=serial.Serial(port,115200,timeout=.09,write_timeout=.08)
if hasattr(signal, 'SIGHUP'):
    signal.signal(signal.SIGHUP, signal.SIG_IGN)
zero=b'V,0,0,0\n'
def stop():
    for _ in range(8):
        p.write(zero)
        time.sleep(.025)
baseline=None
def sample():
    global baseline
    line=p.readline()
    if line.startswith(b'O,'): line=p.readline()
    line=line.decode().strip()
    if not line.startswith('D,') or 'fault=0,' not in line or not re.search(',imu=[023],',line):
        raise RuntimeError(line)
    status=line.split(",bad=")[1].split(",age=")[0]
    if baseline is None:baseline=status
    if baseline!=status:raise RuntimeError(line)
    v=tuple(map(float,line.split('V=')[1].split(',')[0].split('/')))
    motors=[tuple(map(float,w.split('=')[1].replace('%','').split('/'))) for w in line.split(',M')[1:]]
    if len(motors)!=3 or not all(len(m)==4 and all(map(math.isfinite,m)) and
                                   abs(m[2])<=100 for m in motors):
        raise RuntimeError('bad motor feedback: '+line)
    return v,motors
def stationary():
    v,m=sample()
    if any(v) or any(abs(b)>4 or c for a,b,c,d in m): raise RuntimeError('not stationary')
    return v,m
path=time.strftime('ground_%Y%m%d_%H%M%S.csv')
print(path,flush=True)
with open(path,'x',buffering=1) as f:
    out=csv.writer(f)
    out.writerow(['action','ms','motor','target','rpm','pwm','delta'])
    try:
        stop()
        p.reset_input_buffer()
        p.readline()
        for name,x,y,w in tests:
            time.sleep(.9)
            p.reset_input_buffer()
            p.readline()
            for _ in range(5):
                stationary()
            rows=[]
            guard=threading.Timer(.4,stop)
            guard.start()
            try:
                start=time.monotonic()
                p.write(('V,%.3f,%.3f,%.3f\n'%(x,y,w)).encode())
                while time.monotonic()-start<.38:
                    v,m=sample()
                    elapsed=round((time.monotonic()-start)*1000)
                    if v!=(x,y,w):
                        if elapsed<85 and not any(v):continue
                        if elapsed>=380 and not any(v):break
                        raise RuntimeError('command mismatch')
                    rows.append(m)
                    for i,r in enumerate(m):out.writerow([name,elapsed,i+1]+list(r))
            finally:
                stop()
                guard.join()
            if len(rows)<5:raise RuntimeError('short sample')
            print(name,len(rows),[(a[0],round(statistics.mean(r[i][1] for r in rows[-4:]),1),round(statistics.mean(r[i][2] for r in rows[-4:]),1)) for i,a in enumerate(rows[-1])],flush=True)
            if any(abs(a[0])>15 and all(abs(r[i][1])<5 for r in rows[-3:])
                   for i,a in enumerate(rows[-1])): raise RuntimeError('wheel stalled')
        time.sleep(.6)
        p.reset_input_buffer()
        p.readline()
        print('final',stationary())
    finally:
        stop()
        p.close()
