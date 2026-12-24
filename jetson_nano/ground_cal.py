#!/usr/bin/env python3
import math
import re, time, signal, sys, serial, os, statistics as st, csv
from collections import deque
patterns=dict(F=(0,1,-1),B=(0,-1,1),L=(1,-.5,-.5),R=(-1,.5,.5),A=(1,1,1),C=(-1,-1,-1))
lifted=sys.argv[1:2]==['--lifted-ready']
if (len(sys.argv) not in (3,4) or sys.argv[1] not in ('--ground-ready','--lifted-ready')
        or not sys.argv[2].isdigit() or not 1<=int(sys.argv[2])<=100
        or (len(sys.argv)==4 and sys.argv[3] not in patterns)):
    sys.exit('usage: python3 ground_cal.py (--ground-ready|--lifted-ready) PERCENT [F|B|L|R|A|C]')
pct=int(sys.argv[2])
actions=sys.argv[3] if len(sys.argv)==4 else ('AC' if lifted else 'FBLRAC')
if hasattr(signal, 'SIGHUP'):
    signal.signal(signal.SIGHUP, signal.SIG_IGN)
p=serial.Serial(os.getenv('BASE_PORT','/dev/ttyUSB0'),115200,timeout=.12,write_timeout=.1,exclusive=True)
base=None
def stop():
    for i in range(4):
        p.write(b'V,0,0,0\n')
        time.sleep(.025)
def read():
    global base
    line=p.readline()
    if line.startswith(b'O,'):line=p.readline()
    line=line.decode().strip()
    if not re.search(',imu=[023],',line) or 'dirtest=0,gcal=2,' not in line or 'fault=0,' not in line:raise RuntimeError(line)
    status=line.split('bad=')[1].split(',age=')[0]
    if base is None:base=status
    if base!=status: raise RuntimeError(line)
    c=list(map(int,line.split('ccr=')[1].split(',')[0].split('/')))
    r=[float(m.split('/')[1]) for m in line.split(',M')[1:]]
    if len(c)!=3 or max(map(abs,c))>1000 or len(r)!=3 or not all(map(math.isfinite,r)):
        raise RuntimeError('invalid feedback: '+line)
    return c,r,'imu=2,' in line
def rest():
    count=0
    for _ in range(65):
        c,r,ok=read()
        count=count+1 if not any(c) and max(map(abs,r))<4 else 0
        if count>=18:return
    raise RuntimeError('not settled')
name=time.strftime(('lifted_' if lifted else 'floor_')+'%Y%m%d_%H%M%S')
print(name,flush=True)
try:
    with open(name+'.csv','x',newline='') as raw,open(name+'_summary.csv','x',newline='') as summary:
        a,b=csv.writer(raw),csv.writer(summary)
        a.writerow(['action','frame','imu_ok','motor','pwm_pct','rpm'])
        b.writerow(['action','motor','pwm_pct','tail_mean_rpm','tail_sd','peak_abs_rpm'])
        p.readline()
        stop()
        rest()
        for k in actions:
            rows=[]
            try:
                p.write(('CAL,%s,%02d\n'%(k,pct)).encode())
                for n in range(12):
                    c,r,ok=read()
                    if not any(c):
                        if rows: break
                        if n>=2:raise RuntimeError('no response')
                        continue
                    if any(abs(x-pct*10*y)>1 for x,y in zip(c,patterns[k])):raise RuntimeError(c)
                    rows.append(r)
                    for i in range(3):a.writerow([k,n,int(ok),i+1,c[i]/10,r[i]])
            finally:stop()
            rest()
            if not 6<=len(rows)<=9:raise RuntimeError('invalid samples')
            if lifted and any(y*st.mean(v[-4:]) < -4 for y,v in zip(patterns[k],zip(*rows))):
                raise RuntimeError('direction mismatch')
            for i,v in enumerate(zip(*rows)):
                b.writerow([k,i+1,patterns[k][i]*pct,round(st.mean(v[-4:]),2),round(st.pstdev(v[-4:]),2),max(map(abs,v))])
            raw.flush();summary.flush()
            print(k,[round(st.mean(x),1) for x in zip(*rows[-4:])],flush=True)
finally:
    stop()
    p.close()
