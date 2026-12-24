"""Replay measured M2 encoder intervals against two compiled PID controllers.

Input is 20 Hz telemetry, not a complete trace of the 100 Hz control loop.
Use each interval mean for the first four ticks adjusted to preserve the
observed fifth tick. Outputs are open-loop controller comparisons only.
"""
import csv
import ctypes as ct
from pathlib import Path
import json
import statistics
import sys

ROOT = Path(__file__).resolve().parents[2]
CAL = ROOT.parent / 'jetson_nano' / 'calibration'
CASES = [('6359577','Z1'),('6563911','Z2'),('6541810','C'),('6252074','B')]


def controller(path):
    fn = ct.CDLL(str(Path(path).resolve())).PID_Step
    fn.argtypes = [ct.c_uint,ct.c_float,ct.c_float,ct.c_int,ct.c_int,ct.c_float]
    fn.restype = ct.c_float
    return fn


def intervals(suffix, action):
    prev = None
    for line in (CAL / ('short_179809'+suffix+'.jsonl')).read_text().splitlines():
        d = dict(k.split('=',1) for k in json.loads(line)[2].split(',')[1:])
        x,y,_ = map(float,d['V'].split('/'))
        n,t = int(d['sum'].split('/')[1]),int(d['up'])
        if x<-.09 and ((action.startswith('Z') and y<-.09) or
                        (action=='C' and y>.09) or (action=='B' and abs(y)<.09)):
            assert t-prev[1]==50 and d['fault']=='0'
            ref,last = map(float,d['M2'].split('/')[:2])
            delta = (n-prev[0]+2**31)%2**32-2**31
            mean = delta*1200/7480.8
            yield ref,mean,last
        prev = (n,t)


def replay(fn, ref, mean, last, first):
    if first:
        # The first active frame follows the command, not a full interval.
        return -100*fn(1,ref,last,1,1,.01)
    other=(5*mean-last)/4
    out=[-100*fn(1,ref,r,1,1,.01) for r in [other]*4+[last]]
    assert all(0<=v<=100 for v in out)
    return statistics.mean(out)


if __name__=='__main__':
    old,new = map(controller,sys.argv[1:3])
    with (CAL/'m2_reverse_replay.csv').open('w',newline='') as f:
        writer=csv.writer(f)
        writer.writerow(['action','elapsed_ms','target_rpm','measured_mean_rpm','measured_last_rpm',
                         'baseline_replay_pwm_pct_abs','candidate_replay_pwm_pct_abs'])
        for suffix,action in CASES:
            for fn in (old,new):
                fn(1,0,0,0,1,.01)
            rows=[]
            for i,(ref,mean,last) in enumerate(intervals(suffix,action)):
                a,b=[replay(fn,ref,mean,last,i==0) for fn in (old,new)]
                writer.writerow([action,i*50,ref,round(mean,2),last,round(a,3),round(b,3)])
                rows.append((i*50,mean,a,b))
            early=[r for r in rows if 50<=r[0]<=200]
            late=[r for r in rows if 250<=r[0]<=500]
            print(action,len(rows),'50-200 ms, 250-500 ms',[[round(statistics.mean(r[k] for r in block),2) for k in (2,3)] for block in (early,late)])
