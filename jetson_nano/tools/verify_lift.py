"""Use saved single-wheel measurements, validate and check a bounded trim."""
import csv
import math
import os
import statistics
import sys
from pathlib import Path
from lift_batch import Bench
sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from calibration.fit_single_wheel import pool, interp

TARGET = 285
ROOT = Path(__file__).resolve().parents[1]
KEYS = [(m,s) for m in range(1,4) for s in (1,-1)]

def fit(root):
    points = {k:[] for k in KEYS}
    for sub in ('lift_batch_v1','lift_extend_300'):
        with (root/sub/'lift_summary.csv').open() as f:
            for row in csv.DictReader(f):
                m,d = int(row['motor']),int(row['permille'])
                s = 1 if d>0 else -1
                v = float(row['tail_mean'])*s
                if not (0<v<=float(row['peak']) and math.isfinite(float(row['peak'])) and 6<=int(row['frames'])<=9):
                    raise ValueError(row)
                points[m,s].append((abs(d),v))
    return {k:pool(v) for k,v in points.items()}

def command(curve, target):
    return round(interp([(r,d) for d,r in curve],target))

def run(root, port=None):
    curves=fit(root)
    plan={k:command(c,TARGET) for k,c in curves.items()}
    if port is None:
        return plan
    b=Bench(port)
    port.reset_input_buffer()
    port.readline()
    b.settle()
    if b.peaks is None:
        raise RuntimeError('firmware lacks pk')
    dest=root/'verify_285'
    dest.mkdir(exist_ok=True)
    results=dest/'results.csv'
    done={}
    if results.exists():
        with results.open() as f:
            for row in csv.DictReader(f):
                d=int(row['permille'])
                done[int(row['motor']),1 if d>0 else -1,int(row['pass'])]=(
                    abs(d),abs(float(row['tail_mean'])),float(row['peak']))
    with results.open('a',newline='',buffering=1) as f, (dest/'frames.csv').open('a',newline='',buffering=1) as raw:
        out,log=csv.writer(f),csv.writer(raw)
        if not f.tell():
            out.writerow(['pass','motor','permille','frames','tail_mean','tail_sd','peak','error_abs'])
        if not raw.tell():
            log.writerow(['time','motor','permille','frame','ccr1','ccr2','ccr3','rpm1','rpm2','rpm3','pk1','pk2','pk3'])
        for n in (1,2):
            for m,s in KEYS:
                if (m,s,n) in done:
                    continue
                d=plan[m,s]
                if n==2:
                    prev,v,peak=done[m,s,1]
                    c=curves[m,s]
                    # Offset the fitted curve by measured bias, within sampled duties.
                    goal=max(c[0][1],min(c[-1][1],interp(c,prev)+TARGET-v))
                    d=max(prev-1,min(prev+1,command(c,goal)))
                if b.peaks is None:
                    raise RuntimeError('lost peak reporting')
                r=b.pulse(m,s*d,log)
                if b.peaks is None or b.peaks[m-1]<=0:
                    raise RuntimeError('no pulse peak')
                row=[n]+r+[abs(abs(r[3])-TARGET)]
                out.writerow(row)
                f.flush()
                done[m,s,n]=(d,abs(r[3]),r[-1])
                print(row,flush=True)
    for n in (1,2):
        errors=[abs(v-TARGET) for (m,s,p),(d,v,peak) in done.items() if p==n]
        print('pass',n,'count',len(errors),'MAE',statistics.mean(errors) if errors else None)
    return done

if __name__=='__main__':
    if not sys.argv[1:]:
        print(run(ROOT/'calibration'))
    elif sys.argv[1:]==['--lifted-ready']:
        import serial
        with serial.Serial(os.getenv('BASE_PORT','/dev/ttyUSB0'),115200,timeout=.12,
                           write_timeout=.1,exclusive=True) as port:
            run(ROOT/'calibration',port)
    else:
        sys.exit('usage: verify_lift.py [--lifted-ready]')
