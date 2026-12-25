#!/usr/bin/env python3
"""Single wheel pulse batch. Default is a dry run, with no serial access."""
import csv
import math
import os
from pathlib import Path
import statistics
import sys
import time

ZERO = b'V,0,0,0\n'
# Preserve the original 24-point experiment for comparisons. Custom pulses are independent.
PLAN = [(i, sign*d) for d in (82, 84, 86, 88, 90)
        for i in (1, 2, 3) if i != 2 or d <= 84 for sign in (1, -1)]

class Bench:
    def __init__(self, port):
        self.port = port
        self.status = None
        self.peaks = None

    def read(self):
        line = self.port.readline()
        if line.startswith(b'O,'):
            line = self.port.readline()
        if not line.startswith(b'D,'):
            raise RuntimeError('missing feedback')
        data = dict(pair.split('=', 1) for pair in line.decode().strip().split(',')[1:])
        if data.get('lift') != '1' or data['gcal'] != '2' or data['dirtest'] != '0':
            raise RuntimeError('single wheel firmware required')
        if data['fault'] != '0' or data['imu'] not in ('0','2','3') or any(map(float,data['V'].split('/'))):
            raise RuntimeError('fault, calibration or another command')
        status = tuple(data[k] for k in ('bad','err','ov'))
        if self.status is not None and status != self.status:
            raise RuntimeError('serial error')
        self.status = status
        c = list(map(int,data['ccr'].split('/')))
        r = [float(data['M%d'%i].split('/')[1]) for i in (1,2,3)]
        if len(c)!=3 or max(map(abs,c))>1000 or not all(map(math.isfinite,r)):
            raise RuntimeError('bad feedback')
        self.peaks = [float(x) for x in data['pk'].split('/')] if 'pk' in data else None
        if self.peaks is not None and (len(self.peaks)!=3 or
                not all(math.isfinite(x) and x>=0 for x in self.peaks)):
            raise RuntimeError('invalid peak feedback')
        return c,r

    def settle(self):
        count = 0
        for _ in range(65):
            c,r = self.read()
            count = count+1 if not any(c) and max(map(abs,r))<4 else 0
            if count >= 18:
                return
        raise RuntimeError('not stationary')

    def pulse(self, motor, duty, log):
        if motor not in (1,2,3) or not 1<=abs(duty)<=1000:
            raise ValueError('invalid wheel or permille')
        speeds = []
        peak = 0.0
        reporting = self.peaks is not None
        target = [0,0,0]
        target[motor-1] = duty
        try:
            self.port.write(('LIFT,%d,%+04d\n'%(motor,duty)).encode())
            for frame in range(12):
                c,r = self.read()
                if reporting and self.peaks is None:
                    raise RuntimeError('missing pulse peaks')
                # Before the first active frame pk still belongs to the previous pulse.
                if any(c) or speeds:
                    peak = max(peak,abs(r[motor-1]),(self.peaks or [0]*3)[motor-1])
                log.writerow([time.time(),motor,duty,frame]+c+r+(self.peaks or ['']*3))
                if not any(c):
                    if speeds:
                        break
                    if frame >= 2:
                        raise RuntimeError('no response')
                    continue
                if any(abs(x-y)>1 for x,y in zip(c,target)) or any(c[i] for i in range(3) if not target[i]):
                    raise RuntimeError('wrong output')
                if any(abs(r[i])>4 for i in range(3) if not target[i]):
                    raise RuntimeError('inactive wheel moving')
                if r[motor-1]*duty < -4*abs(duty):
                    raise RuntimeError('wrong direction')
                speeds.append(r[motor-1])
        finally:
            for _ in range(4):
                self.port.write(ZERO)
                time.sleep(.025)
            self.settle()
        if not 6<=len(speeds)<=9 or abs(statistics.mean(speeds[-4:]))<5:
            raise RuntimeError('invalid sample or stall')
        return [motor,duty,len(speeds),statistics.mean(speeds[-4:]),
                statistics.pstdev(speeds[-4:]),peak]

def batch(root, port=None):
    summary = root/'lift_summary.csv'
    done = set()
    if summary.exists():
        with summary.open() as f:
            for row in csv.DictReader(f):
                m,d = int(row['motor']),int(row['permille'])
                done.add((m,d))
    remaining = [(m,d) for m,d in PLAN if (m,d) not in done]
    if port is None:
        return remaining
    if not remaining:
        return []
    b = Bench(port)
    port.reset_input_buffer()
    port.readline()
    b.settle()
    with summary.open('a',newline='',buffering=1) as f, (root/'lift_frames_pk.csv').open('a',newline='',buffering=1) as raw:
        out,log = csv.writer(f),csv.writer(raw)
        if not f.tell():
            out.writerow(['motor','permille','frames','tail_mean','tail_sd','peak'])
        if not raw.tell():
            log.writerow(['time','motor','permille','frame','ccr1','ccr2','ccr3','rpm1','rpm2','rpm3','pk1','pk2','pk3'])
        for m,d in remaining:
            row = b.pulse(m,d,log)
            out.writerow(row)
            f.flush()
            print(row,flush=True)
    return batch(root)

if __name__=='__main__':
    root = Path(__file__).resolve().parents[1]/'calibration/lift_batch_v1'
    if len(sys.argv)==4 and sys.argv[1]=='--lifted-ready':
        motor,duty=map(int,sys.argv[2:])
        if motor not in (1,2,3) or not 1<=abs(duty)<=1000:
            sys.exit('Expected wheel 1..3 and nonzero signed permille in [-1000,1000]')
        import serial
        with serial.Serial(os.getenv('BASE_PORT','/dev/ttyUSB0'),115200,timeout=.12,
                           write_timeout=.1,exclusive=True) as p:
            b=Bench(p)
            p.reset_input_buffer()
            p.readline()
            b.settle()
            print(b.pulse(motor,duty,csv.writer(sys.stdout)))
    elif sys.argv[1:]==['--lifted-ready']:
        import serial
        root.mkdir(parents=True, exist_ok=True)
        with serial.Serial(os.getenv('BASE_PORT','/dev/ttyUSB0'),115200,timeout=.12,
                           write_timeout=.1,exclusive=True) as p:
            print('pending',batch(root,p))
    elif not sys.argv[1:]:
        print('planned',batch(root))
    else:
        sys.exit('usage: lift_batch.py [--lifted-ready [WHEEL SIGNED_PERMILLE]]')
