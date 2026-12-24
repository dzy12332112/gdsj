"""Read-only offline comparison of the recorded v8 rear-right start.

Run with paths to the two host PID libraries. The four unobserved ticks in
each 50 ms interval are reconstructed, never treated as physical samples.
"""
import csv
import math
import sys
from pathlib import Path

from replay_loaded import CAL, controller, trials


def tick_counts(net, last, mode):
    remainder = net-last
    if mode == 'mean':
        return [remainder/4]*4+[last]
    if mode == 'even':
        return [round(remainder*(j+1)/4)-round(remainder*j/4) for j in range(4)]+[last]
    early = mode == 'early'
    return ([remainder,0,0,0] if early else [0,0,0,remainder])+[last]


def replay(frames, fns, mode):
    for fn in fns:
        fn(1,0,0,0,1,.01)
    prev = None
    for f in frames:
        ref, _, _, count = f['M2'].split('/')
        vx, vy, wz = map(float, f['V'].split('/'))
        expected = (math.sqrt(.75)*vx-.5*vy+.13*wz)*60/(2*math.pi*.028)
        assert abs(float(ref)-expected) <= .051 and abs(vx)>=abs(vy)
        now = int(f['up'])
        net = int(f['sum'].split('/')[1])
        raw = int(f['m2raw'])
        samples = [int(count)]
        delta = pulses = 0
        if prev is not None:
            assert now-prev[0] == 50
            delta = (net-prev[1]+2**31)%2**32-2**31
            pulses = (raw-prev[2])%2**32
            samples = tick_counts(delta,int(count),mode)
            assert sum(samples)==delta and sum(map(abs,samples))<=pulses
        prev = now,net,raw
        for j,sample in enumerate(samples):
            elapsed = now-int(frames[0]['up'])-10*(len(samples)-1-j)
            pwm = [100*fn(1,float(ref),sample*6000/7480.8,1,1,.01) for fn in fns]
            row = [mode,elapsed,round(math.hypot(vx,vy),4),float(ref),round(expected,3),
                   round(sample*6000/7480.8,3),*map(lambda v:round(v,4),pwm)]
            if j == len(samples)-1:
                row += [float(f['M2'].split('/')[2].rstrip('%')),pulses,delta]
            else:
                row += ['','','']
            yield row


if __name__ == '__main__':
    rev = {'--v9':9,'--v10':10}.get(next(iter(sys.argv[1:]),''),8)
    libs = sys.argv[2:] if rev!=8 else sys.argv[1:]
    if len(libs)!=2:
        raise SystemExit('usage: audit_m2_start.py [--v9|--v10] previous_library current_library')
    fns = [controller(Path(p).resolve()) for p in libs]
    log = 'short_1798104512988.jsonl' if rev==10 else 'short_1798102536308.jsonl'
    [(motor, frames)] = trials(CAL/log)
    assert motor=='M2' and len(frames)==(11 if rev==10 else 7)
    with (CAL/('m2_v%d_audit.csv'%rev)).open('w',newline='',encoding='utf-8-sig') as out:
        w = csv.writer(out)
        w.writerow(['插值方案','相对时间ms','平移指令mps','记录目标RPM','反算目标RPM',
                    '重建反馈RPM','v%d回放PWM%%'%(rev-1),'v%d回放PWM%%'%rev,'实测帧PWM%','区间原始脉冲','区间净计数'])
        for mode in ('mean','even','early','late'):
            rows=list(replay(frames,fns,mode))
            if rev==10:
                assert len(rows)==51 and all(-17.001<=r[7]<=0 for r in rows)
                assert all(r[6]==r[7] for r in rows if r[1]>=400)
                if mode in ('mean','even'):
                    assert rows[15][7] < rows[15][6]-3
            if rev==9:
                assert len(rows)==31 and all(-17.001<=r[7]<=0 for r in rows)
                assert any(r[7]<r[6] for r in rows if 0<r[1]<=150)
            w.writerows(rows)
            print(mode,len(rows),'max abs difference (percentage points)',
                  max(abs(r[6]-r[7]) for r in rows))
    # Independent positive control: does the new branch ever change duty?
    for fn in fns:
        fn(1,0,0,0,1,.01)
    for _ in range(40):
        result=[100*fn(1,-16.,-7.,1,1,.01) for fn in fns]
    print('synthetic steady lag, target -16 RPM, feedback -7 RPM:', result)
