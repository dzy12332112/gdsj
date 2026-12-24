"""Compare loaded-start logs and replay fixed encoder input through PID builds.

20 Hz serial frames contain the last 10 ms measurement. The other four
samples are approximated from the signed sum. The replay cannot predict motion.
"""
import csv
import itertools
import json
import sys

from replay_m2 import controller, ROOT, CAL


def trials(path):
    records = [dict(s.split('=', 1) for s in json.loads(line)[2].split(',')[1:])
               for line in path.read_text().splitlines()]
    for active, group in itertools.groupby(records, lambda r: any(map(float,r['V'].split('/')))):
        if not active:
            continue
        frames = list(group)
        motors = [m for m in ('M1','M2','M3') if abs(float(frames[0][m].split('/')[0])) > .5]
        if path.name.startswith('short_'):
            assert 'M2' in motors
            yield 'M2', frames
        else:
            assert len(motors) == 1 and motors[0] != 'M3'
            yield motors[0], frames


def compare(motor, frames, fns):
    i = int(motor[1])-1
    profile = 2 if i == 0 else 1
    cpr = (7545.6,7480.8)[i]
    for fn in fns:
        fn(i,0,0,0,profile,.01)
    prev = None
    for frame in frames:
        ref, last = map(float,frame[motor].split('/')[:2])
        cur = int(frame['sum'].split('/')[i])
        seq = [last]
        mean = None
        if prev is not None:
            assert int(frame['up'])-when == 50
            mean = ((cur-prev+2**31)%2**32-2**31)*1200/cpr
            seq = [(mean*5-last)/4]*4+seq
        estimated = []
        for fn in fns:
            for sample in seq:
                duty = fn(i,ref,sample,1,profile,.01)
            estimated.append(round(duty*100,2))
        elapsed = (int(frame['up'])-int(frames[0]['up'])) % 2**32
        yield [frame['m2rev'],motor,ref,elapsed,round(mean,3) if mean is not None else '',
               int(frame['ccr'].split('/')[i])/10,*estimated]
        prev, when = cur, int(frame['up'])


if __name__ == '__main__':
    fns = [controller(ROOT/'build'/('start_v%d.dll'%version)) for version in range(2,9)]
    with (CAL/'loaded_pid_replay.csv').open('w',newline='',encoding='utf-8-sig') as f:
        w = csv.writer(f)
        w.writerow(['日志','实测版本','电机','目标RPM','首个运动帧起算ms','前50ms实测RPM','采样PWM%',
                    *[f'v{v}回放PWM%' for v in range(2,9)]])
        for name in sys.argv[1:]:
            for m, frames in trials(CAL/name):
                for row in compare(m,frames,fns):
                    w.writerow([name,*row])
