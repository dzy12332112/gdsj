"""Fit signed unloaded wheel speed maps. Never sends commands to hardware."""
import csv
import statistics as st
from collections import defaultdict
from pathlib import Path

root = Path(__file__).resolve().parent

def load_runs(path):
    groups = defaultdict(list)
    with path.open(newline='') as f:
        for row in csv.DictReader(f):
            if row['status'] != 'complete':
                continue
            duty = round(abs(float(row['pwm_pct'])))
            if duty < 6:
                continue
            sign = {'A': 1, 'C': -1}[row['action']]
            key = (int(row['motor']), sign, duty, row['run'])
            groups[key].append((int(row['frame']), sign * float(row['rpm'])))
    result = defaultdict(list)
    for (motor, sign, duty, run), frames in groups.items():
        frames.sort()
        if not 6 <= len(frames) <= 9 or frames[-1][0]-frames[0][0]+1 != len(frames):
            raise ValueError((motor, sign, duty, run))
        speed = st.mean(v for _,v in frames[-4:])
        if speed <= 0:
            raise ValueError('unexpected rotation or stall')
        result[motor, sign, duty].append(speed)
    return result

def interpolate(points, target):
    for (x0,y0),(x1,y1) in zip(points,points[1:]):
        if x0 <= target <= x1:
            return y0 + (target-x0)*(y1-y0)/(x1-x0)
    raise ValueError('outside measured range')

def main():
    train = load_runs(root/'lifted_20261223.csv')
    test = load_runs(root/'lifted_20261223_162907.csv')
    errors, curves = [], {}
    with (root/'lifted_validation.csv').open('w',newline='') as f:
        w = csv.writer(f)
        w.writerow(['motor','signed_command_pct','train_tail_rpm','held_out_rpm','abs_error_rpm'])
        for key in sorted(train):
            motor,sign,duty = key
            expected = st.mean(train[key])
            for actual in test[key]:
                err = abs(expected-actual)
                errors.append(err)
                w.writerow([motor,sign*duty,round(expected*sign,2),round(actual*sign,2),round(err,2)])
            curves.setdefault((motor,sign),[]).append((st.median(train[key]+test[key]),duty))
    if len(curves)!=6 or any(len(c)<2 or any(b[0]<=a[0] for a,b in zip(c,c[1:])) for c in curves.values()):
        raise ValueError('missing or nonmonotone data')
    lo = max(c[0][0] for c in curves.values())
    hi = min(c[-1][0] for c in curves.values())
    with (root/'lifted_lookup.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow(['abs_rpm']+['M%d_%s_pct'%(m,'pos' if s>0 else 'neg') for m,s in curves])
        for target in range(int(lo)+1,int(hi)+1):
            w.writerow([target]+[round(s*interpolate(c,target),3) for (m,s),c in curves.items()])
    print(len(errors),st.mean(errors),max(errors),lo,hi)

if __name__=='__main__':
    main()
