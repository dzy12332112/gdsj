"""Fit bounded M1 tracking correction from matched single-wheel pulses.

Use measurements only for the incremental correction, never as loaded feedforward.
Run on the development PC; no device access.
"""
import argparse
import csv
import json
import math
from itertools import combinations
from pathlib import Path
from statistics import median

HERE = Path(__file__).resolve().parents[1]
ROOT = HERE / 'calibration/lift80'
HEADER = HERE.parent / 'stm32_f407/Core/Inc/m1_fit.h'


def read_run(root, duration):
    with (root/'rpm.csv').open() as f:
        rows = list(csv.DictReader(f))
    with (root/'samples.jsonl').open() as f:
        samples = [json.loads(line) for line in f if line.strip()]
    if len(rows) != len(samples):
        raise ValueError('sample count mismatch')
    table = {}
    for r, sample in zip(rows, samples):
        m, d = int(r['motor']), int(r['permille'])
        v, sd = float(r['tail_rpm']), float(r['sd_rpm'])
        n = int(r['frames'])
        raw = sample['motors'][m-1]
        if ((m,d) in table or r['valid'] != '1' or m not in (1,2,3)
                or not 80 <= abs(d) <= 800 or not math.isfinite(v) or v*d <= 0
                or not math.isfinite(sd) or sd < 0 or abs(n-duration//50)>1
                or sample['spec'] != [m-1,d] or n != sample['samples']
                or raw['rpm'] != v or raw['sd'] != sd or not raw['pin_edges']
                or abs(raw['pwm']-d/10) > .11):
            raise ValueError('invalid sample: %s' % r)
        table[m,d] = abs(v), sd
    return table


def matched(table, sign, recheck=False):
    # Keep complete triples. A non-monotone segment must not be inverted.
    for d in sorted(abs(d) for m,d in table if m == 1 and sign*d > 0):
        if any((i,d*sign) not in table for i in (2,3)):
            continue
        triple = [table[i,d*sign] for i in (1,2,3)]
        v, a, b = [x[0] for x in triple]
        reason = 'ok'
        if not recheck and sign < 0 and 175 <= d <= 275:
            reason = 'unstable_reverse_400ms'
        elif recheck and d>425:
            reason = 'drop_at_45pct'
        elif any(sd > .12*x for x,sd in triple):
            reason = 'high_variation'
        yield d, v, (a+b)/2, reason


def estimate(points):
    clean = [(d,v,ref) for d,v,ref,why in points if why == 'ok']
    if len(clean) < 6:
        raise ValueError('not enough paired measurements')
    # Median pairwise slope (duty fraction / RPM). Avoid adjacent noisy steps.
    slopes = [(b-a)*.001/(y-x) for (a,x,_),(b,y,_) in combinations(clean,2)
              if b-a >= 50 and y>x]
    if not slopes:
        raise ValueError('no positive response')
    slope = median(slopes)
    # A typical same-duty lag bounds the incremental correction. No cumulative boost.
    lag = max(0., median(ref-v for d,v,ref in clean))
    return slope, min(.02, lag*slope), len(clean), lag


def fit(root, header=None):
    table = read_run(root,400)
    latest = read_run(root/'m1_recheck',400)
    runs = [('original',400,table),('recheck',400,
            {**{k:v for k,v in table.items() if k[0]!=1},**latest})]
    if (root/'long600/rpm.csv').exists():
        runs.append(('validation',600,read_run(root/'long600',600)))
    params = []
    with (root/'m1_pairs.csv').open('w',newline='') as f:
        w = csv.writer(f)
        w.writerow(['run','ms','signed_permille','M1_abs_rpm','M23_mean_abs_rpm','gap_rpm','quality'])
        for sign in (1,-1):
            for label,ms,run in runs:
                pairs = list(matched(run,sign,label!='original'))
                for d,v,ref,q in pairs:
                    w.writerow([label,ms,d*sign,v,round(ref,3),round(ref-v,3),q])
                # Fit only after the motor was serviced.
                if label == 'recheck':
                    p = estimate(pairs)
                    params.append(p)
                    print('M1 %+d: gain %.8f, ceiling %.4f pp, n=%d, gap %.2f RPM'
                          % (sign,p[0],100*p[1],p[2],p[3]))
    if header:
        lines = ['#pragma once','// 由 jetson_nano/tools/fit_m1.py 生成。',
                 '// M1 正、反转各一列。M1_TRACK_GAIN 为每落后 1 转/分增加的占空比，M1_TRACK_CAP 为附加占空比上限。']
        for j,name in enumerate(('M1_TRACK_GAIN','M1_TRACK_CAP')):
            lines.append('#define '+name+' {'+', '.join('%.9ff'%p[j] for p in params)+'}')
        header.write_bytes(('\n'.join(lines)+'\n').encode('utf-8'))
    return params


def fit_secured(root,header=None):
    """Only paired, replayed samples from the new installation, no old data."""
    from review_batch80 import review
    from batch_lift80 import key
    from lift80 import LEVELS
    done=review(root)
    with (root/'measurements.csv').open() as f:
        info={r['id']:r for r in csv.DictReader(f)}
    params=[]
    with (root/'fit_pairs.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow(['signed_permille','M1_rpm','M23_mean_rpm','quality'])
        for sign in (1,-1):
            points=[]
            for duty in LEVELS:
                ids=[key(('p%d'%ms,m,sign*duty)) for ms in (400,600) for m in (1,2,3)]
                if not all(k in done for k in ids):
                    continue
                speeds=[done[k]*sign for k in ids]
                bad=any(x<=0 or float(info[k]['sd_rpm'])>.12*x for k,x in zip(ids,speeds))
                bad|=any(abs(a-b)>.15*max(a,b) for a,b in zip(speeds[:3],speeds[3:]))
                bad|=any(float(info[k]['M1_net_over_raw'] or 0)<.98 for k in ids[::3])
                v,a,b=[(x+y)/2 for x,y in zip(speeds[:3],speeds[3:])]
                p=(duty,v,(a+b)/2,'unstable' if bad else 'ok')
                w.writerow([sign*duty,*p[1:]])
                points.append(p)
            # Do not extrapolate high-speed gaps into the 250 RPM correction.
            # Keep the per-direction ceilings used for the physical A/B run.
            gain,cap,n,lag=estimate(points)
            tested = .004359184 if sign>0 else .000612603
            params.append((gain,min(cap,tested),n,lag))
    print('paired fits',params)
    if header:
        # M2/M3 are references only. Missing high-speed reference samples
        # cannot invalidate the independent, complete M1 sweep and A/B trials.
        from batch_lift80 import plan
        if any(key(j) not in done for j in plan() if j[1]==1) or min(p[2] for p in params)<20:
            raise ValueError('incomplete M1 run or insufficient paired references')
        lines=['#pragma once','// 编码器固定后，配对使用 400 和 600 毫秒的测试数据。',
               '// M1 正、反转各一列。M1_TRACK_GAIN 为每落后 1 转/分增加的占空比，M1_TRACK_CAP 为附加占空比上限。']
        for j,name in enumerate(('M1_TRACK_GAIN','M1_TRACK_CAP')):
            lines.append('#define '+name+' {'+', '.join('%.9ff'%p[j] for p in params)+'}')
        header.write_bytes(('\n'.join(lines)+'\n').encode('utf-8'))


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--write-header', action='store_true')
    parser.add_argument('--batch',type=Path)
    args = parser.parse_args()
    if args.batch:
        fit_secured(args.batch,HEADER if args.write_header else None)
    else:
        fit(ROOT, HEADER if args.write_header else None)
