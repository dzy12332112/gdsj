"""Rebuild single-wheel lookup and independent validation from pulse logs."""
from pathlib import Path
import csv
from statistics import mean, pstdev
from collections import defaultdict
from math import ceil, floor, isclose

ROOT = Path(__file__).resolve().parent

def read(folder, name):
    with (ROOT / folder / ('lift_'+name+'.csv')).open() as f:
        return list(csv.DictReader(f))

def samples(folder):
    frames = read(folder, 'frames')
    for row in read(folder, 'summary'):
        m, d = row['motor'], row['permille']
        values = [float(f['rpm'+m]) for f in frames if f['motor']==m and
                  f['permille']==d and int(f['ccr'+m])]
        # An interrupted pulse may precede the final complete one.
        values = values[-int(row['frames']):]
        if len(values)!=int(row['frames']) or not 6<=len(values)<=9:
            raise ValueError(row)
        actual = mean(values[-4:]), pstdev(values[-4:]), max(map(abs, values))
        if not all(isclose(a,float(row[k]),abs_tol=1e-6)
                   for a,k in zip(actual,('tail_mean','tail_sd','peak'))):
            raise ValueError(row)
        sign = 1 if int(d)>0 else -1
        yield (int(m),sign), abs(int(d)), sign*actual[0]

def pool(points):
    groups=[]
    for d,r in sorted(points):
        groups.append([(d,r)])
        while len(groups)>1 and mean(y for x,y in groups[-2])>=mean(y for x,y in groups[-1]):
            last=groups.pop()
            groups[-1].extend(last)
    return [(mean(d for d,r in g),mean(r for d,r in g)) for g in groups]

def interp(points, x):
    for (a,b),(c,d) in zip(points,points[1:]):
        if a<=x<=c:
            return b+(x-a)*(d-b)/(c-a)
    raise ValueError('outside measured range')

def main():
    raw=defaultdict(list)
    for folder in ('lift_batch_v1','lift_extend_300'):
        for key,d,r in samples(folder):
            raw[key].append((d,r))
    keys=[(i,s) for i in (1,2,3) for s in (1,-1)]
    curves={k:pool(raw[k]) for k in keys}
    lo=ceil(max(c[0][1] for c in curves.values()))
    hi=floor(min(c[-1][1] for c in curves.values()))
    with (ROOT/'single_wheel_lookup.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow(['rpm']+['M%d_%s_pct'%(m,'pos' if s>0 else 'neg') for m,s in keys])
        for x in range(lo,hi+1):
            w.writerow([x]+[round(k[1]*interp([(r,d) for d,r in curves[k]],x)/10,3) for k in keys])
    errors=[]
    with (ROOT/'single_wheel_check.csv').open('w',newline='') as f:
        w=csv.writer(f)
        w.writerow(['motor','signed_permille','predicted_rpm','measured_rpm','abs_error_rpm'])
        for k,d,r in samples('lift_verify_270'):
            pred=interp(curves[k],d)
            errors.append(abs(pred-r))
            w.writerow([k[0],k[1]*d,round(k[1]*pred,3),round(k[1]*r,3),round(errors[-1],3)])
    print(sum(map(len,raw.values())),lo,hi,len(errors),mean(errors),max(errors))

if __name__=='__main__':
    main()
