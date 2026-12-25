"""Fit start and rolling PWM separately from recorded ground runs. No I/O to the robot."""
import argparse
import csv
import itertools
import json
import math
from pathlib import Path
from statistics import median

ROOT = Path(__file__).resolve().parents[1]
CPR = (7545.6, 7480.8, 7476.5)
HEADER = ROOT.parent/'stm32_f407/Core/Inc/ground_fit.h'

# Boundary conditions from the v11 host controller at rest and at target.
# Each tuple is (RPM, launch %, rolling %). These are model anchors, not
# additional measurements. No extrapolation to untested high speeds.
ANCHORS = {
    (1,0): [(24,19.436,10.686),(75,24.218,21.053)],
    (1,1): [(24,19.436,11.132),(75,24.281,21.116)],
    (1,2): [(10,16.040,5.544),(24,16.796,8.979),(75,24.484,20.194)],
    (1,3): [(24,16.796,10.075),(75,23.732,15.421)],
    (1,4): [(24,9.251,8.108),(75,23.453,16.105)],
    (1,5): [(24,8.262,7.120),(75,23.835,20.265)],
    (2,3): [(10,4.087,3.515),(48,13.430,10.684)],
    (2,4): [(10,6.622,6.146),(48,13.395,11.111)],
}


def frame(line):
    _, _, d = json.loads(line)
    fields = dict(x.split('=', 1) for x in d.split(',')[1:])
    x, y, w = map(float, fields['V'].split('/'))
    mode = 0 if math.hypot(x,y) <= .13*abs(w) else (2 if abs(y)>abs(x) else 1)
    return fields, mode


def samples(path):
    records = [frame(line) for line in path.read_text().splitlines()]
    for moving, group in itertools.groupby(records, lambda row: bool(row[1])):
        segment = list(group)
        if not moving or len(segment)<8:
            continue
        first, mode = segment[0]
        status = ('err','bad','ov')
        if any(f['fault']!='0' or any(f[k]!=first[k] for k in status)
               for f, _ in segment):
            continue
        for i,cpr in enumerate(CPR):
            key='M%d'%(i+1)
            initial=float(first[key].split('/')[0])
            if abs(initial)<10:
                continue
            sign=1 if initial>0 else -1
            index=2*i+int(sign<0)
            center=(60 if i==0 else 30) if mode==2 else (
                43 if i==0 else (16 if abs(initial)<25 else 56))
            radius=4 if center==16 else 9
            if abs(abs(initial)-center)>radius:
                continue
            rpm, roll = [], []
            for (a,ma),(b,mb) in zip(segment,segment[1:]):
                dt=(int(b['up'])-int(a['up'])) % 2**32
                if not 40<=dt<=60 or ma!=mode or mb!=mode:
                    break
                target, _, duty, _=map(float,a[key].replace('%','').split('/'))
                if abs(target*sign-center)>radius or not 0<duty*sign<=100:
                    break
                diff=int(b['sum'].split('/')[i])-int(a['sum'].split('/')[i])
                speed=sign*((diff+2**31)%2**32-2**31)*60000/(dt*cpr)
                rpm.append(speed)
                if len(rpm)>=6 and .75*abs(target)<=speed<=1.25*abs(target):
                    roll.append(abs(duty))
            # Discard momentary gear motion and failed launches. Each run
            # contributes one vote per motor, regardless of its duration.
            if len(rpm)<6 or min(rpm[0],median(rpm[3:6]))<4 or min(rpm[:6])<0:
                continue
            start=abs(float(first[key].split('/')[2].strip('%')))
            yield (mode,index,center), (start,median(roll) if len(roll)>=3 else None)


def fit(paths):
    groups={}
    for path in paths:
        for key,pair in samples(path):
            groups.setdefault(key,[]).append(pair)
    rows=[]
    for key,samples_ in sorted(groups.items()):
        starts=[s for s,_ in samples_]
        rolling=[v for _,v in samples_ if v is not None]
        if key[:2] in ANCHORS and min(len(starts),len(rolling))>=3:
            rows.append((*key,round(median(starts),3),round(median(rolling),3),
                         len(starts),len(rolling)))
    return rows


def header(rows):
    lines=['// 由 jetson_nano/tools/fit_ground.py 生成。每行依次为工况、轮向编号、目标转速（转/分）、起步占空比、滚动占空比。',
           '// 工况 1 为前后或斜向平移，2 为横移。编号 0 至 5 依次为 M1 正、M1 反、M2 正、M2 反、M3 正、M3 反。占空比用小数表示。',
           'static const GroundPoint ground_points[] = {']
    groups={}
    for mode,k,rpm,start,run,_,_ in rows:
        if (mode,k,rpm)==(1,2,16):
            # This follower was carried by the other two wheels on the
            # lighter chassis. Use only its rolling estimate under load.
            start=16.364
        groups.setdefault((mode,k),list(ANCHORS[mode,k])).append((rpm,start,run))
    for (mode,k),values in sorted(groups.items()):
        last=(0,0,0)
        for rpm,start,run in sorted(values):
            if not (rpm>last[0] and last[1]<=start<=25 and last[2]<=run<=start):
                raise ValueError('inconsistent curve: %s'%(values,))
            lines.append(' {%d,%d,%d.f,%.5ff,%.5ff},'%(mode,k,rpm,start/100,run/100))
            last=(rpm,start,run)
    return '\n'.join(lines+['};',''])


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--write-header',action='store_true')
    parser.add_argument('--logs',type=Path,default=ROOT/'calibration')
    args=parser.parse_args()
    paths=sorted(args.logs.glob('short_[0-9]*.jsonl'))
    result=fit(paths)
    if not result:
        raise SystemExit('Insufficient qualified ground data')
    print(len(paths),'logs,',len(result),'points')
    print(header(result))
    if args.write_header:
        if set(row[1] for row in result)!=set(range(6)):
            raise SystemExit('Missing motor/direction samples')
        with (args.logs/'ground_fit.csv').open('w',newline='',encoding='utf-8-sig') as out:
            w=csv.writer(out)
            w.writerow(['工况','轮号和方向','目标RPM分组','起步PWM%','行驶PWM%','起步段数','行驶段数'])
            for mode,k,rpm,start,run,ns,nr in result:
                w.writerow(['平移或斜向' if mode==1 else '横移','M%d%s'%(1+k//2,'+-'[k%2]),
                            rpm,start,run,ns,nr])
        HEADER.write_text(header(result),encoding='utf-8')
