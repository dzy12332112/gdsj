"""Recompute encoder means and compare the paired, alternating M1 A/B trials."""
from collections import defaultdict
from pathlib import Path
import csv
import json
from statistics import mean

from batch_lift80 import key, plan
from cal3 import fields, interval
from lift80 import LEVELS

ROOT = Path(__file__).resolve().parents[1]/'calibration/batch80'


def frames(root):
    active = defaultdict(list)
    previous = None
    for line in (root/'serial.tsv').read_text().splitlines():
        _,name,kind,raw = line.split('\t',3)
        buf = json.loads(raw)
        if kind == 'tx':
            if buf.startswith(('LIFT,','L600,','M1A,','M1B,')):
                active[name] = []
            continue
        if not buf.startswith('D,'):
            continue
        try:
            d = fields(buf.strip())
        except (RuntimeError,ValueError,KeyError):
            previous = None
            continue
        a,previous = previous,d
        if not a or not (any(d['ccr']) or any(d['target'])):
            continue
        v = interval(a,d)
        edges = (int(d['m1raw'])-int(a['m1raw']))%2**32 if 'm1raw' in d else None
        net = (d['sum'][0]-a['sum'][0]+2**31)%2**32-2**31
        active[name].append((v,edges,net,d['ccr']))
    return active


def write(root,file,header,rows):
    with (root/file).open('w',newline='') as f:
        w = csv.writer(f)
        w.writerow(header.split())
        w.writerows(rows)


def review(root=ROOT):
    records = [json.loads(s) for s in (root/'results.jsonl').read_text().splitlines() if s.strip()]
    events = frames(root)
    done, blocked, results, comparisons = {}, {}, [], defaultdict(list)
    for row in records:
        name = row['id']
        mode,m,d = row['job']
        if row['status']!='ok':
            if row['status']=='blocked':
                blocked[m]=row['reason']
            print('exception',name,row['reason'][:90])
            continue
        if name in done or name!=key(row['job']):
            raise ValueError('job mismatch '+name)
        data = row['sample']
        t = data['motors'][m-1]
        run = events[name]
        speed = [f[0][m-1] for f in run]
        if len(run)!=data['samples'] or abs(mean(speed[-4:])-t['rpm'])>.006:
            raise ValueError('serial replay mismatch '+name)
        if any(any(c for i,c in enumerate(r[3]) if i!=m-1) for r in run):
            raise ValueError('unexpected drive '+name)
        ratio = ''
        if m==1 and run[0][1] is not None:
            pulses = sum(r[1] for r in run)
            if pulses:
                ratio = round(abs(sum(r[2] for r in run))/pulses,5)
        done[name]=t['rpm']
        blocked.pop(m,None)
        if mode.startswith('M1'):
            # Discard the first, partly idle interval from the transient metric.
            err = mean(abs(v-d) for v in speed[1:])
            comparisons[d,mode[2]].append((err,abs(t['rpm']-d),max(abs(v) for v in speed),
                                           mean(abs(v-d) for v in speed[1:6]),
                                           mean(abs(v-d) for v in speed[6:])))
        results.append([name,m,mode,d,len(run),t['rpm'],t['sd'],t['pwm'],ratio])
    write(root,'measurements.csv','id motor mode signed_permille_or_target_rpm frames tail_rpm sd_rpm tail_pwm_pct M1_net_over_raw',results)
    axes = [(m,s) for m in range(1,4) for s in (1,-1)]
    for ms in (400,600):
        def point(m,d):
            return done.get(key(('p%d'%ms,m,d)),'')
        write(root,'sweep%d.csv'%ms,'PWM_pct M1_pos M1_neg M2_pos M2_neg M3_pos M3_neg',
              ([d/10]+[point(m,d*s) for m,s in axes] for d in LEVELS))
        for m,s in axes:
            levels = [d for d in LEVELS if point(m,d*s)!='']
            print(ms,m,s,len(levels),max(levels,default=0)/10)
    ab=[]
    for target in (250,-250,350,-350):
        a,b=[comparisons[target,mode] for mode in 'AB']
        if len(a)==len(b)==2:
            x,y = [[round(mean(t),3) for t in zip(*group)] for group in (a,b)]
            ab.append([target,*x,*y,round(y[0]-x[0],3)])
    write(root,'ab.csv','target_rpm A_mae A_tail_error A_peak A_early_mae A_late_mae B_mae B_tail_error B_peak B_early_mae B_late_mae delta_mae',ab)
    for row in ab:
        print('paired',row)
    write(root,'pending.csv','id reason',([key(j),blocked.get(j[1],'not completed')] for j in plan() if key(j) not in done))
    print(len(done),'verified;',400-len(done),'pending')
    return done


if __name__ == '__main__':
    import argparse
    parser=argparse.ArgumentParser()
    parser.add_argument('--root',type=Path,default=ROOT)
    review(parser.parse_args().root)
