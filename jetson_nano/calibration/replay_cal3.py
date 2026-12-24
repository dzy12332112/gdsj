"""Recompute short-pulse statistics from cal3 cumulative counts, offline only."""
import csv
import hashlib
import itertools
import json
import statistics as st
from pathlib import Path

ROOT=Path(__file__).resolve().parent/'cal3_run02'
CPR=(7545.6,7480.8,7476.5)


def groups(file):
    with file.open() as f:
        for label,lines in itertools.groupby(f,lambda s:s.split('\t')[0]):
            if label=='idle' or label.endswith('_rest'):
                continue
            rows=[dict(item.split('=',1) for item in s.strip().split(',')[1:]) for s in lines]
            yield label,rows


def speed(a,b,i):
    delta=(int(b['sum'].split('/')[i])-int(a['sum'].split('/')[i])+2**31)%2**32-2**31
    us=(int(b['us'])-int(a['us']))%2**32
    assert 20000<=us<=125000
    return 60000000*delta/(us*CPR[i])


def read(part):
    records=list(map(json.loads,(ROOT/(part+'.jsonl')).read_text().splitlines()))
    streams=list(groups(ROOT/(part+'.tsv')))
    assert len(records)==len(streams)
    for rec,(label,rows) in zip(records,streams):
        assert label==rec['name']
        i,cmd=rec['spec']
        active=[r for r in rows if int(r['ccr'].split('/')[i])]
        assert len(active)>=5 and rows[-1]['ccr']=='0/0/0'
        assert all(abs(int(r['ccr'].split('/')[i])-cmd)<=1 for r in active)
        assert all(all(not int(c) for j,c in enumerate(r['ccr'].split('/')) if j!=i) for r in rows)
        windows=[speed(a,b,i) for a,b in zip(active[-5:],active[-4:])]
        rpm=round(st.mean(windows),2)
        peak=float(rows[-1]['pk'].split('/')[i])
        if 'motors' in rec:
            assert rpm==rec['motors'][i]['rpm'] and len(active)==rec['samples']
            if rec.get('control_peak') is not None:
                assert peak==rec['control_peak']
        target=int(label[5:8]) if part=='verify' else None
        yield dict(test=label,valid=int('motors' in rec),wheel=i+1,permille=cmd,
                   target_abs_rpm=target,mean_rpm=rpm,sd_rpm=round(st.pstdev(windows),2),
                   peak_abs_rpm=peak,abs_error=round(abs(abs(rpm)-target),2) if target else None,
                   window_ms=(int(active[-1]['us'])-int(active[-5]['us']))/1000,
                   dual_level_frames=sum(bool(int(r['io'][0])&int(r['io'][2])&(1<<i)) for r in active),
                   active_frames=len(active),up_ms=active[0]['up'])


def write(name,rows):
    with (ROOT/name).open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)


if __name__=='__main__':
    for line in (ROOT/'sums.txt').read_text().splitlines():
        h,name=line.split()
        assert hashlib.sha256((ROOT/name).read_bytes()).hexdigest()==h
    train=list(read('stand'))+list(read('extend'))
    check=list(read('verify'))
    write('measurements.csv',train)
    write('validation.csv',check)
    valid=[r for r in train if r['valid']]
    print('valid, failed, validation',len(valid),len(train)-len(valid),len(check))
    print('windows',set(r['window_ms'] for r in train+check))
    for k in (270,285):
        e=[r['abs_error'] for r in check if r['target_abs_rpm']==k]
        print(k,len(e),st.mean(e),max(e))
    for i in (1,2,3):
        for s in (1,-1):
            rows=[r for r in valid if r['wheel']==i and r['permille']*s>0]
            best=max(rows,key=lambda r:abs(r['mean_rpm']))
            print(i,s,len(rows),best['permille'],best['mean_rpm'],max(r['peak_abs_rpm'] for r in rows))
