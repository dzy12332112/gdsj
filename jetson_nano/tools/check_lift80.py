import csv,json,sys
from pathlib import Path
from lift80 import PLAN,LEVELS
root=Path(__file__).resolve().parents[1]/'calibration/lift80'
if '--extended' in sys.argv:
    root=root/'long600'
rows=list(csv.DictReader((root/'rpm.csv').open()))
samples=[json.loads(x) for x in (root/'samples.jsonl').read_text().splitlines()]
data={(int(r['motor']),int(r['permille'])):r for r in rows}
assert len(rows)==len(data)==len(samples) and set(data)<=set(PLAN)
print(len(data), "of", len(PLAN))
for sample in samples:
    i,d=sample['spec']
    r=data[i+1,d]
    assert r['valid']=='1' and float(r['tail_rpm'])==sample['motors'][i]['rpm'] and float(r['tail_rpm'])*d>0
    assert sample['samples']>=5 and sample['motors'][i]['pin_edges']
with (root/'lookup.csv').open('w',newline='') as f:
    w=csv.writer(f)
    axes=[(i,s) for i in (1,2,3) for s in (1,-1)]
    w.writerow(['duty_percent']+['M%d_%s_rpm'%(i,'forward' if s>0 else 'reverse') for i,s in axes])
    for d in LEVELS:
        w.writerow([d/10]+[data.get((i,d*s),{}).get('tail_rpm','') for i,s in axes])
    for i,s in axes:
        levels=[d for d in LEVELS if (i,d*s) in data]
        a=[abs(float(data[i,d*s]['tail_rpm'])) for d in levels]
        if a:
            print(i,s,len(a),levels[-1]/10,a[-1],[(d/10,x,y) for d,x,y in zip(levels[1:],a,a[1:]) if y<=x])
print('peak',max(float(r['peak_abs_rpm']) for r in rows),'frames',sorted(set(r['frames'] for r in rows)))
