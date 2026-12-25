"""Rebuild the final dataset with only post-repair M2 runs."""
from pathlib import Path
import json
from batch_lift80 import plan,key
from fit_m1 import fit_secured,HEADER
from review_batch80 import review

base=Path(__file__).resolve().parents[1]/'calibration'
out=base/'final80'
out.mkdir(exist_ok=True)
expected={key(j) for j in plan()}
with (out/'results.jsonl').open('w') as results, (out/'serial.tsv').open('w') as serial:
    for src,second in [('fresh80_2138',False),('m2_repair',True)]:
        root=base/src
        with (root/'results.jsonl').open() as f:
            for line in f:
                r=json.loads(line)
                if (r['job'][1]==2)==second:
                    results.write(line)
        with (root/'serial.tsv').open() as f:
            for line in f:
                name=line.split('\t',2)[1]
                if name=='idle' or ('_m2_' in name)==second:
                    serial.write(line)
done=review(out)
if set(done)!=expected:
    raise SystemExit('incomplete: no changes to controller')
for name,rpm in done.items():
    if rpm*int(name.split('_')[-1])<=0:
        raise ValueError(name)
fit_secured(out,HEADER)
