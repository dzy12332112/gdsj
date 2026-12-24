import csv, statistics as s
from pathlib import Path
from collections import defaultdict

root = Path(__file__).resolve().parent
with (root/'ground_audit.csv').open('w', newline='') as out:
    writer = csv.writer(out)
    writer.writerow('file run action motor frames last_ms max_gap_ms target_last_rpm peak_abs_rpm mae_rpm max_abs_error_rpm tail4_mean_rpm'.split())
    for path in sorted(root.glob('closed_loop_*.csv')):
        groups = defaultdict(list)
        with path.open() as source:
            for row in csv.DictReader(source):
                groups[row.get('run',''),row['action'],row['motor']].append(row)
        for key, rows in groups.items():
            t = [int(r['ms']) for r in rows]
            rpm = [float(r['rpm']) for r in rows]
            err = [abs(v-float(r['target'])) for v,r in zip(rpm,rows)]
            writer.writerow([path.name,*key,len(t),t[-1],max((b-a for a,b in zip(t,t[1:])),default=''),rows[-1]['target'],max(map(abs,rpm)),round(s.mean(err),2),round(max(err),2),round(s.mean(rpm[-4:]),2) if len(t)>=4 else ''])
