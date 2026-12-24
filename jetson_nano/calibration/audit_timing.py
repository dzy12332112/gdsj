"""Audit the 285 RPM bench logs without serial access or parameter changes."""
import csv
from pathlib import Path
from statistics import mean
from math import isclose
from ctypes import c_float
import re

root = Path(__file__).resolve().parent / 'verify_285'
def read(name):
    with (root/name).open(newline='') as stream:
        return list(csv.DictReader(stream))

frames=read('frames.csv')
results=read('results.csv')
source=(root.parents[2]/'stm32_f407/Core/Src/main.c').read_text(encoding='utf8')
ticks=int(re.search(r'htim1.Init.Period\s*=\s*(\d+);',source).group(1))+1

def pwm_model(d):
    # Reproduce float32 casts and integer truncation, not a physical measurement.
    duty=c_float(abs(int(d))*c_float(.001).value).value
    compare=int(c_float(ticks*duty).value)
    sign=-1 if int(d)<0 else 1
    return compare,sign*(compare*1000//ticks)

def aligned_tail(t,v):
    # Use a common four-point grid relative to the last active frame.
    times=[(x-t[-1])*1000 for x in t]
    if times[0]>-150:
        raise ValueError('insufficient history')
    for x in (-150,-100,-50,0):
        i=next(j for j in range(1,len(t)) if times[j]>=x)
        yield v[i-1]+(v[i]-v[i-1])*(x-times[i-1])/(times[i]-times[i-1])

seen={}
stats={1:[],2:[]}
with (root/'timing_audit.csv').open('w',newline='') as stream:
    writer=csv.writer(stream)
    writer.writerow(['pass','motor','command_permille','reported_ccr_permille','active_frames',
                     'max_gap_ms','last4_span_ms','last4_abs_rpm','same_ccr_as_first','timing_flag',
                     'modeled_compare_ticks','modeled_readback_permille','estimated_abs_rpm_150ms',
                     'estimated_abs_error_rpm'])
    for row in results:
        m,d=row['motor'],row['permille']
        key=m,int(d)>0
        group=[f for f in frames if f['motor']==m and f['permille']==d]
        active=[f for f in group if int(f['ccr'+m])]
        assert len(active)==int(row['frames'])
        t=[float(f['time']) for f in active]
        gaps=[(b-a)*1000 for a,b in zip(t,t[1:])]
        assert min(gaps)>0
        rpm=mean(float(f['rpm'+m]) for f in active[-4:])
        assert isclose(rpm,float(row['tail_mean']))
        assert isclose(max(float(f['pk'+m]) for f in group),float(row['peak']))
        cc={int(f['ccr'+m]) for f in active}
        compare,feedback=pwm_model(d)
        if cc!={feedback}:
            raise ValueError((key,cc,feedback))
        estimate=abs(mean(aligned_tail(t,[float(f['rpm'+m]) for f in active])))
        error=abs(estimate-285)
        stats[int(row['pass'])].append(error)
        same='-' if key not in seen else str(seen[key]==cc)
        seen[key]=cc
        writer.writerow([row['pass'],m,d,'/'.join(map(str,sorted(cc))),len(t),round(max(gaps),2),
                         round(1000*(t[-1]-t[-4]),2),round(abs(rpm),3),same,
                         'gap_over_75ms' if max(gaps)>75 else 'ok',compare,feedback,
                         round(estimate,3),round(error,3)])
for n,errors in stats.items():
    print('pass',n,'directions',len(errors),'estimated MAE',round(mean(errors),3))
