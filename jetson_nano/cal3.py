"""Python 3.6+. No writes without an explicit test mode. Keep raw D frames."""
import argparse
import json
import math
import statistics
import time
from pathlib import Path

CPR = (7545.6, 7480.8, 7476.5)
ZERO = b'V,0,0,0\n'
STAGES = [('mid', .28, 1.2), ('fast', .38, 1.6), ('high', .50, 2.)]


def plan(mode):
    if mode in ('stand','sweep'):
        for duty in (82,84,86,87,88,90,93,95,96):
            if mode=='stand' and duty!=82:
                continue
            for i in range(3):
                if (i==1 and duty>87) or (i!=1 and duty==87):
                    continue
                for sign in (1,-1):
                    if duty==96 and sign==1:
                        continue
                    name='M%d_%+d'%(i+1,sign)
                    yield name if duty==82 else name+'_'+str(duty), (i,sign*duty)
    elif mode == 'ground':
        for stage, v, w in STAGES:
            for name, vector in zip(('forward','back','left','right','ccw','cw'),
                                    [(v,0,0),(-v,0,0),(0,v,0),(0,-v,0),(0,0,w),(0,0,-w)]):
                yield stage+'_'+name, vector


def fields(s):
    if not s.startswith('D,'):
        raise RuntimeError('missing D frame')
    d = dict(x.split('=', 1) for x in s.strip().split(',')[1:])
    if d.get('fw') not in ('cal3','full1') or d['wd'] != '450/0' or d['fault'] != '0':
        raise RuntimeError('firmware, timeout or fault: '+s)
    # Speed feedback comes from encoders. Reject calibration and unknown states.
    closed = d.get('m2rev') in ('9','10','11','12')
    valid = (d.get('gcal') == '2' and not closed) or (
        d.get('gcal') == '3' and closed and d.get('lift') == '0')
    if d['imu'] not in ('0','2','3') or d['dirtest'] != '0' or not valid:
        raise RuntimeError('IMU or configuration: '+s)
    for k, typ, n in [('V',float,3), ('ccr',int,3), ('io',int,2),
                      ('sum',int,3), ('pk',float,3)]:
        d[k] = tuple(map(typ,d[k].split('/')))
        if len(d[k]) != n or not all(map(math.isfinite, d[k])):
            raise RuntimeError(k)
    motors = [tuple(map(float,d['M%d'%i].replace('%','').split('/'))) for i in (1,2,3)]
    if any(len(m)!=4 or not all(map(math.isfinite,m)) for m in motors):
        raise RuntimeError('bad motor feedback')
    d['target'],d['rpm'],d['pwm'],d['ticks'] = zip(*motors)
    if min(d['pk'])<0:
        raise RuntimeError('invalid peak feedback')
    if max(map(abs,d['ccr']))>1000 or max(map(abs,d['pwm']))>100:
        raise RuntimeError('direction or duty mismatch')
    return d


def interval(a,b):
    us=(int(b['us'])-int(a['us'])) % 2**32
    if not 20000 <= us <= 125000:
        raise RuntimeError('feedback gap or reset: %d us'%us)
    return tuple(((y-x+2**31)%2**32-2**31)*60e6/(us*c)
                 for x,y,c in zip(a['sum'],b['sum'],CPR))


def summarize(rows):
    tail=rows[-4:]
    result=[]
    for i in range(3):
        avg=statistics.mean(r['avg'][i] for r in tail)
        target=rows[-1]['target'][i]
        result.append(dict(motor=i+1, target=target, rpm=round(avg,2),
            error=round(avg-target,2) if any(rows[-1]['V']) else None,
            sd=round(statistics.pstdev(r['avg'][i] for r in tail),2),
            peak=max(abs(r['rpm'][i]) for r in rows),
            pin_edges=sum(bool(r['io'][0]&r['io'][1]&(1<<i)) for r in rows),
            pwm=round(statistics.mean(r['pwm'][i] for r in tail),2)))
    return result


class Runner:
    extended = False
    def __init__(self, port, log):
        self.port, self.log = port, log
        self.prev = None
        self.label = 'idle'

    def read(self, idle=False):
        line = self.port.readline()
        if line.startswith(b'O,'):
            line = self.port.readline()
        s = line.decode('ascii', 'replace').strip()
        self.log.write('%s\t%s\n' % (self.label, s))
        d = fields(s)
        if self.prev:
            if any(self.prev[k] != d[k] for k in ('bad','err','ov')):
                raise RuntimeError('serial error')
            d['avg']=interval(self.prev,d)
        self.prev=d
        return d

    def settle(self):
        quiet=0
        for _ in range(90):
            d=self.read(idle=True)
            if any(d['V']) or any(d['ccr']):
                raise RuntimeError('another command active')
            quiet=quiet+1 if max(map(abs,d['rpm']))<4 and not d['io'][0] else 0
            # 无屏板每 2 秒重试显示器。避开周期性探测时段。
            if quiet>=16 and 350 <= int(d['up'])%2000 <= 1350:
                return d
        raise RuntimeError('not stationary or PWM pin high')

    def measure(self,name,spec):
        self.label=name
        stand=len(spec)==2
        if stand:
            i,duty=spec
            if i not in range(3) or not 1<=abs(duty)<=1000:
                raise ValueError('invalid wheel or permille')
            if not self.prev or self.prev.get('gcal') != '2':
                raise RuntimeError('legacy PWM calibration unavailable, use closed-loop V commands')
            command=('%s,%d,%+04d\n'%('L600' if self.extended else 'LIFT',i+1,duty)).encode()
        else:
            command=('V,%.3f,%.3f,%.3f\n'%spec).encode()
        rows=[]
        start=time.monotonic()
        try:
            self.port.write(command)
            long_run = stand and self.extended
            for _ in range(24 if long_run else 20):
                d=self.read()
                if time.monotonic()-start>(.74 if long_run else .54):
                    raise RuntimeError('late feedback')
                if not any(d['V']) and not any(d['ccr']):
                    if rows:
                        if not stand:
                            raise RuntimeError('unexpected stop')
                        break
                    if time.monotonic()-start>.12:
                        raise RuntimeError('no response')
                    continue
                if stand:
                    if any(d['V']) or abs(d['ccr'][i]-duty)>1 or any(
                            d['ccr'][j] or abs(d['rpm'][j])>4 for j in range(3) if j!=i):
                        raise RuntimeError('wrong wheel or unexpected movement')
                    if d['rpm'][i]*duty < -4*abs(duty):
                        raise RuntimeError('wrong direction')
                elif d['V']!=spec:
                    raise RuntimeError('command mismatch')
                rows.append(d)
                if not stand and time.monotonic()-start>=.37:
                    break
        finally:
            for _ in range(3):
                self.port.write(ZERO)
                time.sleep(.025)
        self.label=name+'_rest'
        # 保留卸力后的首批反馈，避免清缓存造成约 150 ms 的盲区。
        if not stand:
            for _ in range(4):
                stop=self.read(idle=True)
                if not any(stop['V']) and not any(stop['ccr']):
                    break
                if stop['V']!=spec:
                    raise RuntimeError('unexpected command during stop')
        self.settle()
        if long_run and (not 11<=len(rows)<=13 or any(d['ccr'])):
            raise RuntimeError('expected 600 ms pulse and stop')
        if len(rows)<5:
            raise RuntimeError('short sample')
        summary=summarize(rows)
        for ix,m in enumerate(summary):
            ref=(duty if i==ix else 0) if stand else m['target']
            if abs(ref)>15:
                # 满占空比时 PWM 引脚可持续为高，无法同时观测到低电平。
                full_high=any(abs(row['ccr'][ix])==1000 and row['io'][0]&(1<<ix) for row in rows)
                if not m['pin_edges'] and not full_high:
                    raise RuntimeError('no high/low observations M%d'%m['motor'])
                if abs(m['rpm'])<5 or ref*m['rpm']<0:
                    raise RuntimeError('stall or reverse M%d: %s'%(m['motor'],m))
        return dict(name=name, spec=spec, samples=len(rows), motors=summary,
                    control_peak=d['pk'][i] if stand else None,
                    adc_pin_mv=[int(r['adc']) for r in rows])


def extend(root):
    # 从每条曲线最高已测点逐级增加千分之一，不使用外推表。
    records=[json.loads(x) for x in (root/'stand.jsonl').read_text().splitlines()]
    if not set(plan('sweep')).issubset({(r['name'],tuple(r['spec'])) for r in records if 'motors' in r}):
        raise RuntimeError('incomplete sweep')
    for i,sign in [(2,1),(2,-1),(0,-1)]:
        # 每条曲线的实验计划仍是最多七个附加采样点，重启时扣除已完成点。
        previous=[]
        if (root/'extend.jsonl').exists():
            previous=[json.loads(x) for x in (root/'extend.jsonl').read_text().splitlines()]
        done=sum(1 for r in previous if 'motors' in r and r['spec'][0]==i and r['spec'][1]*sign>0)
        for _ in range(done,7):
            history=records[:]
            if (root/'extend.jsonl').exists():
                history.extend(json.loads(x) for x in (root/'extend.jsonl').read_text().splitlines())
            r=max((r for r in history if 'motors' in r and r['spec'][0]==i and r['spec'][1]*sign>0),
                  key=lambda r:abs(r['spec'][1]))
            d=abs(r['spec'][1])
            if d>=1000:
                break
            yield 'extra_M%d_%+d'%(i+1,sign*(d+1)),(i,sign*(d+1))


def verify(root):
    records=[]
    for part in ['stand','extend']:
        records.extend(json.loads(x) for x in (root/(part+'.jsonl')).read_text().splitlines())
    for target in (285,270):
        for i in range(3):
            for sign in (1,-1):
                options=[r for r in records if 'motors' in r and r['spec'][0]==i and
                         r['spec'][1]*sign>0]
                best=min(options,key=lambda r:abs(sign*r['motors'][i]['rpm']-target))
                yield 'check%d_M%d_%+d'%(target,i+1,sign),tuple(best['spec'])


def run(port,root,mode,wheels=(1,2,3)):
    root.mkdir(parents=True,exist_ok=True)
    group='stand' if mode=='sweep' else mode
    report=root/(group+'.jsonl')
    done=set()
    if report.exists():
        for line in report.read_text().splitlines():
            entry=json.loads(line)
            if 'motors' in entry:
                done.add((entry['name'],tuple(entry['spec'])))
    with report.open('a',buffering=1) as out, (root/(group+'.tsv')).open('a',buffering=1) as log:
        port.reset_input_buffer()
        port.readline()
        r=Runner(port,log)
        d=r.settle()
        print(d['fw'], 'stationary, ADC pin mV:',d['adc'],flush=True)
        jobs={'extend':extend,'verify':verify}
        for name,spec in (jobs[mode](root) if mode in jobs else plan(mode)):
            if len(spec)==2 and spec[0]+1 not in wheels:
                continue
            if (name,spec) in done:
                continue
            try:
                result=r.measure(name,spec)
            except BaseException as exc:
                out.write(json.dumps(dict(name=name,spec=spec,failure=str(exc)))+'\n')
                raise
            out.write(json.dumps(result)+'\n')
            print(name,[m['rpm'] for m in result['motors']],flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('mode',choices=['idle','stand','sweep','extend','verify','ground'])
    parser.add_argument('directory',type=Path)
    parser.add_argument('--port',default='/dev/ttyUSB0')
    parser.add_argument('--wheels',type=int,nargs='+',choices=(1,2,3))
    args=parser.parse_args()
    if args.wheels and args.mode not in ('stand','sweep'):
        parser.error('--wheels is for single-wheel tests only')
    import serial
    with serial.Serial(args.port,115200,timeout=.13,write_timeout=.1,exclusive=True) as p:
        run(p,args.directory,args.mode,args.wheels or (1,2,3))
