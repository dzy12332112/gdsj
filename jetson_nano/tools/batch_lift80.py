"""Single Jetson process. Ascending, interleaved single-wheel tests, durable logs.
No device access unless --lifted-ready is passed. Keep an independent disconnect.
"""
import argparse
import json
import os
from pathlib import Path
import time
from cal3 import ZERO, Runner, summarize
from lift80 import FullRunner, LEVELS


def plan(ab=True):
    for duty in LEVELS:
        for ms in (400,600):
            for sign in (1,-1):
                for m in (1,2,3):
                    yield ('p%d'%ms, m, sign*duty)
        if ab and duty in (100,140):
            rpm = 250 if duty==100 else 350
            for n,mode in enumerate('ABBA'):
                for sign in (1,-1):
                    yield ('M1%s%d'%(mode,n),1,sign*rpm)


def key(job):
    return '%s_m%d_%+d' % tuple(job)


class Recorder:
    def __init__(self, port, log):
        self.port, self.log = port, log
        self.job = 'idle'

    def record(self, direction, line):
        self.log.write('%.6f\t%s\t%s\t'%(time.time(), self.job, direction)
                       + json.dumps(line.decode('latin1'))+'\n')

    def readline(self):
        line = self.port.readline()
        self.record('rx',line)
        return line

    def write(self, buf):
        self.record('tx',buf)
        return self.port.write(buf)


def ab_test(runner, mode, target):
    name = runner.label = '%s_%+d'%(mode,target)
    rows = []
    try:
        start = time.monotonic()
        runner.port.write(('%s,%+d\n'%(mode[:3],target)).encode())
        for _ in range(24):
            d = Runner.read(runner)
            if (time.monotonic()-start>.74 or 'm1raw' not in d or any(d['V'])
                or any(d['ccr'][1:]) or any(abs(v)>4 for v in d['rpm'][1:])
                or any(d['target'][1:])):
                raise RuntimeError('invalid A/B telemetry')
            if not d['target'][0]:
                if any(d['ccr']):
                    raise RuntimeError('unexpected output')
                if rows:
                    break
                if time.monotonic()-start>.12:
                    raise RuntimeError('A/B command unavailable')
                continue
            if (d['target'][0]!=target or abs(d['ccr'][0])>150 or
                    d['ccr'][0]*target<0 or d['rpm'][0]*target < -4*abs(target)):
                raise RuntimeError('A/B tracking fault')
            rows.append(d)
            if len(rows)>=3 and all(abs(r['rpm'][0])<4 for r in rows[-3:]):
                raise RuntimeError('no rotation M1')
        if not 11<=len(rows)<=13 or any(d['ccr']) or any(d['target']):
            raise RuntimeError('incomplete pulse')
    finally:
        for _ in range(3):
            runner.port.write(ZERO)
            time.sleep(.025)
    runner.label = name+'_rest'
    runner.settle()
    result = summarize(rows)
    return dict(samples=len(rows),motors=result,
                rpm=[round(r['avg'][0],3) for r in rows],
                ccr=[r['ccr'][0] for r in rows])


def sync(*files):
    for f in files:
        f.flush()
        os.fsync(f.fileno())


def run(root, port, ab=True, retry_start=False):
    root.mkdir(parents=True,exist_ok=True)
    jobs = list(plan(ab))
    path = root/'results.jsonl'
    done,blocked = set(),set()
    if path.exists():
        for line in path.read_text().splitlines():
            row = json.loads(line)
            if row['status']=='ok':
                done.add(row['id'])
                blocked.discard(row['job'][1])
            elif row['status']=='blocked':
                blocked.add(row['job'][1])
    # After physical inspection, permit another start ONLY at the first level.
    # Never skip straight back to a failed high-duty pulse.
    if retry_start:
        for m in list(blocked):
            if not any(key(j) in done for j in jobs if j[1]==m):
                blocked.remove(m)
    pending = [j for j in jobs if key(j) not in done and j[1] not in blocked]
    if not pending:
        return
    with (root/'serial.tsv').open('a',buffering=1) as raw, (root/'frames.tsv').open('a',buffering=1) as log, path.open('a') as out:
        rec = Recorder(port,raw)
        runner = FullRunner(rec,log)
        port.reset_input_buffer()
        rec.readline()
        idle = runner.settle()
        if ab and 'm1raw' not in idle:
            raise RuntimeError('M1 firmware required for A/B')
        print('ready',len(pending),'pending',flush=True)
        for job in pending:
            mode,m,d = job
            if m in blocked:
                continue
            rec.job = key(job)
            row = dict(id=rec.job,job=job,time=time.time())
            try:
                if mode.startswith('M1'):
                    data = ab_test(runner,mode,d)
                else:
                    runner.extended = mode=='p600'
                    data = runner.measure(rec.job,(m-1,d))
                    if abs(data['samples']-int(mode[1:])//50)>1:
                        raise RuntimeError('incomplete pulse')
                    motor = data['motors'][m-1]
                    if motor['sd']>.20*abs(motor['rpm']):
                        row['sample']=data
                        raise RuntimeError('unstable rotation')
                row.update(status='ok',sample=data)
                done.add(rec.job)
            except RuntimeError as exc:
                msg = str(exc)
                local = msg.startswith(('no rotation','speed collapsed','wrong direction',
                        'stall or reverse','unstable rotation','incomplete pulse','short sample'))
                row.update(status='blocked' if local else 'paused',reason=msg)
                if not local:
                    raise
                blocked.add(m)
                runner.label = rec.job+'_stop'
                runner.settle()
            finally:
                if 'status' in row:
                    out.write(json.dumps(row,allow_nan=False)+'\n')
                sync(raw,log,out)
            print(len(done),rec.job,row['status'],row.get('reason',''),flush=True)
        print('complete',len(done),'of',len(jobs),'blocked',sorted(blocked),flush=True)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--lifted-ready',metavar='PORT')
    parser.add_argument('--output',type=Path,default=Path(__file__).resolve().parents[1]/'calibration/batch80')
    parser.add_argument('--no-ab',action='store_true')
    parser.add_argument('--retry-start',action='store_true',
                        help='after inspection, retry only wheels with no completed points')
    opt=parser.parse_args()
    if opt.lifted_ready:
        import serial
        with serial.Serial(opt.lifted_ready,115200,timeout=.15,write_timeout=.1,exclusive=True) as p:
            run(opt.output,p,not opt.no_ab,opt.retry_start)
    else:
        print(len(list(plan(not opt.no_ab))),'jobs, dry run')
