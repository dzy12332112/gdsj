"""Recompute the two v10 ground trials from saved telemetry only."""
import csv
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent
CPR = 7480.8
CASES = [('右后', 'short_1798104940349.jsonl'), ('M2单轮反向', 'loaded_1798105161528.jsonl')]


def diff(end, start):
    return (end-start+2**31) % 2**32-2**31


def count(frame, key='sum'):
    return int(frame[key].split('/')[1] if key == 'sum' else frame[key])


def active(frame):
    return any(map(float, frame['V'].split('/')))


def review(label, path):
    frames = [dict(x.split('=', 1) for x in json.loads(line)[2].split(',')[1:])
              for line in path.read_text(encoding='ascii').splitlines()]
    indices = [i for i, f in enumerate(frames) if active(f)]
    first, last = indices[0], indices[-1]
    assert first and indices == list(range(first, last+1))
    assert all(f['m2rev'] == '10' and f['fault']=='0' and f['wd']=='450/0'
               and f['bad']==f['err']==f['ov']=='0' for f in frames)
    assert len(frames)-last >= 6
    assert all(not active(f) and f['ccr']=='0/0/0' and all(
        abs(float(f['M'+str(i)].split('/')[1])) < 4 for i in (1,2,3))
        for f in frames[-5:])
    base, end, rest = frames[first-1], frames[last], frames[-1]
    data = []
    for i in range(first,len(frames)):
        prev, f = frames[i-1], frames[i]
        dt = diff(int(f['up']),int(prev['up']))
        assert dt==50
        raw = diff(count(f,'m2raw'),count(prev,'m2raw'))
        net = diff(count(f),count(prev))
        assert raw>=abs(net)
        pwm = [float(f['M'+str(j)].split('/')[2].rstrip('%')) for j in (1,2,3)]
        if path.name.startswith('loaded_'):
            assert pwm[0]==pwm[2]==0
        assert -17<=pwm[1]<=0
        data.append([label, diff(int(f['up']),int(frames[first]['up'])),
                     '驱动' if active(f) else '停驱', float(f['M2'].split('/')[0]),
                     round(net*60000/(dt*CPR),3), *pwm, raw, net,
                     diff(count(f),count(base)),f['ccr'],f['imu'],f['fault']])
    drive = diff(count(end),count(base))
    returned = diff(count(rest),count(end))
    tail = diff(count(end),count(frames[last-2]))*600/CPR
    summary = [label,path.name, diff(int(end['up']),int(frames[first]['up'])),
               drive,returned,drive+returned,round((drive+returned)*360/CPR,3),
               round(tail,3),max(abs(r[6]) for r in data),rest['ccr'],rest['fault']]
    return data,summary


if __name__=='__main__':
    with (ROOT/'m2_v10_frames.csv').open('w',newline='',encoding='utf-8-sig') as a, (
            ROOT/'m2_v10_results.csv').open('w',newline='',encoding='utf-8-sig') as b:
        frames, summary = csv.writer(a),csv.writer(b)
        frames.writerow(['动作','相对首个非零指令回显ms','帧末状态','M2目标RPM','M2前50ms均速RPM',
                         'M1输出%','M2输出%','M3输出%','M2原始脉冲增量','M2净增量','M2累计净计数',
                         '定时器回读千分比','IMU状态','故障码'])
        summary.writerow(['动作','日志','首末驱动帧跨度ms','末驱动帧净计数','其后净计数','全段净计数',
                          'M2最终轮角变化度','末驱动帧前100ms均速RPM','M2反馈帧峰值PWM%','停稳回读','故障码'])
        for name,filename in CASES:
            rows,result=review(name,ROOT/filename)
            frames.writerows(rows)
            summary.writerow(result)
            print(result)
