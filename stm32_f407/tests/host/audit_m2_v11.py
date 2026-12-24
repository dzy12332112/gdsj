"""Compare controller duty on captured v10 inputs. No serial access."""
import csv
import sys

from audit_m2_start import CAL, controller, replay, trials


def audit(libraries):
    controllers = [controller(path) for path in libraries]
    with (CAL/'m2_v11_replay.csv').open('w', newline='', encoding='utf-8-sig') as out:
        writer = csv.writer(out)
        writer.writerow(['日志','估算方法','相对时间ms','平移指令mps','目标RPM','反算RPM',
                         '重建反馈RPM','v10回放PWM%','v11回放PWM%','v10实测PWM%',
                         '区间原始脉冲','区间净计数'])
        for name in ('short_1798104940349.jsonl','loaded_1798105161528.jsonl'):
            [(wheel, frames)] = trials(CAL/name)
            assert wheel == 'M2' and all(f['m2rev']=='10' for f in frames)
            for mode in ('mean','even','early','late'):
                rows = list(replay(frames,controllers,mode))
                changed = [r for r in rows if r[6]!=r[7]]
                assert all(-18.001 <= r[7] <= r[6] <= 0 for r in rows)
                assert all(0 < r[1] < 150 and r[5] <= -1.5 and
                           r[6]-r[7] <= 1.001 for r in changed)
                if mode in ('mean','even'):
                    assert changed and any(r[7]<-17 for r in changed)
                writer.writerows([[name]+r for r in rows])
                print(name, mode, len(changed), 'changed, peak', max(-r[7] for r in rows))


if __name__ == '__main__':
    if len(sys.argv)!=3:
        raise SystemExit('usage: audit_m2_v11.py v10_library v11_library')
    audit(sys.argv[1:])
