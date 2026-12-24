"""Read-only audit of the five December 23 floor runs and firmware references."""
import csv
import re
import statistics as stats
from collections import defaultdict
from pathlib import Path

base = Path(__file__).resolve().parent
groups = defaultdict(list)
for stamp in ('123943', '124007', '124028', '124051', '124124'):
    with (base / ('floor_20261223_' + stamp + '.csv')).open() as stream:
        for row in csv.DictReader(stream):
            key = stamp, row['action'], int(row['motor'])
            if row['imu_ok'] != '1':
                print('IMU unavailable', key, 'frame', row['frame'])
            groups[key].append(row)

with (base / 'floor_results.csv').open() as stream:
    summary = list(csv.DictReader(stream))
if len(groups) != len(summary):
    raise ValueError('Unexpected number of groups')
data = defaultdict(list)
for ((stamp, action, motor), rows), result in zip(groups.items(), summary):
    speeds = [float(row['rpm']) for row in rows]
    if (action, motor, len(rows)) != (result['action'], int(result['motor']), int(result['frames'])):
        raise ValueError((stamp, action, motor))
    for field, value in [('mean_last4_rpm', stats.mean(speeds[-4:])),
                         ('sd', stats.pstdev(speeds[-4:])), ('peak', max(map(abs, speeds)))]:
        if abs(float(result[field]) - value) > .00501:
            raise ValueError((stamp, action, motor, field, value))
    if action in 'AC' and abs(float(result['pwm_pct'])) > 15:
        continue
    if result['status'] == 'short_test':
        data[action, motor].append(abs(float(result['mean_last4_rpm'])))
print(len(groups), 'groups checked')
config = (base.parents[1] / 'stm32_f407/Core/Inc/config.h').read_text(encoding='utf8')
for name, keys in [('MOVE_REF_RPM', 'L1 R1 F2 B2 B3 F3'),
                   ('SIDE_REF_RPM', 'L1 R1 R2 L2 R3 L3'),
                   ('ROT_RPM', 'A1 C1 A2 C2 A3 C3')]:
    count = 3 if name == 'ROT_RPM' else 1
    expected = [v for a, i in keys.split() for v in data[a, int(i)][-count:]]
    line = config.split('#define ' + name + ' ')[1].splitlines()[0]
    if expected != list(map(float, re.findall(r'-?[0-9.]+', line))):
        raise ValueError((name, expected, line))
    print(name, len(expected), 'matched')

