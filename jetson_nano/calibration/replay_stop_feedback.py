"""Replay a keyboard drive log through the host-only STM32 stop monitor."""
import argparse
import csv
import json
import subprocess
import sys
from collections import Counter

from analyze_stops import read_log, stops


def replay(log, exe):
    lines = log.readlines()
    frames, _ = read_log(lines)
    by_up = {f.up: f for f in frames}
    inputs = []
    for raw in lines:
        row = json.loads(raw)
        p = dict(x.split('=', 1) for x in row['diag'].split(',') if '=' in x)
        f = by_up[int(p['up'])]
        pose = row.get('pose')
        # ROS yaw has opposite polarity. Approximate the MCU gyro with
        # the latest 50 ms averaged odometry rate, never the encoder fallback.
        valid = (p['imu'] == '2' and p['wd'] == '200/0' and p['fault'] == '0'
                 and pose and 0 <= row['t'] - pose[0] < .1
                 and (any(f.velocity) or f.off))
        values = (f.up, int(bool(valid)), *f.velocity, *f.rpm, -pose[4] if valid else 0.)
        inputs.append(' '.join(map(str, values)) + '\n')
    result = subprocess.run([exe, 'replay'], input=''.join(inputs), text=True,
                            capture_output=True, check=True)
    demands = {}
    for line in result.stdout.splitlines():
        up, *demand = map(int, line.split(','))
        assert len(demand) == 3
        f = by_up[up]
        if any(demand):
            assert f.off and not any(f.velocity)
            assert all(a*b <= 0 for a, b in zip(demand, f.rpm))
            demands[up] = demand
    assert len(result.stdout.splitlines()) == len(inputs)
    writer = csv.writer(sys.stdout, lineterminator='\n')
    writer.writerow('up_ms run_ms status next_nonzero_ms same_direction peak_index'.split())
    counts = Counter()
    for v, duration, z, status, _, end, _ in stops(frames, 0):
        if not (v[0] or v[1]) or v[2] or duration < 200:
            continue
        peak = 0
        for up in range(z.up, z.up+300, 50):
            if up not in by_up or any(by_up[up].velocity):
                break
            peak = max(peak, *map(abs, demands.get(up, [0])))
        nxt = end.up-z.up if status == 'restart' else None
        same = int(end.velocity == v) if nxt is not None else None
        counts['events'] += 1
        counts['suggestions'] += int(peak > 0)
        if same and nxt <= 150:
            counts['short_gaps'] += 1
            counts['short_gap_suggestions'] += int(peak > 0)
        writer.writerow([z.up, duration, status, nxt, same, peak])
    print(dict(counts), file=sys.stderr)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('log', type=argparse.FileType('r', encoding='utf-8'))
    parser.add_argument('exe')
    args = parser.parse_args()
    replay(args.log, args.exe)
