"""Single-wheel lifted sweep. No device access without --lifted-ready."""
import argparse
import csv
import json
from pathlib import Path
from cal3 import Runner

LEVELS = (80, 90, 100, 120, 140) + tuple(range(150, 801, 25))
PLAN = [(m, s*d) for d in LEVELS for s in (1, -1) for m in (1, 2, 3)]


class FullRunner(Runner):
    def __init__(self, port, log):
        super().__init__(port, log)
        self.no_motion = 0

    def read(self, idle=False):
        d = super().read(idle)
        if d.get('gcal') != '2':
            raise RuntimeError('legacy PWM batch unavailable on closed-loop firmware')
        if d['fw'] != 'full1' or d.get('lift') != '1':
            raise RuntimeError('full1 single-wheel firmware required')
        # Stop a failed start before the end of the open-loop pulse.
        active = [i for i,c in enumerate(d['ccr']) if c]
        if len(active) == 1 and abs(d['rpm'][active[0]]) < 4:
            self.no_motion += 1
            if self.no_motion >= 3:
                raise RuntimeError('no rotation M%d' % (active[0]+1))
        else:
            self.no_motion = 0
        if len(active) == 1:
            i = active[0]
            if d['pk'][i] >= 100 and abs(d['rpm'][i]) < .5*d['pk'][i]:
                raise RuntimeError('speed collapsed at constant PWM M%d' % (i+1))
        return d


def run(root, port, extended=False, wheels=(1,2,3)):
    if not wheels or not set(wheels) <= {1,2,3}:
        raise ValueError('invalid wheel selection')
    root.mkdir(parents=True, exist_ok=True)
    path = root/'rpm.csv'
    done = set()
    if path.exists():
        with path.open() as f:
            for r in csv.DictReader(f):
                if r.get('valid') == '1':
                    done.add((int(r['motor']), int(r['permille'])))
    with (root/'frames.tsv').open('a', buffering=1) as log, path.open('a', newline='') as f, (root/'samples.jsonl').open('a', buffering=1) as samples:
        out = csv.writer(f)
        if not f.tell():
            out.writerow(['motor','permille','tail_rpm','sd_rpm','peak_abs_rpm','frames','valid'])
        runner = FullRunner(port, log)
        runner.extended = extended
        port.reset_input_buffer()
        port.readline()
        runner.settle()
        for m, d in PLAN:
            if m not in wheels or (m,d) in done:
                continue
            data = runner.measure('M%d_%+d' % (m,d), (m-1,d))
            expected = 12 if extended else 8
            if abs(data['samples']-expected)>1:
                raise RuntimeError('incomplete pulse')
            samples.write(json.dumps(data)+'\n')
            motor = data['motors'][m-1]
            row = [m,d,motor['rpm'],motor['sd'],max(data['control_peak'],motor['peak']),data['samples'],1]
            out.writerow(row)
            f.flush()
            print(row, flush=True)


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    p.add_argument('--lifted-ready', metavar='PORT')
    p.add_argument('--extended', action='store_true')
    p.add_argument('--wheels', type=int, nargs='+', choices=(1,2,3), default=[1,2,3])
    p.add_argument('--output', type=Path)
    args = p.parse_args()
    if args.lifted_ready:
        import serial
        with serial.Serial(args.lifted_ready,115200,timeout=.15,write_timeout=.1,exclusive=True) as port:
            base = args.output or Path(__file__).resolve().parents[1]/'calibration/lift80'
            run(base/'long600' if args.extended else base, port, args.extended, args.wheels)
    else:
        print(len([m for m,d in PLAN if m in args.wheels]), 'pulses, wheels',
              args.wheels, 'ms', 600 if args.extended else 400, 'percent:', [d/10 for d in LEVELS])
