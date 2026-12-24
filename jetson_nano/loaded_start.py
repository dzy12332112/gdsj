"""Short, single-wheel closed-loop starts on clear ground. No command refresh."""
import json
import math
import signal
import sys
import time

import short_ground as sg


def request(wheel, rpm):
    if wheel not in (1, 2) or abs(rpm) != 16:
        raise ValueError("invalid trial")
    theta = -2 * math.pi * (wheel - 1) / 3
    u = rpm * 2 * math.pi * .028 / 60
    return tuple(round(x, 3) for x in
                 (-2*u*math.sin(theta)/3, 2*u*math.cos(theta)/3, u/.390))


def read(port, log):
    t = time.monotonic()
    o, d = (port.readline().decode().strip() for _ in range(2))
    log.write(json.dumps([t, o, d])+'\n')
    if time.monotonic()-t > .12:
        raise RuntimeError('slow serial')
    f = sg.parse(o, d)
    info = dict(x.split('=', 1) for x in d.split(',')[1:])
    if info.get('m2rev') not in ('4','5','6','7','8','9','10','11','12') or info['ground'] != '2' or info['wd'] != '450/0':
        raise RuntimeError('firmware mismatch')
    for k in ('m1raw', 'm2raw', 'm2dir'):
        int(info[k])
    return f, info


def verify(info, wheel, rpm):
    duties = list(map(int, info['ccr'].split('/')))
    cap = 200 if wheel == 1 else 170
    if wheel == 2 and rpm == -16 and info.get('m2rev') in ('11','12') and 0 <= int(info['age']) < 150:
        cap = 180
    if len(duties) != 3:
        raise RuntimeError('invalid duty')
    for i, duty in enumerate(duties, 1):
        target = float(info['M%d' % i].split('/')[0])
        if i != wheel and (duty or abs(target) >= .5):
            raise RuntimeError('other wheel driven')
        if i == wheel and (not math.isfinite(target) or abs(target-rpm) > .5
                           or duty*rpm < 0 or abs(duty) > cap):
            raise RuntimeError('unexpected output')


def tail_rpm(wheel, samples):
    """Signed progress in the requested direction over the last >=100 ms."""
    end, net = samples[-1]
    for start, before in reversed(samples[:-1]):
        dt = (end-start) % 2**32
        if dt >= 100:
            return (net-before)*60000/(sg.COUNTS[wheel-1]*dt)
    return None


def trial(port, log, wheel, rpm):
    cmd = request(wheel, rpm)
    prev = None
    quiet = 0
    for _ in range(60):
        f, info = read(port, log)
        if not sg.idle(f):
            raise RuntimeError('not stationary')
        quiet = quiet+1 if not prev or f.counts == prev.counts else 1
        prev = f
        if quiet == 12:
            break
    else:
        raise RuntimeError('encoder counts did not settle')
    i = wheel-1
    start_counts = prev.counts[i]
    sign = 1 if rpm > 0 else -1
    yaw = travel = 0.
    print('start M%d %+d rpm' % (wheel, rpm), flush=True)
    start = time.monotonic()
    active = False
    samples = []
    try:
        port.write(('V,%.3f,%.3f,%.3f\n' % cmd).encode())
        while True:
            f, info = read(port, log)
            dx, dy, da, ms, _ = sg.advance(prev, f)
            yaw += da
            travel += math.hypot(dx, dy)
            step = ((f.counts[i]-prev.counts[i]+2**31) % 2**32-2**31)*sign
            net = ((f.counts[i]-start_counts+2**31) % 2**32-2**31)*sign
            elapsed = time.monotonic()-start
            if (ms > 70 or abs(yaw) > .15 or travel > .045 or f.rpm > 90
                    or abs(f.w) > 1 or step < -25):
                raise RuntimeError('motion or feedback anomaly')
            if f.cmd != cmd:
                if not active and sg.idle(f) and elapsed < .08:
                    prev = f
                    continue
                raise RuntimeError('unexpected command echo')
            active = True
            verify(info, wheel, rpm)
            samples.append((f.up, net))
            age = int(info['age'])
            if age >= 115 and net < 30:
                print('insufficient start', age, net, flush=True)
                return False
            if age >= 200 or elapsed >= .235:
                rpm_end = tail_rpm(wheel, samples)
                print('end sample', age, net, 'tail RPM', rpm_end, flush=True)
                if rpm_end is None or rpm_end < 4:
                    print('rotation not sustained', flush=True)
                    return False
                return True
            prev = f
    finally:
        sg.stop(port, log)


if __name__ == '__main__':
    import serial
    if sys.argv[1:] not in (['--clear-ground'], ['--clear-ground', '--after-m2-positive'],
                            ['--clear-ground', '--negative-only'],
                            ['--clear-ground', '--m1-only'], ['--clear-ground', '--m1-negative']):
        sys.exit('Requires clear ground')
    for sig in (signal.SIGHUP, signal.SIGTERM):
        signal.signal(sig, sg.interrupt)
    path = 'loaded_%d.jsonl' % int(time.time()*1000)
    print(path, flush=True)
    with serial.Serial('/dev/ttyUSB0', 115200, timeout=.09, write_timeout=.05,
                       exclusive=True) as port, open(path, 'x', 1) as log:
        port.reset_input_buffer()
        for _ in range(6):
            if port.readline().startswith(b'D,'):
                break
        for wheel in (2, 1):
            if wheel == 2 and sys.argv[-1] in ('--m1-only', '--m1-negative'):
                continue
            for rpm in (16, -16):
                if rpm > 0 and (sys.argv[-1] == '--negative-only' or
                                (wheel == 2 and sys.argv[-1] == '--after-m2-positive') or
                                (wheel == 1 and sys.argv[-1] == '--m1-negative')):
                    continue
                if not trial(port, log, wheel, rpm):
                    break
