"""Offline stop audit for live/drive JSONL and extracted t3/t4 ROS records.

Run with Python 3. No ROS connection, serial access or motion commands.
"""
import argparse
import csv
import json
import math
import sys
from collections import namedtuple


Frame = namedtuple("Frame", "up velocity off rpm counts stamp")
CPR = (7545.6, 7480.8, 7476.5)


def read_log(lines):
    frames, scans = [], []
    for line in lines:
        row = json.loads(line)
        stamp = None
        if isinstance(row, list):
            if row[1] == "s":
                scans.append(row)
            if row[1] != "d":
                continue
            stamp, diag = row[0], row[2]
        else:
            diag = row.get("diag")
        if not diag:
            continue
        p = dict(x.split("=", 1) for x in diag.split(",") if "=" in x)
        up = int(p["up"])
        if frames and up == frames[-1].up:
            continue
        motors = [p[key].split("/") for key in ("M1", "M2", "M3")]
        off = p["ccr"] == "0/0/0" and all(
            float(m[0]) == 0 and float(m[2].rstrip("%")) == 0 for m in motors)
        frames.append(Frame(up, tuple(map(float, p["V"].split("/"))), off,
                            tuple(float(m[1]) for m in motors),
                            tuple(map(int, p["sum"].split("/"))), stamp))
    return frames, scans


def encoder_cm(first, last):
    # Net translation in body axes, before lateral trim or yaw compensation.
    a, b, c = [((y - x + 2**31) % 2**32 - 2**31) * 2 * math.pi * 2.8 / n
               for x, y, n in zip(first.counts, last.counts, CPR)]
    return math.hypot((b - c) / math.sqrt(3), (2*a - b - c) / 3)


def stops(frames, min_run_ms):
    start = None
    for i, f in enumerate(frames):
        if i and not 0 < f.up - frames[i-1].up <= 75:
            start = None
        if any(f.velocity):
            if start is None:
                start = f.up
            continue
        if start is None:
            continue
        duration, start = f.up - start, None
        if duration < min_run_ms:
            continue
        quiet = 0
        status = "end"
        for j in range(i, len(frames)):
            r = frames[j]
            if j > i and not 0 < r.up - frames[j-1].up <= 75:
                status = "gap"
                break
            if any(r.velocity):
                status = "restart"
                break
            if not r.off:
                status = "output_at_zero"
                break
            quiet = quiet + 1 if all(abs(x) < 4 for x in r.rpm) else 0
            if quiet == 3:
                status = "quiet"
                break
        settled = frames[j-2] if status == "quiet" else None
        # A stopped encoder cannot establish that the body stopped. Look for
        # another 400 ms of low RPM, without crossing a restart or data gap.
        follow = None
        if settled and settled.stamp is not None:
            prev = r
            for k in range(j+1, len(frames)):
                sample = frames[k]
                if (not 0 < sample.up - prev.up <= 75 or any(sample.velocity)
                        or not sample.off or not all(abs(x) < 4 for x in sample.rpm)):
                    break
                if sample.up - settled.up >= 400:
                    follow = sample
                    break
                prev = sample
        yield frames[i-1].velocity, duration, f, status, settled, r, follow


def laser_net_cm(scans, first, last, inside=False, laser_x=.09):
    """Compare scans nearest the two reports, without a wheel odometry seed."""
    if not scans or first.stamp is None or last.stamp is None:
        return ""
    if __package__:
        from .compare_track3 import fit
    else:
        from compare_track3 import fit
    # N10 timestamps denote sweep start. Use the project's 60 ms midpoint.
    if inside:
        # Both complete sweeps must fit within the low-RPM window.
        window = [s for s in scans if first.stamp <= s[2] < s[0] <= last.stamp]
        if len(window) < 2:
            return ""
        a, b = window[0], window[-1]
    else:
        a, b = [min(scans, key=lambda s: abs(s[2] + .06 - t))
                for t in (first.stamp, last.stamp)]
        if (abs(a[2] + .06 - first.stamp) > .065 or
                abs(b[2] + .06 - last.stamp) > .065 or b[2] <= a[2]):
            return ""
    x = y = yaw = 0
    segment = [s for s in scans if a[2] <= s[2] <= b[2]]
    for prev, cur in zip(segment, segment[1:]):
        if not 0 < cur[2] - prev[2] < .2:
            return ""
        dx, dy, dh, matches, residual_mm = fit(prev, cur, [0, 0, 0])
        if matches < 112 or residual_mm > 16:
            return ""
        x += dx * math.cos(yaw) - dy * math.sin(yaw)
        y += dx * math.sin(yaw) + dy * math.cos(yaw)
        yaw += dh
    return round(100 * math.hypot(x + laser_x*(1 - math.cos(yaw)), y - laser_x*math.sin(yaw)), 2)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("log", type=argparse.FileType("r", encoding="utf-8"))
    parser.add_argument("--min-run-ms", type=int, default=350)
    parser.add_argument("--laser-x", type=float, default=.09, help="laser forward offset in metres")
    args = parser.parse_args()
    frames, scans = read_log(args.log)
    writer = csv.writer(sys.stdout, lineterminator="\n")
    writer.writerow(["up_ms", "previous_V", "run_ms", "rpm_at_zero", "status",
                     "quiet_ms", "encoder_net_cm", "laser_net_cm", "laser_after_quiet_cm",
                     "restart_ms", "next_V"])
    for v, duration, first, status, last, end, follow in stops(frames, args.min_run_ms):
        writer.writerow([first.up, "/".join(map(str, v)), duration,
                         "/".join(map(str, first.rpm)), status,
                         last.up - first.up if last else "",
                         round(encoder_cm(first, last), 2) if last else "",
                         laser_net_cm(scans, first, last, laser_x=args.laser_x) if last else "",
                         laser_net_cm(scans, last, follow, inside=True, laser_x=args.laser_x) if follow else "",
                         end.up - first.up if status == "restart" else "",
                         "/".join(map(str, end.velocity)) if status == "restart" else ""])


if __name__ == "__main__":
    main()
