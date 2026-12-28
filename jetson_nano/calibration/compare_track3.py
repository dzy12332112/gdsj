"""Compare cardinal motions from local, extracted ROS logs. No ROS or hardware access."""

import argparse, csv, json, math, statistics as st, sys
from pathlib import Path
from math import sin, cos, degrees, atan2, hypot


def rel(o, r):
    x = r[2] - o[2]
    y = r[3] - o[3]
    h = o[4]
    a = r[4] - h
    return [
        round(100 * (x * cos(h) + y * sin(h)), 1),
        round(100 * (y * cos(h) - x * sin(h)), 1),
        round(degrees(atan2(sin(a), cos(a))), 1),
    ]


def pts(r):
    return [
        (
            (d * 0.001 * cos(i * r[4] + r[3]), d * 0.001 * sin(i * r[4] + r[3]))
            if d >= 120
            else None
        )
        for i, d in enumerate(r[5])
    ]


def lines(a):
    p = pts(a)
    z = [None] * len(p)
    for i, c in enumerate(p):
        l = p[i - 2]
        r = p[(i + 2) % len(p)]
        if not c or not l or not r:
            continue
        dx = r[0] - l[0]
        dy = r[1] - l[1]
        h = hypot(dx, dy)
        if (
            0.018 < h < 0.35
            and abs((c[0] - l[0]) * dy - (c[1] - l[1]) * dx) < 0.035 * h
        ):
            z[i] = (c[0], c[1], dy / h, -dx / h)
    return z


def fit(a, b, guess):
    """Robust point-to-line fit of consecutive 2D scans, initialized from odometry."""
    z = lines(a)
    p = [x for x in pts(b) if x]
    x, y, ang = guess
    for it in range(16):
        a1 = ab = ac = b1 = bc = c1 = u = v = w = 0
        c, s = cos(ang), sin(ang)
        res = []
        for X, Y in p[::2]:
            x1 = X * c - Y * s + x
            y1 = Y * c + X * s + y
            j = round((atan2(y1, x1) - a[3]) / a[4])
            d = 0.22**2 if it < 4 else 0.11**2
            best = None
            for k in range(j - 7, j + 8):
                q = z[k % len(z)]
                if q:
                    h = (q[0] - x1) ** 2 + (q[1] - y1) ** 2
                    if h < d:
                        d = h
                        best = q
            if not best:
                continue
            xx, yy, n, m = best
            t = (xx - x1) * n + (yy - y1) * m
            R = m * (x1 - x) - n * (y1 - y)
            res.append(abs(t))
            weight = 1 / (1 + (t / (0.06 if it < 3 else 0.024)) ** 2)
            a1 += n * n * weight
            ab += n * m * weight
            ac += n * R * weight
            b1 += m * m * weight
            bc += m * R * weight
            c1 += R * R * weight
            u += t * n * weight
            v += t * m * weight
            w += t * R * weight
        if len(res) < 28 or a1 < 1e-8:
            return [x, y, ang, 0, 999]
        b1 -= ab * ab / a1
        bc -= ab * ac / a1
        c1 -= ac * ac / a1
        v -= ab * u / a1
        w -= ac * u / a1
        if b1 < 1e-8 or c1 - bc * bc / b1 < 1e-8:
            return [x, y, ang, 0, 999]
        dh = (w - bc * v / b1) / (c1 - bc * bc / b1)
        dy = (v - bc * dh) / b1
        dx = (u - ab * dy - ac * dh) / a1
        x += dx
        y += dy
        ang += dh
        if max(abs(dx), abs(dy), abs(dh)) < 0.00015:
            break
    return [x, y, ang, len(res), round(st.median(res) * 1000, 1)]


def direction(r):
    x, y = r[2:4]
    if not x and not y:
        return "turn" if r[4] else "-"
    if abs(x) > abs(y):
        return "W" if x > 0 else "S"
    return "A" if y > 0 else "D"


def compare(file, laser_x=.09):
    with open(file) as f:
        data = list(map(json.loads, f))
    O = [r for r in data if r[1] == "o"]
    L = [r for r in data if r[1] == "s"]

    def at(t):
        return min(O, key=lambda r: abs(r[0] - t))

    seq = []
    for r in data:
        if r[1] != "c":
            continue
        k = direction(r)
        if not seq or seq[-1][1] != k:
            seq.append([r[0], k])
    ranges = []
    for i, (a, k) in enumerate(seq[:-1]):
        if k == "-":
            continue
        b = seq[i + 1][0]
        if ranges and ranges[-1][-1] == k and a - ranges[-1][1] < 0.9:
            ranges[-1] = (ranges[-1][0], b, k)
        else:
            ranges.append((a, b, k))
    for i, (t, release, key) in enumerate(ranges):
        if key == "turn":
            continue
        start = max(t - 0.1, (t + ranges[i - 1][1]) * 0.5) if i else t - 0.1
        end = (
            min(release + 0.55, (release + ranges[i + 1][0]) * 0.5)
            if i + 1 < len(ranges)
            else release + 0.55
        )
        if end > O[-1][0] or end > L[-1][2]+.2:
            print("Incomplete feedback, omitted", key, t)
            continue
        ss = [r for r in L if start <= r[2] + 0.06 < end]
        x = y = h = 0
        matches = []
        for a, b in zip(ss, ss[1:]):
            u, v, w = rel(at(a[2] + 0.06), at(b[2] + 0.06))
            g = [u / 100, v / 100, math.radians(w)]
            dx, dy, dh, n, med = fit(a, b, g)
            if med > 16 or n < 112:
                sol = [
                    fit(a, b, [0, 0, 0]),
                    fit(a, b, [-g[0], -g[1], -g[2]]),
                    [dx, dy, dh, n, med],
                ]
                dx, dy, dh, n, med = min(sol, key=lambda q: q[4] - 0.13 * q[3])
            x += dx * cos(h) - dy * sin(h)
            y += dx * sin(h) + dy * cos(h)
            h += dh
            matches.append((n, med))
        if not matches:
            print("Insufficient scans for short tap", key, t)
            continue
        if min(n for n, m in matches) == 0:
            raise ValueError("missing or singular scan pair")
        yield [
            key,
            round(t, 3),
            round(release, 3),
            *rel(at(start), at(end)),
            rel(at(start), at(release))[2],
            rel(at(release), at(end))[2],
            round(100 * (x + laser_x * (1 - cos(h))), 1),
            round(100 * (y - laser_x * sin(h)), 1),
            round(degrees(h), 1),
            min(n for n, m in matches),
            max(m for n, m in matches),
        ]


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--laser-x", type=float, default=.09, help="laser forward offset in metres")
    parser.add_argument("files", nargs="+")
    args = parser.parse_args()
    for file in args.files:
        with Path(file).with_suffix(".csv").open("w", newline="") as out:
            w = csv.writer(out)
            w.writerow(
                "key start_s zero_cmd_s odom_forward_cm odom_left_cm odom_yaw_deg yaw_at_zero_cmd_deg yaw_after_zero_cmd_deg laser_forward_cm laser_left_cm laser_yaw_deg min_inlier_count max_median_residual_mm".split()
            )
            for row in compare(file, args.laser_x):
                print(row)
                w.writerow(row)
