"""Stationary N10 scan matching, based on calibration/compare_track3.py.
Also reject nearly unconstrained translations and rotations. ROS Melodic / Python 2.
"""

from math import atan2, cos, hypot, sin


def pts(r):
    return [
        ((d * 0.001 * cos(i * r[4] + r[3]), d * 0.001 * sin(i * r[4] + r[3])) if d >= 120 else None)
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
        if 0.018 < h < 0.35 and abs((c[0] - l[0]) * dy - (c[1] - l[1]) * dx) < 0.035 * h:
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
            j = int(round((atan2(y1, x1) - a[3]) / a[4]))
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
        if b1 < 0.01 * len(res) or c1 - bc * bc / b1 < 0.002 * len(res):
            return [x, y, ang, 0, 999]
        dh = (w - bc * v / b1) / (c1 - bc * bc / b1)
        dy = (v - bc * dh) / b1
        dx = (u - ab * dy - ac * dh) / a1
        x += dx
        y += dy
        ang += dh
        if max(abs(dx), abs(dy), abs(dh)) < 0.00015:
            break
    return [x, y, ang, len(res), round(sorted(res)[len(res) // 2] * 1000, 1)]
