# coding: utf-8
"""Real vehicle sweep. ROS I/O lives in sweep_ros.py. No movement on import."""
from __future__ import print_function
import csv
import json
import os
import sqlite3
import sys
import time
from math import atan2, cos, degrees, hypot, isinf, isnan, radians, sin

from sweep_laser import fit

LASER_X = 0.09  # metres ahead of base_link
ROOT = os.path.expanduser("~/sweep1584")
SPEEDS = (0.05, 0.10, 0.15, 0.20, 0.24, 0.30, 0.40, 0.50, 0.65, 0.80, 1.0, 1.2)
COLUMNS = (
    "id phase status speed_mps angle_deg duration_s cmd_s expected_m "
    "odom_along_m odom_cross_m odom_yaw_deg laser_along_m laser_cross_m "
    "laser_yaw_deg laser_angle_error_deg inliers median_mm peak_mps "
    "peak_pwm_pct settle_s origin_distance_m file reason"
).split()


def plan():
    rows = []
    for v in SPEEDS:
        seed, a = 20261224, 0
        while a <= 360:
            rows.append((len(rows) + 1, v, a))
            seed = (1664525 * seed + 1013904223) & 0xFFFFFFFF
            a += min(1 + (seed >> 16) % 5, 45 - a % 45)
    return rows


class Halt(Exception):
    pass


def require(ok, why):
    if not ok:
        raise Halt(why)


def finite(x):
    return not (isinf(x) or isnan(x))


def diagnostic(line):
    f = dict(i.strip().split("=", 1) for i in line.split(",") if "=" in i)
    motors = [f["M%d" % i].replace("%", "").split("/") for i in (1, 2, 3)]
    target, rpm, pwm, counts = [list(map(float, col)) for col in zip(*motors)]
    wire = list(map(float, f["V"].split("/")))
    require(
        len(wire) == 3 and all(finite(x) for x in wire + target + rpm + pwm + counts),
        "invalid motor report",
    )
    idle = f["ccr"] == "0/0/0" and not any(wire + target + pwm) and max(map(abs, rpm)) < 2
    return dict(
        up=int(f["up"]),
        ok=int(f["ok"]),
        age=int(f["age"]),
        wire=wire,
        idle=idle,
        pwm=max(map(abs, pwm)),
        fields=f,
    )


def healthy(d):
    f = d["fields"]
    for key, expected in [
        ("track", "5"),
        ("wd", "200/0"),
        ("hold", "0"),
        ("fault", "0"),
        ("imu", "2"),
    ]:
        require(f.get(key) == expected, "%s=%s" % (key, f.get(key)))


def rotate(x, y, h):
    return x * cos(h) - y * sin(h), x * sin(h) + y * cos(h)


def wrap(h):
    return atan2(sin(h), cos(h))


def relative(p, q):
    x, y = rotate(q[0] - p[0], q[1] - p[1], -p[2])
    return x, y, wrap(q[2] - p[2])


def compose(p, delta):
    x, y = rotate(delta[0], delta[1], p[2])
    return p[0] + x, p[1] + y, wrap(p[2] + delta[2])


def register(ref, scan, guess):
    # Transform the initial guess and the fit between body and laser origins.
    x, y, h = guess
    dx, dy, a, n, mm = fit(ref, scan, (x + LASER_X * (cos(h) - 1), y + LASER_X * sin(h), h))
    pos = dx + LASER_X * (1 - cos(a)), dy - LASER_X * sin(a), wrap(a)
    require(n >= 80 and mm <= 20, "laser fit weak (%d points, %.1f mm)" % (n, mm))
    require(
        hypot(pos[0] - x, pos[1] - y) < 0.07 + 0.3 * hypot(x, y) and abs(wrap(a - h)) < radians(7),
        "laser/odometry mismatch",
    )
    return pos, n, mm


def clearance(scan, a, distance):
    # Reject a blocked corridor or missing forward observations. A planar
    # scan cannot see low objects, drop-offs or the whole swept volume.
    seen = 0
    for i, mm in enumerate(scan[5]):
        if not mm:
            continue
        b = scan[3] + i * scan[4] - a
        x = 0.001 * mm * cos(b) + LASER_X * cos(a)
        y = 0.001 * mm * sin(b) - LASER_X * sin(a)
        if cos(b) > 0.96:
            seen += 1
        require(not (-0.2 < x < distance + 0.65 and abs(y) < 0.40), "obstacle near path")
    require(seen >= 8, "insufficient laser coverage")


class Store(object):
    """The transaction is authoritative. Rebuild the CSV after a torn append."""

    def __init__(self, root):
        self.root = root
        if not os.path.isdir(root):
            os.makedirs(root)
        self.db = sqlite3.connect(os.path.join(root, "run.sqlite"))
        self.db.execute("PRAGMA synchronous=FULL")
        self.db.execute(
            "CREATE TABLE IF NOT EXISTS attempts (id INTEGER PRIMARY KEY, row_json TEXT)"
        )
        self.db.commit()
        self.path = os.path.join(root, "results.csv")
        self.done = set()
        with self.csvfile(self.path + ".tmp", "w") as f:
            out = csv.writer(f)
            out.writerow(COLUMNS)
            for (row,) in self.db.execute("SELECT row_json FROM attempts ORDER BY id"):
                r = json.loads(row)
                self.mark(r)
                out.writerow([r.get(k, "") for k in COLUMNS])
            sync(f)
        getattr(os, "replace", os.rename)(self.path + ".tmp", self.path)

    @staticmethod
    def csvfile(path, mode):
        if sys.version_info[0] == 2:
            return open(path, mode + "b")
        return open(path, mode, newline="")

    def mark(self, r):
        if r["phase"] == "test" and r["status"] == "recorded":
            self.done.add(r["id"])

    def save(self, r):
        with self.db:
            self.db.execute(
                "INSERT INTO attempts(row_json) VALUES (?)", (json.dumps(r, allow_nan=False),)
            )
        self.mark(r)
        with self.csvfile(self.path, "a") as f:
            csv.writer(f).writerow([r.get(k, "") for k in COLUMNS])
            sync(f)

    def remaining(self):
        return [p for p in plan() if p[0] not in self.done]


def sync(f):
    f.flush()
    os.fsync(f.fileno())


def stationary(o, d):
    return d["idle"] and hypot(*o[3:5]) < 0.015 and abs(o[5]) < 0.06


def settle(io):
    start = io.now()
    since = None
    while io.now() - start < 2.5:
        io.command(0, 0)
        io.sleep(0.05)
        o, d, s = io.snapshot()
        if not stationary(o, d):
            since = None
        elif since is None:
            since = io.now()
        elif io.now() - since >= 0.6:
            return o, d, s, since - start
    raise Halt("stop NOT verified")


def drive(io, r, initial):
    """Only this loop may request nonzero velocity. No background renewals."""
    o0, d0, _ = initial
    speed, a, dt = r["speed_mps"], radians(r["angle_deg"]), r["duration_s"]
    x, y = rotate(speed, 0, a)
    start = last = None
    ack = False
    while True:
        io.link()
        o, d, scan = io.snapshot()
        u, v, h = relative(o0, o)
        along, cross = rotate(u, v, -a)
        elapsed = 0 if start is None else io.now() - start
        clearance(scan, a - h, speed * max(0, dt - elapsed) + 0.25 * speed)
        require(
            abs(h) < radians(12)
            and abs(cross) < 0.14
            and along > -0.04
            and along < speed * dt + 0.1,
            "trajectory outside segment",
        )
        require(hypot(*o[3:5]) < speed * 1.6 + 0.15, "unexpected speed")
        if start is None:
            require(stationary(o, d), "not stationary")
        else:
            require(io.now() - last < 0.14, "command timing gap")
            require(d["up"] >= d0["up"], "board restarted")
            matched = (
                d["ok"] > d0["ok"]
                and d["age"] < 145
                and max(abs(i + j) for i, j in zip(d["wire"], (x, y, 0))) < 0.0011
            )
            ack = ack or matched
            require(matched or (not ack and elapsed < 0.18), "missing velocity echo")
            require(elapsed < 0.36 or along > 0.12 * speed * elapsed, "no progress")
            if io.now() - start >= dt:
                require(ack, "no velocity echo")
                break
        io.key()
        last = io.now()
        if start is None:
            start = last
        io.command(x, y)
        remaining = start + dt - io.now()
        if remaining <= 0.05:
            io.sleep(max(0, remaining))
            require(ack and io.now() - last < 0.14, "motion not confirmed")
            break
        io.sleep(0.05)


def segment(io, store, origin, pose, num, phase, speed, deg, dt):
    import tempfile

    fd, path = tempfile.mkstemp(prefix="%04d_%s_" % (num, phase), suffix=".jsonl", dir=store.root)
    raw = os.fdopen(fd, "w")
    r = dict(
        id=num,
        phase=phase,
        status="interrupted",
        speed_mps=speed,
        angle_deg=deg,
        duration_s=dt,
        expected_m=speed * dt,
        file=os.path.basename(path),
    )
    print("%04d/1584 %s  %.2f m/s  %.1f deg  %.3f s" % (num, phase, speed, deg, dt))
    io.begin(raw, r)
    try:
        o0, d0, s0 = io.snapshot()
        p, _, _ = register(origin, s0, pose)
        require(
            hypot(p[0] - pose[0], p[1] - pose[1]) < 0.035
            and abs(wrap(p[2] - pose[2])) < radians(2),
            "moved while idle",
        )
        io.owner()
        try:
            drive(io, r, (o0, d0, s0))
        finally:
            io.command(0, 0)
            o, d, s, delay = settle(io)
            r["settle_s"] = round(delay, 4)
        delta = relative(o0, o)
        end, n, mm = register(origin, s, compose(p, delta))
        measured = relative(p, end)
        a = radians(deg)
        for label, motion in [("odom", delta), ("laser", measured)]:
            u, v = rotate(motion[0], motion[1], -a)
            r[label + "_along_m"] = round(u, 5)
            r[label + "_cross_m"] = round(v, 5)
            r[label + "_yaw_deg"] = round(degrees(motion[2]), 3)
        r.update(
            inliers=n,
            median_mm=mm,
            origin_distance_m=round(hypot(*end[:2]), 4),
            laser_angle_error_deg=round(degrees(atan2(v, u)), 3),
        )
        require(
            0.35 * speed * dt < u < 1.6 * speed * dt + 0.04
            and abs(v) < 0.14
            and abs(degrees(measured[2])) < 12
            and r["odom_along_m"] > 0.2 * speed * dt,
            "check displacement / heading",
        )
        require(r["origin_distance_m"] < 0.90, "too far from reference")
        r["status"] = "recorded"
        return end
    except BaseException as e:
        r["reason"] = str(e) or type(e).__name__
        raise
    finally:
        try:
            io.finish(r)
            sync(raw)
        finally:
            raw.close()
        store.save(r)
        print("%s  %d/1584  %s" % (r["status"], len(store.done), r["file"]))


def batch(io, store):
    pending = store.remaining()
    if not pending:
        return
    _, _, origin, _ = settle(io)
    pose = (0.0, 0.0, 0.0)
    register(origin, origin, pose)
    io.reference(origin)
    for num, speed, deg in pending:
        io.key()
        dt = min(1.2, 0.5 / speed)
        pose = segment(io, store, origin, pose, num, "test", speed, deg, dt)
        # Return in body coordinates, using the initial stationary scan as
        # the reference for every correction. No integration across trials.
        for _ in range(4):
            distance = hypot(*pose[:2])
            if distance <= 0.045:
                break
            dx, dy = rotate(-pose[0], -pose[1], -pose[2])
            v = min(speed, 0.22, max(0.08, distance))
            t = min(3.0, 0.94 * distance / v)
            pose = segment(io, store, origin, pose, num, "return", v, degrees(atan2(dy, dx)), t)
            require(hypot(*pose[:2]) < distance - 0.008, "return not converging")
        require(hypot(*pose[:2]) <= 0.045, "return incomplete")


if __name__ == "__main__":
    if sys.argv[1:] == ["--plan"]:
        for i, v, a in plan():
            print("%04d %.2f %d %.4f" % (i, v, a, min(1.2, 0.5 / v)))
    elif sys.argv[1:] == ["--status"]:
        db = Store(ROOT)
        left = db.remaining()
        print("%d/1584 recorded, next=%s, %s" % (len(db.done), left[:1], db.path))
    else:
        sys.exit("Use ~/sweep.sh")
