"""No ROS, serial devices or command publishers. Simulate a 5 m square."""

from __future__ import print_function
import csv
import json
import math
import os
import shutil
import sys
import tempfile
import unittest
import sweep as s


def room(x=0, y=0, h=0):
    mm = []
    step = math.pi / 180
    x, y = s.compose((x, y, h), (0.09, 0, 0))[:2]
    for i in range(360):
        a = h + i * step
        u, v = math.cos(a), math.sin(a)
        r = min(
            (2.5 - math.copysign(1, u) * x) / max(abs(u), 1e-8),
            (2.5 - math.copysign(1, v) * y) / max(abs(v), 1e-8),
        )
        mm.append(int(round(r * 1000)))
    return [0, "s", 0, 0, step, mm]


class Fake(object):
    def __init__(self, mode=""):
        self.t = self.x = self.y = self.u = self.v = 0.0
        self.sent = 0
        self.mode = mode
        self.scan = room()
        self.events = []

    def sleep(self, t):
        self.t += t
        if self.mode != "stall":
            self.x += self.u * t
            self.y += self.v * t

    def command(self, x, y):
        if self.u or self.v:
            if not x and not y:
                self.scan = room(self.x, self.y)
        self.u, self.v = x, y
        self.sent += 1
        self.events.append((self.t, x, y))

    def snapshot(self):
        idle = not (self.u or self.v)
        return (
            (self.x, self.y, 0, self.u, self.v, 0),
            dict(
                ok=self.sent,
                up=self.t,
                age=0,
                idle=idle and self.mode != "runaway",
                wire=(0, 0, 0) if self.mode == "echo" else (-self.u, -self.v, 0),
            ),
            self.scan,
        )

    def link(self):
        if self.mode == "disconnect" and self.u:
            raise s.Halt("disconnect")

    def now(self):
        return self.t

    def reference(self, scan):
        pass

    def begin(self, f, r):
        f.write(json.dumps(r) + "\n")

    def owner(self):
        pass

    def key(self):
        pass

    def finish(self, r):
        pass


class Tests(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.mkdtemp()
        self.addCleanup(shutil.rmtree, self.tmp)
        self.store = s.Store(self.tmp)
        self.addCleanup(self.store.db.close)

    def test_plan(self):
        p = s.plan()
        self.assertEqual(len(p), 1584)
        for v in s.SPEEDS:
            a = [t[2] for t in p if t[1] == v]
            self.assertEqual(len(a), 132)
            self.assertTrue(set(range(0, 361, 45)).issubset(a))
            self.assertTrue(all(1 <= j - i <= 5 for i, j in zip(a, a[1:])))
        path = os.path.join(
            os.path.dirname(__file__), "..", "..", "stm32_f407", "build", "track5_sweep.csv"
        )
        if os.path.exists(path):
            with open(path) as f:
                self.assertEqual(
                    [(v, a) for i, v, a in p],
                    [(float(r["speed_mps"]), int(r["angle_deg"])) for r in csv.DictReader(f)],
                )

    def test_diag(self):
        line = (
            "D,up=9,ok=2,age=3,ccr=0/0/0,track=5,wd=200/0,hold=0,fault=0,imu=2,"
            "V=0.000/0.000/0.000,M1=0/0/0%/0 ,M2=0/0/0%/0 ,M3=0/0/0%/0"
        )
        d = s.diagnostic(line)
        s.healthy(d)
        self.assertTrue(d["idle"])
        for key in ["imu", "hold", "track", "wd", "fault"]:
            d = s.diagnostic(line)
            d["fields"][key] = "bad"
            self.assertRaises(s.Halt, s.healthy, d)
        self.assertFalse(s.diagnostic(line.replace("M3=0/0/0", "M3=0/0/2"))["idle"])

    def test_scan(self):
        a = room()
        expected = (0.4, -0.21, 0.12)
        p, n, mm = s.register(a, room(*expected), (0.45, -0.24, 0.1))
        for x, y in zip(p, expected):
            self.assertAlmostEqual(x, y, places=2)
        a[5][0] = 340
        self.assertRaises(s.Halt, s.clearance, a, 0, 0.5)
        a[5] = [0] * 360
        self.assertRaises(s.Halt, s.register, a, a, (0, 0, 0))

    def test_durable(self):
        io = Fake()
        self.store.remaining = lambda: [(1, 0.05, 0), (2, 0.05, 5)]
        s.batch(io, self.store)
        self.assertEqual(self.store.done, {1, 2})
        with open(self.store.path, "a") as f:
            f.write("uncommitted fragment")
        db = s.Store(self.tmp)
        self.addCleanup(db.db.close)
        self.assertEqual(db.remaining()[0][0], 3)
        with open(db.path) as f:
            self.assertEqual([r["phase"] for r in csv.DictReader(f)], ["test", "return"] * 2)

    def test_faults(self):
        for mode in ["echo", "stall", "disconnect", "runaway"]:
            io = Fake(mode)
            self.assertRaises(
                s.Halt, s.segment, io, self.store, room(), (0, 0, 0), 1, "test", 0.24, 0, 1.2
            )
            self.assertFalse(io.u or io.v)
            self.assertFalse(self.store.done)
        self.assertEqual(len(os.listdir(self.tmp)), 6)

    def test_return_failure(self):
        io = Fake()
        orig = io.begin

        def hook(f, r):
            orig(f, r)
            if r["phase"] == "return":
                io.mode = "stall"

        io.begin = hook
        self.assertRaises(s.Halt, s.batch, io, self.store)
        self.assertEqual(self.store.done, {1})
        self.assertEqual(self.store.remaining()[0][0], 2)

    @unittest.skipUnless(os.environ.get("SWEEP_TEST_ALL") == "1", "long batch")
    def test_all(self):
        io = Fake()
        s.batch(io, self.store)
        self.assertEqual(len(self.store.done), 1584)
        self.assertTrue(math.hypot(io.x, io.y) < 0.046)
        self.assertFalse(io.u or io.v)


if __name__ == "__main__":
    unittest.main()
