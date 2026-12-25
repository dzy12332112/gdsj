# coding: utf-8
"""ROS1 hardware adapter. Only the foreground controller publishes commands."""
from __future__ import print_function
import ctypes
import json
import math
import os
import select
import signal
import subprocess
import sys
import tempfile
import threading
import time

from sweep import (
    ROOT,
    Store,
    batch,
    diagnostic,
    finite,
    healthy,
    require,
    Halt,
    stationary,
    sync,
    register,
)

clock = getattr(time, "monotonic", lambda: os.times()[4])


def x11_worker():
    # Isolate Xlib: a broken display may kill this helper, never the logger.
    lib = ctypes.CDLL("libX11.so.6")
    lib.XOpenDisplay.restype = ctypes.c_void_p
    lib.XSync.argtypes = [ctypes.c_void_p, ctypes.c_int]
    display = lib.XOpenDisplay(None)
    if not display:
        sys.exit(1)
    while os.read(0, 1) == b"?":
        lib.XSync(display, 1)
        os.write(1, b"!")


def probe(worker, timeout):
    os.write(worker.stdin.fileno(), b"?")
    reply(worker, timeout)


def reply(worker, timeout):
    require(
        select.select([worker.stdout], [], [], timeout)[0]
        and os.read(worker.stdout.fileno(), 1) == b"!",
        "X11 link lost or slow",
    )


def scan_values(msg, t):
    require(
        msg.header.frame_id == "laser_link"
        and msg.angle_increment > 0
        and abs(msg.angle_increment * len(msg.ranges) - 2 * math.pi) < 0.05,
        "invalid scan geometry",
    )
    mm = [int(round(x * 1000)) if 0.12 <= x <= 10 else 0 for x in msg.ranges]
    require(sum(x > 0 for x in mm) >= 180, "sparse laser scan")
    return [t, "s", t - msg.scan_time, msg.angle_min, msg.angle_increment, mm]


def readonly_topics():
    import rospy
    from sensor_msgs.msg import LaserScan
    from std_msgs.msg import String
    from nav_msgs.msg import Odometry

    rospy.init_node("sweep_readonly", anonymous=True)
    points = set()
    for i in range(6):
        d = diagnostic(rospy.wait_for_message("/chassis/diag", String, timeout=2).data)
        healthy(d)
        require(d["idle"], "wheels or outputs not idle")
        points.add(d["up"])
    require(len(points) == 6, "stale MCU")
    rospy.wait_for_message("/odom", Odometry, timeout=2)
    scans = [
        scan_values(rospy.wait_for_message("/scan", LaserScan, timeout=2), clock())
        for _ in range(2)
    ]
    p, n, mm = register(scans[0], scans[1], (0, 0, 0))
    print(
        "ROS read only. track=5 hold=0 wd=200/0 imu=2 idle x6. Laser %d points, %.1f mm." % (n, mm)
    )


def readonly():
    import serial

    p = serial.Serial(os.environ["BASE_PORT"], 115200, timeout=0.15)
    try:
        end = clock() + 4
        seen = set()
        while clock() < end:
            line = p.readline(640)
            if not (line.startswith(b"D,") and line.endswith(b"\n")):
                continue
            d = diagnostic(line.decode("ascii").strip())
            healthy(d)
            require(d["idle"], "nonzero wheels or output")
            seen.add(d["up"])
            if len(seen) >= 6:
                print("track=5 hold=0 wd=200/0 imu=2 idle x6. No commands sent.")
                return
        raise Halt("no fresh diagnostic frames")
    finally:
        p.close()


class Vehicle(object):
    now = staticmethod(clock)
    sleep = staticmethod(time.sleep)

    def __init__(self, worker):
        import rospy
        from nav_msgs.msg import Odometry
        from geometry_msgs.msg import Twist
        from std_msgs.msg import String
        from sensor_msgs.msg import LaserScan

        self.worker = worker
        self.pending = None
        self.rospy = rospy
        self.Twist = Twist
        self.failed = self.raw = self.stop = None
        self.latest = {}
        self.lock = threading.RLock()
        rospy.init_node("real_sweep", disable_signals=True)
        self.pub = rospy.Publisher("/cmd_vel", Twist, queue_size=1, tcp_nodelay=True)
        self.subs = [
            rospy.Subscriber(t, c, self.receive, callback_args=k, queue_size=1, tcp_nodelay=True)
            for t, c, k in [
                ("/chassis/diag", String, "d"),
                ("/odom", Odometry, "o"),
                ("/scan", LaserScan, "s"),
            ]
        ]

    def key(self):
        require(not self.stop and not self.rospy.is_shutdown(), "stop requested")
        require(not select.select([0], [], [], 0)[0], "keyboard stop / terminal closed")

    def link(self):
        # One outstanding ping. Wi-Fi latency must never delay the zero command.
        self.key()
        if self.pending is not None:
            require(clock() - self.pending < .4, "X11 heartbeat lost")
            if not select.select([self.worker.stdout], [], [], 0)[0]:
                return
            reply(self.worker, 0)
        self.pending = clock()
        os.write(self.worker.stdin.fileno(), b"?")

    def owner(self):
        self.key()
        if self.pending is not None:
            reply(self.worker, 1)
            self.pending = None
        probe(self.worker, 1)
        code, why, state = self.rospy.get_master().getSystemState()
        require(code == 1, str(why))
        pubs, subs, _ = state
        for table, topic, node in [
            (pubs, "/cmd_vel", "/real_sweep"),
            (subs, "/cmd_vel", "/chassis"),
            (pubs, "/odom", "/chassis"),
            (pubs, "/chassis/diag", "/chassis"),
            (pubs, "/scan", "/lslidar_driver_node"),
        ]:
            require(dict(table).get(topic) == [node], "unexpected ROS owner " + topic)
        disk = os.statvfs(ROOT)
        require(disk.f_bavail * disk.f_frsize > 100 * 1024 * 1024, "disk space low")

    def write(self, t, kind, values):
        if self.raw:
            if kind == "s":
                values = [round(values[0] - self.epoch, 5)] + values[1:]
            self.raw.write(
                json.dumps(
                    [round(t - self.epoch, 5), kind] + list(values),
                    allow_nan=False,
                    separators=(",", ":"),
                )
                + "\n"
            )
            self.raw.flush()

    def receive(self, msg, k):
        t = clock()
        try:
            if k == "o":
                p, v = msg.pose.pose, msg.twist.twist
                o = p.orientation
                data = [
                    p.position.x,
                    p.position.y,
                    2 * math.atan2(o.z, o.w),
                    v.linear.x,
                    v.linear.y,
                    v.angular.z,
                ]
                require(all(map(finite, data)), "invalid odometry")
                value = data
            elif k == "d":
                data = [msg.data]
                value = diagnostic(msg.data)
            else:
                value = scan_values(msg, t)
                data = value[2:]
            with self.lock:
                self.write(t, k, data)
                old = self.latest.get(k)
                if k == "d" and old:
                    require(value["up"] > old[1]["up"], "stalled or restarted MCU")
                if self.raw:
                    if k == "d":
                        self.pwm = max(self.pwm, value["pwm"])
                        healthy(value)
                    if k == "o":
                        self.peak = max(self.peak, math.hypot(*value[3:5]))
                self.latest[k] = t, value, data
        except Exception as e:
            self.failed = str(e) or "invalid sensor message"

    def snapshot(self):
        with self.lock:
            require(self.failed is None, self.failed)
            require(self.pub.get_num_connections() == 1, "chassis connection lost")
            for k in "ods":
                require(
                    k in self.latest
                    and 0 <= clock() - self.latest[k][0] < (0.35 if k == "s" else 0.155),
                    "stale feedback " + k,
                )
            o, d, s = [self.latest[k][1] for k in "ods"]
            healthy(d)
            return o, d, s

    def begin(self, f, r):
        with self.lock:
            self.epoch = clock()
            self.peak = self.pwm = 0.0
            self.first = self.zero = None
            self.raw = f
            self.write(self.epoch, "meta", [time.time(), self.ref_name, r])
            for k, (t, _, values) in self.latest.items():
                self.write(t, k, values)
            sync(f)

    def reference(self, s):
        fd, path = tempfile.mkstemp(dir=ROOT, prefix="reference_", suffix=".json")
        self.ref_name = os.path.basename(path)
        with os.fdopen(fd, "w") as f:
            json.dump(s, f)
            sync(f)

    def finish(self, r):
        with self.lock:
            try:
                if self.first is not None and self.zero is not None:
                    r["cmd_s"] = round(self.zero - self.first, 4)
                r.update(peak_pwm_pct=self.pwm, peak_mps=round(self.peak, 4))
                self.write(clock(), "result", [r])
            finally:
                self.raw = None

    def command(self, x, y):
        msg = self.Twist()
        msg.linear.x, msg.linear.y = x, y
        if x or y:
            self.key()
            self.snapshot()
        t = clock()
        self.pub.publish(msg)
        with self.lock:
            if self.raw:
                if (x or y) and self.first is None:
                    self.first = t
                if not (x or y) and self.first is not None and self.zero is None:
                    self.zero = t
                self.write(t, "c", [x, y, 0.0])

    def ready(self):
        deadline = clock() + 20
        error = ""
        while clock() < deadline:
            self.key()
            try:
                o, d, _ = self.snapshot()
                require(stationary(o, d), "wheels moving or nonzero command")
                self.owner()
                return
            except Halt as e:
                error = str(e)
                time.sleep(0.15)
        raise Halt(error)


def run(store, worker):
    import termios
    import tty

    vehicle = Vehicle(worker)

    def stop(signum, frame):
        vehicle.stop = signum

    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, stop)
    old = termios.tcgetattr(0)
    try:
        vehicle.ready()
        print("track=5   %d/1584   next=%s" % (len(store.done), store.remaining()[0]))
        print("实车连续测试。确认已验证停车和失联撤驱，车在空场中央，人员隔离，现场可独立断电。")
        print("仅在能全程看护时输入 RUN 并回车。运行中按空格中止，异常立即独立断电。")
        termios.tcflush(0, termios.TCIFLUSH)
        while not select.select([0], [], [], 0.1)[0]:
            require(not vehicle.stop, "cancelled")
        require(os.read(0, 128).strip() == b"RUN", "cancelled")
        tty.setcbreak(0, termios.TCSANOW)
        for i in (3, 2, 1):
            print(i)
            for _ in range(10):
                vehicle.key()
                time.sleep(0.1)
        vehicle.ready()
        batch(vehicle, store)
        print("1584/1584 recorded")
    finally:
        try:
            for _ in range(4):
                vehicle.command(0, 0)
                time.sleep(0.05)
        finally:
            termios.tcsetattr(0, termios.TCSANOW, old)
            vehicle.rospy.signal_shutdown("sweep exit")


def main():
    if sys.argv[1:] == ["--x11"]:
        return x11_worker()
    require(
        sys.argv[1:] == ["--topics"]
        or (
            sys.argv[1:] in (["--check"], ["--run"])
            and os.environ.get("ROS_MASTER_URI") == "http://127.0.0.1:11584"
        ),
        "use ~/sweep.sh",
    )
    worker = subprocess.Popen(
        [sys.executable, "-B", __file__, "--x11"],
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        close_fds=True,
    )
    try:
        probe(worker, 8)
        for _ in range(4):
            probe(worker, 1)
        if sys.argv[1:] == ["--topics"]:
            return readonly_topics()
        if sys.argv[1:] == ["--check"]:
            return readonly()
        store = Store(ROOT)
        if store.remaining():
            run(store, worker)
        else:
            print("1584/1584 recorded")
    finally:
        worker.stdin.close()
        if worker.poll() is None:
            worker.terminate()
        worker.wait()


if __name__ == "__main__":
    try:
        main()
    except Halt as e:
        sys.exit("STOP: " + str(e))
