#!/usr/bin/env python
# coding: utf-8
"""ROS1 map localization checks and single-goal velocity gate (Melodic/Noetic)."""
from __future__ import division

from collections import deque
import json
import math
import os
import threading
import time

import actionlib
import rospy
import tf2_ros
from actionlib_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, Twist
from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Empty, Trigger, TriggerResponse

clock = getattr(time, 'monotonic', lambda: os.times()[4])
SCAN_TIMEOUT = .45       # ROS acquisition timestamp and map TF age
SCAN_RX_TIMEOUT = .25    # monotonic age since receipt of a matched scan
FEEDBACK_TIMEOUT = .25
COMMAND_TIMEOUT = .16
MIN_TRANS = .40
MAX_TRANS = 1.50


def finite(*values):
    return all(not math.isnan(v) and not math.isinf(v) for v in values)


def planar(p, q):
    if (not finite(p.x, p.y, p.z, q.x, q.y, q.z, q.w) or
            abs(q.x) + abs(q.y) > .001 or abs(q.w*q.w + q.z*q.z - 1) > .01):
        raise ValueError('invalid planar pose')
    return p.x, p.y, 2 * math.atan2(q.z, q.w)


def pose_xyh(pose):
    return planar(pose.position, pose.orientation)


class Grid(object):
    """World coordinates to OccupancyGrid cells, including a rotated origin."""
    def __init__(self, msg):
        info = msg.info
        self.w, self.h, self.res = info.width, info.height, info.resolution
        self.data = msg.data
        if (msg.header.frame_id != 'map' or not .005 <= self.res < 1 or
                not self.w or not self.h or len(self.data) != self.w*self.h):
            raise ValueError('invalid map')
        self.x, self.y, yaw = pose_xyh(info.origin)
        self.c, self.s = math.cos(yaw)/self.res, math.sin(yaw)/self.res
        # Precompute a small disk for endpoint checks. Avoid scanning the map per ray.
        r = int(math.ceil(.15 / self.res))
        self.offsets = [(i, j) for i in range(-r, r+1) for j in range(-r, r+1)
                        if i*i+j*j <= r*r]

    def cell(self, x, y):
        dx, dy = x-self.x, y-self.y
        return (int(math.floor(dx*self.c + dy*self.s)),
                int(math.floor(dy*self.c - dx*self.s)))

    def at(self, i, j):
        return self.data[j*self.w+i] if 0 <= i < self.w and 0 <= j < self.h else -1

    def free(self, x, y, radius=0):
        i, j = self.cell(x, y)
        r = int(math.ceil(radius/self.res))
        return all(self.at(i+dx, j+dy) == 0
                   for dx in range(-r, r+1) for dy in range(-r, r+1)
                   if dx*dx+dy*dy <= r*r)

    def match(self, scan, laser):
        # Use the laser transform at acquisition, not the current base position.
        x, y, heading = laser
        if (scan.header.frame_id != 'laser_link' or not scan.ranges or
                not finite(scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max)
                or not 0 < abs(scan.angle_increment) < math.pi):
            return 0.
        low, high = max(.12, scan.range_min), min(8., scan.range_max)
        total = hits = 0
        step = max(1, len(scan.ranges)//100)
        for n in range(0, len(scan.ranges), step):
            d = scan.ranges[n]
            if not low <= d < high:
                continue
            a = heading + scan.angle_min + n*scan.angle_increment
            i, j = self.cell(x + d*math.cos(a), y + d*math.sin(a))
            total += 1
            if any(self.at(i+di, j+dj) >= 65 for di, dj in self.offsets):
                hits += 1
        return hits / total if total >= 24 else 0.


def diagnostic(line):
    f = dict(v.strip().split('=', 1) for v in line.split(',') if '=' in v)
    for key, expected in (('fault', '0'), ('track', '5'), ('hold', '0'),
                          ('wd', '200/0'), ('imu', '2')):
        if f.get(key) != expected:
            raise ValueError('%s=%s' % (key, f.get(key)))
    v = list(map(float, f['V'].split('/')))
    rpm = [float(f['M%d' % i].split('/')[1]) for i in (1, 2, 3)]
    if len(v) != 3 or not finite(*(v + rpm)):
        raise ValueError('invalid wheel feedback')
    idle = not any(v) and f['ccr'] == '0/0/0' and max(map(abs, rpm)) < 4
    return int(f['up']), idle


class Monitor(object):
    """Freshness uses wall time, distinct MCU frames and stamped ROS observations."""
    def __init__(self, min_match, max_xy, max_yaw):
        self.min_match, self.max_xy, self.max_yaw = min_match, max_xy, max_yaw
        self.grid = self.up = self.idle_since = None
        self.odom = self.diag = self.match_time = None
        self.command = self.last_frame = None
        self.samples = deque(maxlen=100)
        self.fault = 'waiting for chassis'
        self.reset()

    def reset(self, stamp=None):
        self.seed = stamp
        self.pose_stamp = self.sigma = self.position = None
        self.match_time = self.match_stamp = None
        self.matched_scan = None
        self.estimates = self.matches = 0
        self.score = 0.

    def feedback(self, line, now):
        if 'bridge=sync' in line.split(','):
            self.reset()
            self.idle_since = None
            self.fault = 'chassis reconnecting'
            return
        try:
            up, idle = diagnostic(line)
        except (KeyError, ValueError, IndexError) as exc:
            self.fault = str(exc)
            self.idle_since = None
            return
        if up == self.up:
            return
        if self.up is not None and (up < self.up or up-self.up > 250):
            self.reset()
            self.idle_since = None
        self.up, self.diag, self.fault = up, now, ''
        self.last_frame = line
        if not idle:
            self.idle_since = None
        elif self.idle_since is None:
            self.idle_since = now

    def estimate(self, msg):
        stamp = msg.header.stamp.to_sec()
        if self.seed is None or stamp <= self.seed or (self.pose_stamp and stamp <= self.pose_stamp):
            return
        self.pose_stamp = stamp
        self.sigma = None
        var = [msg.pose.covariance[k] for k in (0, 7, 35)]
        if msg.header.frame_id != 'map' or not finite(*var) or min(var) < 0:
            return
        pose_xyh(msg.pose.pose)
        self.sigma = tuple(math.sqrt(v) for v in var)
        self.estimates += 1

    def observe(self, scan, laser, base, received):
        stamp = scan.header.stamp.to_sec()
        if self.match_stamp is not None and stamp <= self.match_stamp:
            return
        if self.match_stamp is not None and (stamp-self.match_stamp >= SCAN_TIMEOUT or
                                             received-self.match_time >= SCAN_RX_TIMEOUT):
            self.matches = 0
        self.position, self.match_time, self.match_stamp = base, received, stamp
        self.score = self.grid.match(scan, laser)
        self.matched_scan = scan, laser
        good = (self.seed is not None and stamp > self.seed and self.estimates >= 2 and
                self.score >= self.min_match and self.grid.free(*base[:2]))
        self.matches = self.matches + 1 if good else 0

    def goal_clearance(self, x, y):
        # Only used when accepting a goal. Match the costmap's marking range.
        scan, (lx, ly, yaw) = self.matched_scan
        nearest = float('inf')
        for i, distance in enumerate(scan.ranges):
            if max(.12, scan.range_min) <= distance < min(scan.range_max, 3.):
                angle = yaw + scan.angle_min + i*scan.angle_increment
                nearest = min(nearest, math.hypot(lx + distance*math.cos(angle) - x,
                                                   ly + distance*math.sin(angle) - y))
        return nearest

    def reason(self, now, ros_now, starting=False):
        if not self.grid:
            return 'waiting for map'
        if self.fault:
            return self.fault
        for label, t, limit in [('chassis', self.diag, FEEDBACK_TIMEOUT),
                                ('odom', self.odom, FEEDBACK_TIMEOUT),
                                ('scan/TF', self.match_time, SCAN_RX_TIMEOUT)]:
            if t is None or not 0 <= now-t < limit:
                return 'stale ' + label
        if not -.05 <= ros_now-self.match_stamp < SCAN_TIMEOUT:
            return 'invalid scan time'
        if self.seed is None:
            return 'set 2D Pose Estimate'
        if self.sigma is None or self.estimates < 2:
            return 'waiting for AMCL updates'
        if max(self.sigma[:2]) > self.max_xy or self.sigma[2] > self.max_yaw:
            return 'AMCL uncertainty'
        if self.matches < 3:
            return 'check laser/map alignment'
        if starting and (self.idle_since is None or now-self.idle_since < .35):
            return 'waiting for standstill'
        return ''

    def drive_status(self, now):
        if self.command is None or now-self.command[0] >= COMMAND_TIMEOUT:
            return 'cmd=waiting'
        cmd = 'cmd=%.3f/%.3f/%.3f' % self.command[1]
        if self.fault or self.diag is None or now-self.diag >= FEEDBACK_TIMEOUT:
            return cmd + ' feedback=stale'
        fields = dict(item.strip().split('=', 1) for item in self.last_frame.split(',') if '=' in item)
        rpm = '/'.join(fields[key].split('/')[1] for key in ('M1', 'M2', 'M3'))
        return '%s V=%s rpm=%s ccr=%s' % (cmd, fields['V'], rpm, fields.get('ccr', '-'))


def write_samples(path, samples):
    # Called outside the navigation lock. Keep disk I/O off the control loop.
    folder = os.path.dirname(path)
    if not os.path.isdir(folder):
        os.makedirs(folder)
    with open(path, 'a') as stream:
        for stamp, cmd, line in samples:
            stream.write(json.dumps(dict(t=stamp, command=cmd, diag=line),
                                    separators=(',', ':')) + '\n')


class Navigation(object):
    def __init__(self):
        self.lock = threading.RLock()
        self.monitor = Monitor(rospy.get_param('~min_match'), rospy.get_param('~max_xy_std'),
                               rospy.get_param('~max_yaw_std'))
        self.radius = float(rospy.get_param('~radius'))
        self.tolerance = float(rospy.get_param('~amcl_tolerance'))
        if not 0 < self.radius < 10 or not 0 < self.monitor.min_match <= 1:
            raise ValueError('check robot radius and scan match threshold')
        self.buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buffer)
        self.scan = self.last_motion = self.sent = None
        self.tf_stamp = None
        self.last_zero = self.last_status = 0.
        self.result = 'idle'
        self.updates = 0
        self.status = rospy.Publisher('~status', String, queue_size=1)
        self.client = self.out = None
        self.connected = False
        if rospy.get_param('~navigate'):
            self.out = rospy.Publisher('~cmd_vel', Twist, queue_size=1, tcp_nodelay=True)
            self.client = actionlib.SimpleActionClient('/move_base', MoveBaseAction)
            rospy.Service('~cancel', Trigger, self.cancel)
            rospy.Subscriber('/move_base_simple/goal', PoseStamped, self.goal, queue_size=1)
            rospy.Subscriber('~planner_cmd', Twist, self.velocity, queue_size=1, tcp_nodelay=True)
            rospy.Subscriber('/cmd_vel', Twist, self.manual, queue_size=1)
        rospy.Subscriber('/map', OccupancyGrid, self.map_received, queue_size=1)
        rospy.Subscriber('/scan', LaserScan, self.laser, queue_size=1)
        rospy.Subscriber('/odom', Odometry, self.odometry, queue_size=1)
        rospy.Subscriber('/chassis/diag', String, self.feedback, queue_size=1)
        rospy.Subscriber('/initialpose', PoseWithCovarianceStamped, self.seed, queue_size=1)
        rospy.Subscriber('/amcl_pose', PoseWithCovarianceStamped, self.estimate, queue_size=1)
        rospy.on_shutdown(self.shutdown)

    def stop(self, reason):
        active = self.sent is not None
        self.monitor.command = None
        self.sent = self.last_motion = None
        if self.out is not None:
            self.out.publish(Twist())
            self.last_zero = clock()
        if active:
            self.result = reason
            rospy.loginfo('Navigation: %s', reason)
            self.client.cancel_goal()

    def shutdown(self):
        with self.lock:
            self.stop('shutdown')

    def cancel(self, _request):
        with self.lock:
            self.stop('cancelled')
            return TriggerResponse(True, 'Goal cancelled. Zero velocity requested.')

    def manual(self, _msg):
        # Keep the existing /cmd_vel zero-stop usable. Never mix teleop into DWA.
        with self.lock:
            self.stop('external cmd_vel')

    def map_received(self, msg):
        with self.lock:
            self.stop('map changed')
            self.monitor.reset()
            self.monitor.grid = None
            self.monitor.grid = Grid(msg)

    def seed(self, msg):
        with self.lock:
            self.stop('relocalizing')
            m = self.monitor
            m.reset()
            try:
                x, y, _ = pose_xyh(msg.pose.pose)
                if (msg.header.frame_id != 'map' or not m.grid or not m.grid.free(x, y)
                        or not -.1 <= rospy.get_time()-msg.header.stamp.to_sec() < 2.):
                    raise ValueError('initial pose must be current and on free map space')
            except ValueError as exc:
                rospy.logwarn(str(exc))
                return
            m.reset(rospy.get_time())
            self.updates = 6

    def estimate(self, msg):
        with self.lock:
            try:
                self.monitor.estimate(msg)
            except ValueError:
                self.stop('invalid AMCL pose')

    def laser(self, msg):
        received = clock()
        with self.lock:
            self.scan = msg, received

    def odometry(self, msg):
        with self.lock:
            if (msg.header.frame_id == 'odom' and msg.child_frame_id == 'base_link' and
                    -.05 <= rospy.get_time()-msg.header.stamp.to_sec() < FEEDBACK_TIMEOUT):
                self.monitor.odom = clock()
            else:
                self.monitor.odom = None

    def feedback(self, msg):
        with self.lock:
            now = clock()
            self.monitor.feedback(msg.data, now)
            if self.sent is not None:
                cmd = self.monitor.command
                current = cmd[1] if cmd and now-cmd[0] < COMMAND_TIMEOUT else None
                self.monitor.samples.append((time.time(), current, msg.data))
            if self.sent is not None and (self.monitor.fault or self.monitor.seed is None):
                self.stop(self.monitor.fault or 'MCU restart or feedback gap')

    def check_scan(self, ros_now):
        m = self.monitor
        if not m.grid:
            return
        try:
            # AMCL republishes map->odom even at rest, with a future expiry stamp.
            # Its result can arrive after the scan has already been consumed.
            tr = self.buffer.lookup_transform('map', 'odom', rospy.Time())
            self.tf_stamp = tr.header.stamp.to_sec()-self.tolerance
            if self.scan is None or not -.05 <= ros_now-self.tf_stamp < SCAN_TIMEOUT:
                return
            scan, received = self.scan
            stamp = scan.header.stamp
            if not -.05 <= ros_now-stamp.to_sec() < SCAN_TIMEOUT:
                return
            def at_scan(frame):
                tf = self.buffer.lookup_transform('map', frame, stamp).transform
                return planar(tf.translation, tf.rotation)
            # N10 stamps the start of the sweep, about 125 ms before delivery.
            # Keep that stamp for TF, but never let TF retries renew receipt time.
            m.observe(scan, at_scan('laser_link'), at_scan('base_link'), received)
            self.scan = None
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException, ValueError):
            # Odom may arrive just after the scan. Retry without blocking callbacks.
            return

    def reason(self, starting=False):
        ros_now = rospy.get_time()
        reason = self.monitor.reason(clock(), ros_now, starting)
        if not reason and (self.tf_stamp is None or
                           not -.05 <= ros_now-self.tf_stamp < SCAN_TIMEOUT):
            return 'stale map TF'
        if not reason and self.client is not None:
            if not self.connected:
                return 'waiting for move_base'
            if self.out.get_num_connections() < 1:
                return 'waiting for chassis subscriber'
        return reason

    def goal(self, msg):
        with self.lock:
            try:
                if self.sent is not None:
                    raise ValueError('cancel the current goal first')
                reason = self.reason(starting=True)
                if reason:
                    raise ValueError(reason)
                x, y, _ = pose_xyh(msg.pose)
                if (msg.header.frame_id != 'map' or abs(msg.pose.position.z) > .01 or
                        not -.1 <= rospy.get_time()-msg.header.stamp.to_sec() < 2.):
                    raise ValueError('expected a current 2D goal in map')
                if not self.monitor.grid.free(x, y, self.radius):
                    raise ValueError('goal too close to obstacle, unknown space or boundary')
                clearance = self.monitor.goal_clearance(x, y)
                if clearance < self.radius:
                    raise ValueError('laser obstacle %.3fm from goal (radius %.2fm)' %
                                     (clearance, self.radius))
            except ValueError as exc:
                rospy.logwarn('Rejected goal: %s', exc)
                if self.sent is None:
                    self.result = 'rejected: %s' % exc
                return
            goal = MoveBaseGoal()
            goal.target_pose = msg
            self.client.send_goal(goal)
            self.sent, self.result = clock(), 'planning'

    def velocity(self, msg):
        with self.lock:
            if self.sent is None:
                return
            if getattr(msg, '_connection_header', {}).get('callerid') != '/move_base':
                self.stop('unexpected velocity publisher')
                return
            now = clock()
            v = msg.linear.x, msg.linear.y, msg.angular.z
            reason = self.reason()
            if not finite(*v):
                reason = 'invalid velocity'
            speed = math.hypot(v[0], v[1])
            if speed > MAX_TRANS:
                reason = 'translation over limit'
            if self.last_motion is not None and now-self.last_motion >= COMMAND_TIMEOUT:
                reason = 'controller timeout'
            if reason:
                self.stop(reason)
            elif self.client.get_state() == GoalStatus.ACTIVE:
                # DWA can accept a slow arc on angular speed alone. Never
                # accelerate a trajectory after the planner's collision check.
                if 0. < speed < MIN_TRANS:
                    msg = Twist()
                    v = (0., 0., 0.)
                    self.result = 'below translational minimum'
                else:
                    self.result = 'active'
                # Never replay a cached nonzero Twist, even for a single control tick.
                self.out.publish(msg)
                self.monitor.command = now, v
                self.last_motion = now if any(v) else None

    def tick(self):
        with self.lock:
            now, ros_now = clock(), rospy.get_time()
            self.check_scan(ros_now)
            reason = self.reason(starting=self.sent is None)
            if self.sent is not None:
                state = self.client.get_state()
                if reason:
                    self.stop(reason)
                elif state not in (GoalStatus.PENDING, GoalStatus.ACTIVE):
                    self.stop('arrived' if state == GoalStatus.SUCCEEDED else 'ended (%d)' % state)
                elif state == GoalStatus.PENDING and now-self.sent > 3:
                    self.stop('goal not acknowledged')
                elif self.last_motion is not None and now-self.last_motion >= COMMAND_TIMEOUT:
                    self.stop('controller timeout')
            elif self.out is not None and now-self.last_zero >= .10:
                self.stop('idle')
            if now-self.last_status >= .5:
                m = self.monitor
                pose = '%.2f,%.2f,%.2f' % m.position if m.position else '-'
                sigma = '%.3f,%.3f,%.3f' % m.sigma if m.sigma else '-'
                state = reason or ('NAVIGATING' if self.sent is not None else 'READY')
                drive = ' | ' + m.drive_status(now) if self.sent is not None else ''
                result = ('last=' if self.sent is None else '') + self.result
                self.status.publish('%s | %s | %s | x,y,yaw=%s std=%s match=%.0f%%%s' %
                                    ('nav' if self.client else 'amcl', state, result,
                                     pose, sigma, 100*m.score, drive))
                self.last_status = now

    def initialize(self):
        # Service calls must never delay the wall-clock watchdog.
        if self.client:
            self.connected = self.client.wait_for_server()
        request = rospy.ServiceProxy('/request_nomotion_update', Empty)
        folder = os.environ.get('OMNI_LOG_DIR') or os.path.expanduser('~/omni/logs')
        path = os.path.join(folder, 'nav_drive_%d_%d.jsonl' % (int(time.time()*1000), os.getpid()))
        while not rospy.is_shutdown():
            time.sleep(.45)
            with self.lock:
                m = self.monitor
                samples = list(m.samples)
                m.samples.clear()
            if samples and path:
                try:
                    write_samples(path, samples)
                except (IOError, OSError) as exc:
                    rospy.logwarn('Navigation drive log disabled: %s', exc)
                    path = None
            with self.lock:
                if not self.updates or m.seed is None or m.estimates >= 4:
                    continue
                self.updates -= 1
            try:
                request()
            except rospy.ServiceException as exc:
                rospy.logwarn('AMCL update: %s', exc)

    def run(self):
        thread = threading.Thread(target=self.initialize)
        thread.daemon = True
        thread.start()
        while not rospy.is_shutdown():
            self.tick()
            time.sleep(.02)


if __name__ == '__main__':
    rospy.init_node('navigation')
    Navigation().run()
