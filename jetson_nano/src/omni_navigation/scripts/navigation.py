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
# 导航速度与超时保护。这里检查规划器给出的指令，键盘遥控另见 keys.py。
SCAN_TIMEOUT = .45       # 扫描采集时间和地图坐标变换的最大允许延迟（秒，ROS 时钟）
SCAN_RX_TIMEOUT = .25    # 距上次收到匹配扫描的最长时间（秒，单调时钟）
FEEDBACK_TIMEOUT = .25   # 底盘诊断和里程计各自的反馈超时（秒）
COMMAND_TIMEOUT = .16    # 运动时未收到下一条规划指令的停车超时（秒）
MIN_TRANS = .40          # 最小平移合速度（m/s），与 nav.yaml 的 min_vel_trans 同步，低于此值的非零平移指令清零
MAX_TRANS = 1.50         # 平移合速度保护上限（m/s），超出则取消目标。规划上限另受 NAV_SPEED 限制
START_SPEED = .48        # 保留能带载起步的首档，斜向也按合速度限制
RAMP_ACCEL = .55         # 起步后允许的指令增速（m/s²），降速和停车不等待斜坡
ALIGNMENT_WAIT = .65     # 单帧轻微失配后，允许停车等待重新匹配的秒数
HOLD_REASON = 'paused for laser/map alignment'
APPROACH_DECEL = 1.0     # 到点减速曲线的试用值（m/s²），并非实测制动能力
APPROACH_MARGIN = .20    # 在目标前留一段低速行驶距离（米），不改变 DWA 到点容差
APPROACH_DELAY = .35     # 预留扫描、定位与下一次规划周期的时间（秒）


def approach_limit(distance, scan_age):
    # d = margin + v * delay + (v² - v_min²) / (2a)
    # 扫描时间取第一束。定位延迟变大时至少多留一个 12.5 Hz 规划周期。
    delay = max(APPROACH_DELAY, scan_age + .08)
    offset = APPROACH_DECEL * delay
    remaining = max(0., distance - APPROACH_MARGIN)
    limit = math.sqrt(offset**2 + MIN_TRANS**2 + 2*APPROACH_DECEL*remaining) - offset
    return max(MIN_TRANS, min(MAX_TRANS, limit))


def bounded_velocity(v, previous, now, max_trans, max_yaw, score, min_match, approach):
    """Scale a fresh planner command without boosting speed or changing curvature."""
    speed = math.hypot(*v[:2])
    if 0. < speed < MIN_TRANS:
        return (0., 0., 0.), 'below translational minimum'
    limit, label = max_trans, 'speed limit'
    if speed:
        ramp = START_SPEED
        if previous is not None:
            stamp, last = previous
            elapsed = now - stamp
            if 0. < math.hypot(*last[:2]) and 0. <= elapsed < COMMAND_TIMEOUT:
                ramp = math.hypot(*last[:2]) + RAMP_ACCEL * elapsed
        # 匹配率在 40%～50% 时只用起步档，50%～60% 之间逐渐放开。
        fraction = min(1., max(0., (score - min_match - .10) / .10))
        quality = START_SPEED + fraction * (max_trans - START_SPEED)
        limit, label = min((limit, label), (ramp, 'ramp'), (quality, 'match limit'),
                           (approach, 'approach'))
    scale = min(1., limit / speed) if speed else 1.
    if abs(v[2]) * scale > max_yaw:
        scale, label = max_yaw / abs(v[2]), 'yaw limit'
    if speed and speed * scale < MIN_TRANS - 1e-9:
        return (0., 0., 0.), 'arc below translational minimum'
    return tuple(a * scale for a in v), label if scale < 1. else 'active'


def finite(*values):
    return all(not math.isnan(v) and not math.isinf(v) for v in values)


def planar(p, q):
    if (not finite(p.x, p.y, p.z, q.x, q.y, q.z, q.w) or
            abs(q.x) + abs(q.y) > .001 or abs(q.w*q.w + q.z*q.z - 1) > .01):
        raise ValueError('invalid planar pose')
    return p.x, p.y, 2 * math.atan2(q.z, q.w)


def pose_xyh(pose):
    return planar(pose.position, pose.orientation)


def sweep_motion(laser, start, end, span):
    """Rotate the odom displacement into the map at the first ray, excluding AMCL jumps."""
    dx, dy = end[0]-start[0], end[1]-start[1]
    angle = laser[2]-start[2]
    c, s = math.cos(angle), math.sin(angle)
    dh = math.atan2(math.sin(end[2]-start[2]), math.cos(end[2]-start[2]))
    if math.hypot(dx, dy) > 2.*span or abs(dh) > 2.*span:
        return None
    return c*dx-s*dy, s*dx+c*dy, dh, span


def endpoint(scan, laser, motion, index, distance):
    x, y, heading = laser
    if motion is not None:
        # N10 按 360° - 实测角度写入数组，末下标最先采集。末段缺少
        # 里程计时停在最后可用的 TF，不外推。其他扫描格式不走这条路径。
        dx, dy, dh, span = motion
        f = min(1., (len(scan.ranges)-1-index)*scan.time_increment/span)
        x, y, heading = x+f*dx, y+f*dy, heading+f*dh
    a = heading + scan.angle_min + index*scan.angle_increment
    return x + distance*math.cos(a), y + distance*math.sin(a)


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
        # 在激光端点周围 0.15 米内搜索障碍物，半径向上取整到整格。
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

    def match(self, scan, laser, motion=None):
        # Use the laser transform at acquisition, not the current base position.
        if (scan.header.frame_id != 'laser_link' or not scan.ranges or
                not finite(scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max)
                or not 0 < abs(scan.angle_increment) < math.pi):
            return 0.
        # 匹配距离限于 0.12 至 8 米，且不能超出雷达本身的量程。
        low, high = max(.12, scan.range_min), min(8., scan.range_max)
        total = hits = 0
        # 每帧约取 100 束，栅格占用值至少 65 算命中。有效束数不足 24 时匹配率记零。
        step = max(1, len(scan.ranges)//100)
        for n in range(0, len(scan.ranges), step):
            d = scan.ranges[n]
            if not low <= d < high:
                continue
            i, j = self.cell(*endpoint(scan, laser, motion, n, d))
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
    # 指令和 PWM 都为零、三轮转速绝对值均低于 4 RPM 才判定静止。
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
        self.goal_xy = None
        self.hold_since = self.planner = None
        self.pose_stamp = self.sigma = self.position = None
        self.match_time = self.match_stamp = None
        self.matched_scan = None
        self.motion = None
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

    def observe(self, scan, laser, base, received, motion=None):
        stamp = scan.header.stamp.to_sec()
        if self.match_stamp is not None and stamp <= self.match_stamp:
            return
        gap = self.match_stamp is not None and (stamp-self.match_stamp >= SCAN_TIMEOUT or
                                                received-self.match_time >= SCAN_RX_TIMEOUT)
        if gap:
            self.matches = 0
        self.position, self.match_time, self.match_stamp = base, received, stamp
        self.motion = motion
        self.score = self.grid.match(scan, laser, motion)
        self.matched_scan = scan, laser
        # 初始化后至少收到两次有效定位估计，才开始累计连续匹配帧数。
        valid = (self.seed is not None and stamp > self.seed and self.estimates >= 2 and
                 self.grid.free(*base[:2]))
        good = valid and self.score >= self.min_match
        # 只给已通过检查的在途目标一次轻微波动的机会。第二帧不合格、
        # 栅格无效或断流都撤销等待资格，不能用新扫描不断延长等待。
        if not good or gap:
            if (self.goal_xy is not None and self.matches >= 3 and valid and
                    self.min_match * .75 <= self.score < self.min_match):
                self.hold_since = received
            else:
                self.hold_since = None
        self.matches = self.matches + 1 if good else 0

    def goal_clearance(self, x, y):
        # 接收目标时检查 0.12 至 3 米内的雷达点，最远距离与代价地图的 obstacle_range 一致。
        scan, laser = self.matched_scan
        nearest = float('inf')
        for i, distance in enumerate(scan.ranges):
            if max(.12, scan.range_min) <= distance < min(scan.range_max, 3.):
                px, py = endpoint(scan, laser, self.motion, i, distance)
                nearest = min(nearest, math.hypot(px-x, py-y))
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
        if self.hold_since is not None:
            if starting or not 0 <= now-self.hold_since < ALIGNMENT_WAIT:
                return 'check laser/map alignment'
            if self.matches < 3:
                return HOLD_REASON
            self.hold_since = None
        # 连续 3 帧匹配合格才可导航，新目标还要求已静止至少 0.35 秒。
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
        for sample in samples:
            stream.write(json.dumps(sample, separators=(',', ':')) + '\n')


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
            self.max_trans = float(rospy.get_param('~max_trans'))
            self.max_yaw = float(rospy.get_param('~max_yaw_rate'))
            if not START_SPEED <= self.max_trans <= MAX_TRANS or not .30 <= self.max_yaw < float('inf'):
                raise ValueError('invalid navigation velocity limits')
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
        self.monitor.goal_xy = None
        self.monitor.hold_since = self.monitor.planner = None
        self.sent = self.last_motion = None
        if self.out is not None:
            self.out.publish(Twist())
            self.last_zero = clock()
        if active:
            self.result = reason
            self.client.cancel_goal()
            m = self.monitor
            rospy.loginfo('Navigation: %s match=%.1f%% streak=%d pose=%s scan=%s',
                          reason, 100*m.score, m.matches, m.position, m.match_stamp)

    def pause_alignment(self, now):
        # 暂停期间既不转发运动，也不缓存旧速度。恢复后等下一条规划指令。
        if self.result != HOLD_REASON or now-self.last_zero >= .08:
            self.out.publish(Twist())
            self.last_zero = now
            self.monitor.command = now, (0., 0., 0.)
        self.last_motion = None
        if self.result != HOLD_REASON:
            self.result = HOLD_REASON
            rospy.loginfo('Navigation: %s match=%.1f%%', HOLD_REASON, 100*self.monitor.score)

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
                m = self.monitor
                plan = m.planner
                m.samples.append(dict(t=time.time(), command=current, diag=msg.data,
                                      planner=plan[1] if plan and now-plan[0] < COMMAND_TIMEOUT else None,
                                      scan_stamp=m.match_stamp, match=m.score, streak=m.matches,
                                      pose=m.position, goal=m.goal_xy, state=self.result,
                                      sweep_motion=m.motion))
            if self.sent is not None and (self.monitor.fault or self.monitor.seed is None):
                self.stop(self.monitor.fault or 'MCU restart or feedback gap')

    def scan_motion(self, scan, laser):
        # 仅处理本车 N10 的完整 0～2π 扫描。缺少时间或 TF 时沿用首束位姿。
        duration = getattr(scan, 'scan_time', 0.)
        count = len(scan.ranges)-1
        if not (.05 <= duration <= .20 and count > 0 and
                abs(scan.angle_min) < 1e-4 and abs(scan.angle_increment*count-2*math.pi) < 1e-3
                and abs(scan.time_increment*count-duration) < .001):
            return None
        try:
            stamp = scan.header.stamp
            latest = self.buffer.lookup_transform('odom', 'laser_link', rospy.Time())
            span = latest.header.stamp.to_sec()-stamp.to_sec()
            if span < duration*.75:
                return None
            if span > duration:
                span = duration
                latest = self.buffer.lookup_transform('odom', 'laser_link', stamp+rospy.Duration(span))
            begin = self.buffer.lookup_transform('odom', 'laser_link', stamp).transform
            end = latest.transform
            return sweep_motion(laser, planar(begin.translation, begin.rotation),
                                planar(end.translation, end.rotation), span)
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException, ValueError):
            return None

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
            laser = at_scan('laser_link')
            m.observe(scan, laser, at_scan('base_link'), received, self.scan_motion(scan, laser))
            self.scan = None
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException,
                tf2_ros.ExtrapolationException, ValueError):
            # Odom may arrive just after the scan. Retry without blocking callbacks.
            return

    def reason(self, starting=False):
        ros_now = rospy.get_time()
        reason = self.monitor.reason(clock(), ros_now, starting)
        if reason in ('', HOLD_REASON) and (self.tf_stamp is None or
                                             not -.05 <= ros_now-self.tf_stamp < SCAN_TIMEOUT):
            return 'stale map TF'
        if reason in ('', HOLD_REASON) and self.client is not None:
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
            self.monitor.goal_xy = x, y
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
            if reason == HOLD_REASON:
                self.monitor.planner = now, v
                self.pause_alignment(now)
            elif reason:
                self.stop(reason)
            elif self.client.get_state() == GoalStatus.ACTIVE:
                m = self.monitor
                m.planner = now, v
                approach = MAX_TRANS
                if speed and m.goal_xy is not None:
                    gx, gy = m.goal_xy
                    x, y, _ = m.position
                    distance = math.hypot(gx-x, gy-y)
                    approach = approach_limit(distance, rospy.get_time()-m.match_stamp)
                v, self.result = bounded_velocity(v, m.command, now, self.max_trans,
                                                  self.max_yaw, m.score, m.min_match, approach)
                if self.result == 'approach':
                    self.result = 'approach %.2fm limit=%.2fm/s' % (distance, approach)
                msg = Twist()
                msg.linear.x, msg.linear.y, msg.angular.z = v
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
                if reason and reason != HOLD_REASON:
                    self.stop(reason)
                elif state not in (GoalStatus.PENDING, GoalStatus.ACTIVE):
                    self.stop('arrived' if state == GoalStatus.SUCCEEDED else 'ended (%d)' % state)
                # 发送目标后最多等待 3 秒确认。
                elif state == GoalStatus.PENDING and now-self.sent > 3:
                    self.stop('goal not acknowledged')
                elif self.last_motion is not None and now-self.last_motion >= COMMAND_TIMEOUT:
                    self.stop('controller timeout')
                elif reason == HOLD_REASON:
                    self.pause_alignment(now)
            # 空闲时每 0.10 秒发一次零速，每 0.5 秒更新一次状态。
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
