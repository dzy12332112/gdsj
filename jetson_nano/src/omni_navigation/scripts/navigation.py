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
# 导航速度整形。这里处理规划器给出的指令，键盘遥控另见 keys.py。
SCAN_TIMEOUT = .45       # 扫描采集时间和地图坐标变换的最大允许延迟（秒，ROS 时钟）
SCAN_RX_TIMEOUT = .25    # 距上次收到匹配扫描的最长时间（秒，单调时钟）
FEEDBACK_TIMEOUT = .25   # 底盘诊断和里程计各自的反馈超时（秒）
COMMAND_WINDOW = .16    # 规划指令时间窗口（秒）
MIN_TRANS = .40          # 最小平移合速度（m/s），与 nav.yaml 的 min_vel_trans 同步，低于此值的非零平移指令清零
MAX_TRANS = 1.50         # 平移合速度整形上限（m/s），超出时按比例缩放。规划上限另受 NAV_SPEED 限制
START_SPEED = .48        # 保留能带载起步的首档，斜向也按合速度限制
RAMP_ACCEL = .55         # 起步后允许的指令增速（m/s²），降速不等待斜坡
MATCH_WINDOW = 5         # 仅在途允许最近五帧中有两帧略低于匹配阈值
START_WINDOW = 8         # 弱匹配起步只使用连续、停稳后的扫描
START_DISTANCE = .60     # 离开起点后须恢复正常匹配（米）
HOLD_REASON = 'paused for laser/map alignment'
EXPLORE_REASON = 'low-speed exploration while aligning'
EXPLORE_SPEED = .48
EXPLORE_YAW = .30
APPROACH_DECEL = 1.0     # 到点减速曲线的试用值（m/s²），并非实测制动能力
APPROACH_MARGIN = .20    # 在目标前留一段低速行驶距离（米），不改变 DWA 到点容差
APPROACH_DELAY = .35     # 预留扫描、定位与下一次规划周期的时间（秒）

# 运行中的安全恢复参数。脱困只在“有近期运动指令、激光近距离命中、
# 位姿在连续扫描间没有前进”三个条件同时满足时触发，靠近墙体巡航不会误触发。
CONTACT_RANGE = .23      # 认为发生接触或卡住的激光距离（米）
STALL_TIME = .45         # 连续卡住时间（秒）
STALL_DISTANCE = .025    # 这段时间允许的最大地图位移（米）
ESCAPE_SPEED = .22       # 脱困平移速度（米/秒）
ESCAPE_TIME = .80        # 单次脱困脉冲最长时间（秒）
ESCAPE_BRAKE = .20       # 先刹停再选择脱困方向（秒）
ESCAPE_SETTLE = .30      # 脱困后等待新扫描和底盘停稳（秒）
ESCAPE_LOOKAHEAD = .35   # 方向检查的前视距离（米）
RELOCALIZE_DELAY = 1.0   # 定位丢失后自动全局重定位前的等待（秒）
RELOCALIZE_TIMEOUT = 12.0
RELOCALIZE_MATCHES = 3   # 重定位后要求连续合格扫描数
RELOCALIZE_RETRIES = 2


def set_cpu_affinity():
    """Keep the safety gate on its reserved CPU when the launcher requests it."""
    setter = getattr(os, 'sched_setaffinity', None)
    getter = getattr(os, 'sched_getaffinity', None)
    value = os.environ.get('OMNI_NAV_CPUS', '').strip()
    if setter is None or getter is None or not value:
        return False
    try:
        wanted = {int(item.strip()) for item in value.split(',') if item.strip()}
        selected = wanted & getter(0)
        if not selected:
            return False
        setter(0, selected)
        return True
    except (TypeError, ValueError, OSError):
        return False


def viewer_alive():
    # nav.sh detaches ROS from SSH. Independently inhibit motion if the
    # frontend dies before its EXIT trap can call /navigation/cancel.
    path = os.environ.get('OMNI_NAV_VIEWER')
    if not path:
        return True  # headless run.sh nav
    try:
        with open(path) as f:
            owners = f.read().splitlines()
        if len(owners) != 2:
            return False
        for line in owners:
            pid, started = line.split()
            with open('/proc/%d/stat' % int(pid)) as f:
                fields = f.read().rsplit(')', 1)[1].split()
            if fields[0] in ('Z', 'X') or fields[19] != started:
                return False
        return True
    except (IOError, OSError, ValueError, IndexError):
        return False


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
            if 0. < math.hypot(*last[:2]) and 0. <= elapsed < COMMAND_WINDOW:
                ramp = math.hypot(*last[:2]) + RAMP_ACCEL * elapsed
        # 匹配率不超过 50% 时只用起步档，50%～60% 之间逐渐放开。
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
        # ROS Melodic deserializes OccupancyGrid.data as a NumPy array. Unit
        # tests use mutable lists, whose contents may be changed after Grid
        # construction, so only immutable/ROS array data uses the cache.
        self.fast_match = not isinstance(self.data, list)
        if (msg.header.frame_id != 'map' or not .005 <= self.res < 1 or
                not self.w or not self.h or len(self.data) != self.w*self.h):
            raise ValueError('invalid map')
        self.x, self.y, yaw = pose_xyh(info.origin)
        self.c, self.s = math.cos(yaw)/self.res, math.sin(yaw)/self.res
        # 在激光端点周围 0.15 米内搜索障碍物，半径向上取整到整格。
        r = int(math.ceil(.15 / self.res))
        self.offsets = [(i, j) for i in range(-r, r+1) for j in range(-r, r+1)
                        if i*i+j*j <= r*r]
        # The map is static during a navigation session. Expand occupied cells
        # once so every scan beam uses one integer set lookup instead of
        # repeating hundreds of Python list accesses.
        self.match_radius = r
        self.match_stride = self.w + 2*r + 1
        self.match_cells = set()
        for j in range(self.h):
            row = j*self.w
            for i in range(self.w):
                if self.data[row+i] >= 65:
                    for di, dj in self.offsets:
                        self.match_cells.add((j+dj+r)*self.match_stride + i+di+r)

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
            if (self.fast_match and
                    -self.match_radius <= i < self.w+self.match_radius and
                    -self.match_radius <= j < self.h+self.match_radius and
                    (j+self.match_radius)*self.match_stride + i+self.match_radius
                    in self.match_cells):
                hits += 1
            elif (not isinstance(self.data, tuple) and
                  any(self.at(i+di, j+dj) >= 65 for di, dj in self.offsets)):
                hits += 1
        return hits / total if total >= 24 else 0.


def diagnostic(line):
    f = dict(v.strip().split('=', 1) for v in line.split(',') if '=' in v)
    v = list(map(float, f['V'].split('/')))
    rpm = [float(f['M%d' % i].split('/')[1]) for i in (1, 2, 3)]
    if len(v) != 3 or not finite(*(v + rpm)):
        raise ValueError('invalid wheel feedback')
    idle = not any(v) and f.get('ccr', '') == '0/0/0' and max(map(abs, rpm)) < 4
    return int(f['up']), idle


def escape_obstruction(m, radius, direction):
    """Check a short swept disc in map coordinates before issuing recovery motion."""
    ux, uy = direction
    width = radius + .04
    sectors = set()
    for dx, dy in m.points:
        along = dx*ux + dy*uy
        across = dx*uy - dy*ux
        if along <= 0:
            continue
        if math.hypot(max(0., along-ESCAPE_LOOKAHEAD), across) <= width:
            return 'laser obstacle'
        sectors.add(int(math.floor(math.atan2(across, along)/math.radians(10))))
    # A missing sector is treated as unsafe. This avoids driving blindly when
    # the lidar is disconnected or a scan is too sparse.
    if not all(i in sectors for i in range(-6, 6)):
        return 'scan coverage'
    if m.position is None or m.grid is None:
        return 'missing pose/map'
    x, y, _ = m.position
    grid = m.grid
    i, j = grid.cell(x, y)
    pad = width + grid.res*math.sqrt(.5)
    cells = int(math.ceil((ESCAPE_LOOKAHEAD+pad)/grid.res))
    for a in range(i-cells, i+cells+1):
        for b in range(j-cells, j+cells+1):
            value = grid.at(a, b)
            if value == 0:
                continue
            # Convert the cell centre back to map coordinates. The Grid stores
            # c/s in cell units, so multiply by resolution once after rotation.
            cx = grid.x + ((a+.5)*grid.c-(b+.5)*grid.s)*grid.res**2
            cy = grid.y + ((a+.5)*grid.s+(b+.5)*grid.c)*grid.res**2
            dx, dy = cx-x, cy-y
            along = dx*ux + dy*uy
            if along >= -grid.res and math.hypot(max(0., along-ESCAPE_LOOKAHEAD),
                                                 dx*uy-dy*ux) <= pad:
                return 'unknown map' if value < 0 else 'map obstacle'
    return ''


def escape_route(m, radius, near):
    """Pick the shortest direction away from the nearest contact that is clear."""
    distance, dx, dy = min(near)
    if distance < .01:
        return None, 'ambiguous contact'
    reasons = []
    # Start directly away from the contact, then fan out so a corner can be
    # cleared without choosing a direction through a second obstacle.
    for deg in (0, 15, -15, 30, -30, 45, -45, 60, -60):
        c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
        direction = (dy*s-dx*c)/distance, (-dx*s-dy*c)/distance
        reason = escape_obstruction(m, radius, direction)
        if not reason:
            return direction, 'offset %d deg' % deg
        if reason not in reasons:
            reasons.append(reason)
    return None, ', '.join(reasons) or 'no clear direction'


class Monitor(object):
    """Freshness uses wall time, distinct MCU frames and stamped ROS observations."""
    def __init__(self, min_match, max_xy, max_yaw):
        self.min_match, self.max_xy, self.max_yaw = min_match, max_xy, max_yaw
        self.grid = self.up = self.idle_since = None
        self.odom = self.diag = self.match_time = None
        self.odom_velocity = None
        self.odom_stamp = None
        self.command = self.last_frame = None
        self.samples = deque(maxlen=100)
        self.reset()

    def reset(self, stamp=None):
        self.seed = stamp
        self.goal_xy = None
        self.hold_since = self.resume_stamp = self.planner = None
        self.recent_match = deque(maxlen=MATCH_WINDOW)
        self.reset_start()
        self.tracking = False
        self.odom_velocity = None
        self.odom_stamp = None
        self.pose_stamp = self.sigma = self.position = None
        self.match_time = self.match_stamp = None
        self.matched_scan = None
        self.points = []
        self.escape = None
        self.escape_origin = None
        self.stall = None
        self.last_drive = None
        self.relocalize_attempts = 0
        self.motion = None
        self.explore_ready = False
        self.estimates = self.matches = 0
        self.score = 0.

    def reset_start(self):
        self.localized = False
        self.start_scores = deque(maxlen=START_WINDOW)
        self.start_pose = self.start_stamp = self.start_motion = None
        self.limited_start = False

    def precise(self):
        return (not self.uncertain() and max(self.sigma[:2]) <= .05 and
                self.sigma[2] <= .06)

    def start_window_ok(self):
        return (len(self.start_scores) == START_WINDOW and
                sum(self.start_scores) >= START_WINDOW * .875 * self.min_match - 1e-9)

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

    def stable_start(self, ros_now):
        return (self.localized and self.precise() and self.idle_since is not None and
                self.start_window_ok() and
                self.pose_stamp is not None and self.pose_stamp >= self.start_stamp and
                -.05 <= ros_now-self.pose_stamp < 1.)

    def start_observation(self, base, stamp, received):
        # 低协方差本身不能证明定位正确。须先有正常匹配，再核对停稳后的位姿。
        if self.matches >= 3:
            self.limited_start = False
        if self.goal_xy is not None and not self.limited_start:
            return
        if (not self.precise() or self.score < .80*self.min_match-1e-9 or
                (not self.limited_start and (self.idle_since is None or
                                             received-self.idle_since < .35))):
            self.start_scores.clear()
            self.limited_start = False
            return
        x, y, yaw = base
        if self.start_scores:
            x0, y0, yaw0 = self.start_pose
            distance = math.hypot(x-x0, y-y0)
            if self.limited_start:
                if (distance > START_DISTANCE or
                        (self.start_motion is not None and received-self.start_motion >= 3.)):
                    self.limited_start = False
                    return
            elif distance > .03 or math.cos(yaw-yaw0) < math.cos(.05):
                self.start_scores.clear()
        if not self.start_scores:
            self.start_pose, self.start_stamp = base, stamp
        self.start_scores.append(min(self.score, self.min_match))
        if self.limited_start and not self.start_window_ok():
            self.limited_start = False

    def feedback(self, line, now):
        try:
            up, idle = diagnostic(line)
        except (KeyError, ValueError, IndexError):
            return
        if up == self.up:
            return
        if self.up is not None and (up < self.up or up-self.up > 250):
            self.reset()
            self.idle_since = None
        self.up, self.diag = up, now
        self.idle_since = (self.idle_since if self.idle_since is not None else now) if idle else None
        self.last_frame = line

    def observe(self, scan, laser, base, received, motion=None):
        stamp = scan.header.stamp.to_sec()
        if self.match_stamp is not None and stamp <= self.match_stamp:
            return
        gap = self.match_stamp is not None and (stamp-self.match_stamp >= SCAN_TIMEOUT or
                                                received-self.match_time >= SCAN_RX_TIMEOUT)
        if gap:
            self.matches = 0
            self.recent_match.clear()
        self.position, self.match_time, self.match_stamp = base, received, stamp
        self.motion = motion
        self.score = self.grid.match(scan, laser, motion)
        self.matched_scan = scan, laser
        self.points = []
        if self.score >= self.min_match and self.goal_xy is not None:
            for i, d in enumerate(scan.ranges):
                if max(.12, scan.range_min) <= d < scan.range_max:
                    px, py = endpoint(scan, laser, motion, i, d)
                    self.points.append((px-base[0], py-base[1]))
        # 初始化后至少收到两次有效定位估计，才开始累计连续匹配帧数。
        valid = (self.seed is not None and stamp > self.seed and self.estimates >= 2 and
                 self.grid.free(*base[:2]))
        self.explore_ready = bool(self.goal_xy is not None and valid and not gap and
                                  not self.uncertain() and
                                  self.score >= .60*self.min_match)
        good = (valid and not self.uncertain() and self.score >= self.min_match and
                (self.resume_stamp is None or stamp >= self.resume_stamp))
        self.matches = self.matches + 1 if good else 0
        self.recent_match.append(good)
        if gap or not valid or self.uncertain() or self.score < .60*self.min_match:
            self.reset_start()
        elif self.matches >= 3 or self.localized:
            self.localized = True
            self.start_observation(base, stamp, received)
        # 弱匹配起步不增加正常匹配计数，恢复仍要求连续合格。
        self.tracking = (self.goal_xy is not None and not gap and valid and
                         self.escape is None and (self.limited_start or
                         (self.score + 1e-9 >= .90*self.min_match and sum(self.recent_match) >= 3)))
        if gap or not valid:
            self.hold_since = self.resume_stamp = None
            self.recent_match.clear()
        elif (self.goal_xy is not None and self.hold_since is None and
              self.matches < 3 and not self.tracking):
            self.hold_since = received

    def goal_clearance(self, x, y):
        # 接收目标时检查 0.12 至 3 米内的雷达点，最远距离与代价地图的 obstacle_range 一致。
        scan, laser = self.matched_scan
        nearest = float('inf')
        for i, distance in enumerate(scan.ranges):
            if max(.12, scan.range_min) <= distance < min(scan.range_max, 3.):
                px, py = endpoint(scan, laser, self.motion, i, distance)
                nearest = min(nearest, math.hypot(px-x, py-y))
        return nearest

    def uncertain(self):
        return (self.sigma is None or max(self.sigma[:2]) > self.max_xy or
                self.sigma[2] > self.max_yaw)

    def reason(self, now, ros_now, starting=False):
        if not self.grid:
            return 'waiting for map'
        if self.seed is None:
            return 'set 2D Pose Estimate'
        if self.sigma is None or self.estimates < 2:
            return 'waiting for AMCL updates'
        if self.uncertain():
            if (self.goal_xy is None or starting or self.escape is not None or
                    (self.hold_since is None and self.matches < 3 and not self.tracking)):
                return 'AMCL uncertainty'
            self.matches = 0
            if self.hold_since is None:
                self.hold_since = now
            return HOLD_REASON
        if self.hold_since is not None:
            return HOLD_REASON
        if (self.matches < 3 and (starting or self.goal_xy is None or not self.tracking)
                and not (self.goal_xy is None and self.stable_start(ros_now))):
            # Keep an active goal alive and let the planner provide a cautious
            # Keep the planner command active while scan quality is reported.
            return EXPLORE_REASON if self.explore_ready else 'check laser/map alignment'
        if starting and (self.idle_since is None or now-self.idle_since < .35):
            return 'waiting for standstill'
        return ''

    def drive_status(self, now):
        if self.command is None or now-self.command[0] >= COMMAND_WINDOW:
            return 'cmd=waiting'
        cmd = 'cmd=%.3f/%.3f/%.3f' % self.command[1]
        if self.diag is None or now-self.diag >= FEEDBACK_TIMEOUT:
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
        self.scan = self.last_motion = self.sent = self.saved_goal = None
        self.tf_stamp = None
        self.relocalizing = False
        self.relocalize_started = None
        self.relocalize_requested = False
        self.relocalize_called = False
        self.relocalize_thread = None
        self.plan_retries = 0
        self.last_status = 0.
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
        if active:
            self.monitor.limited_start = False
            self.monitor.start_scores.clear()
        self.monitor.escape = self.monitor.stall = None
        self.monitor.command = None
        self.monitor.goal_xy = None
        self.monitor.hold_since = self.monitor.resume_stamp = self.monitor.planner = None
        self.saved_goal = None
        self.sent = self.last_motion = None
        if self.out is not None:
            self.out.publish(Twist())
        if active:
            if self.result != HOLD_REASON and self.client.get_state() in (GoalStatus.PENDING, GoalStatus.ACTIVE):
                self.client.cancel_goal()
            self.result = reason
            m = self.monitor
            rospy.loginfo('Navigation: %s match=%.1f%% streak=%d pose=%s scan=%s',
                          reason, 100*m.score, m.matches, m.position, m.match_stamp)

    def shutdown(self):
        with self.lock:
            self.stop('shutdown')

    def cancel(self, _request):
        with self.lock:
            self.stop('cancelled')
            return TriggerResponse(True, 'Goal cancelled. Zero velocity requested.')

    def manual(self, _msg):
        # Keep explicit teleoperation separate from DWA.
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
                rospy.logwarn('invalid AMCL pose')

    def laser(self, msg):
        received = clock()
        with self.lock:
            self.scan = msg, received

    def odometry(self, msg):
        with self.lock:
            if (msg.header.frame_id == 'odom' and msg.child_frame_id == 'base_link' and
                    -.05 <= rospy.get_time()-msg.header.stamp.to_sec() < FEEDBACK_TIMEOUT):
                self.monitor.odom = clock()
                v = msg.twist.twist
                values = (v.linear.x, v.linear.y, v.angular.z)
                if finite(*values):
                    self.monitor.odom_velocity = values
                    self.monitor.odom_stamp = self.monitor.odom
            else:
                self.monitor.odom = None
                self.monitor.odom_velocity = None
                self.monitor.odom_stamp = None

    def feedback(self, msg):
        with self.lock:
            now = clock()
            self.monitor.feedback(msg.data, now)
            if self.sent is not None:
                cmd = self.monitor.command
                current = cmd[1] if cmd and now-cmd[0] < COMMAND_WINDOW else None
                m = self.monitor
                plan = m.planner
                m.samples.append(dict(t=time.time(), command=current, diag=msg.data,
                                      planner=plan[1] if plan and now-plan[0] < COMMAND_WINDOW else None,
                                      scan_stamp=m.match_stamp, match=m.score, streak=m.matches,
                                      pose=m.position, goal=m.goal_xy, state=self.result,
                                      sweep_motion=m.motion))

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
        # The chess launcher sends the initial pose once. Advertising READY
        # before the map arrives causes that pose to be discarded in seed().
        if self.client is None or starting:
            return self.monitor.reason(clock(), rospy.get_time(), starting)
        # Active navigation safety checks run in tick()/velocity(). This method
        # remains a lightweight readiness query for goal acceptance and AMCL-only mode.
        return ''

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
            self.saved_goal = goal
            self.plan_retries = 0
            self.monitor.escape_origin = self.monitor.stall = None
            self.monitor.goal_xy = x, y
            self.monitor.limited_start = self.monitor.matches < 3
            self.monitor.start_motion = None
            self.sent, self.result = clock(), 'planning'

    def escape_command(self, now, vx=0., vy=0.):
        msg = Twist()
        msg.linear.x, msg.linear.y = vx, vy
        self.out.publish(msg)
        self.monitor.command = now, (vx, vy, 0.)
        self.last_motion = now if vx or vy else None

    def publish_zero(self, now):
        """Send a fresh zero command and forget any previous non-zero output."""
        if self.out is not None:
            self.out.publish(Twist())
        self.monitor.command = now, (0., 0., 0.)
        self.last_motion = None

    def near_contacts(self):
        m = self.monitor
        threshold = max(self.radius, CONTACT_RANGE)
        return [(math.hypot(x, y), x, y) for x, y in m.points
                if x*x + y*y <= threshold*threshold]

    def contact_candidate(self, now):
        """Return true only when a recent drive request meets a near obstacle."""
        m = self.monitor
        if m.position is None or not m.points:
            return False
        if len(self.near_contacts()) < 2:
            return False
        # A zero planner command is only considered a continuation of a stall
        # after a non-zero command was already observed at the same contact.
        if m.command is not None and now-m.command[0] <= COMMAND_WINDOW and not any(m.command[1]):
            return bool(m.stall and m.stall[3])
        recent = m.last_drive
        if recent is None or now-recent[0] > .8:
            return False
        return math.hypot(*recent[1][:2]) >= .12

    def recover(self, now, ros_now):
        """Detect a collision stall, move a short safe distance, then replan."""
        m = self.monitor
        if m.goal_xy is None or m.position is None or m.match_stamp is None:
            return False
        near = self.near_contacts()
        if m.escape is None:
            if len(near) < 2 or not self.contact_candidate(now):
                m.stall = None
                return False
            x, y, _ = m.position
            if m.escape_origin and math.hypot(x-m.escape_origin[0], y-m.escape_origin[1]) > .50:
                m.escape_origin = None
            if m.stall is None:
                m.stall = (x, y, m.match_stamp, False)
                return False
            distance = math.hypot(x-m.stall[0], y-m.stall[1])
            if distance > STALL_DISTANCE:
                m.stall = (x, y, m.match_stamp, False)
                return False
            observed = m.match_stamp > m.stall[2]
            if observed and not m.stall[3]:
                m.stall = m.stall[:3] + (True,)
            if not m.stall[3] or m.match_stamp-m.stall[2] < STALL_TIME:
                return False
            m.stall = None
            if m.escape_origin:
                self.stop('stuck again at previous contact')
                return True
            m.escape = ('braking', now, ros_now, None)
            m.escape_origin = m.position
            self.result = 'stuck: braking'
            rospy.logwarn('Navigation: obstacle stall at %.3fm', min(near)[0])

        phase, started, stamp, direction = m.escape
        if phase == 'braking':
            self.publish_zero(now)
            if now-started < ESCAPE_BRAKE:
                return True
            near = self.near_contacts()
            if len(near) < 2:
                self.stop('escape: obstacle scan lost')
                return True
            direction, detail = escape_route(m, self.radius, near)
            if direction is None:
                self.stop('escape: blocked: ' + detail)
                return True
            if escape_obstruction(m, self.radius, direction):
                self.stop('escape: blocked: ' + escape_obstruction(m, self.radius, direction))
                return True
            m.escape = ('moving', now, ros_now, direction)
            m.escape_origin = m.position
            self.result = 'escape: moving away'
            phase, started, stamp, direction = m.escape

        if phase == 'moving':
            if escape_obstruction(m, self.radius, direction):
                self.stop('escape: blocked while moving')
                return True
            if now-started >= ESCAPE_TIME:
                self.publish_zero(now)
                m.escape = ('settling', now, ros_now, direction)
                self.result = 'escape: settling'
                return True
            yaw = m.position[2]
            c, s = math.cos(yaw), math.sin(yaw)
            ux, uy = direction
            self.escape_command(now, ESCAPE_SPEED*(ux*c+uy*s), ESCAPE_SPEED*(uy*c-ux*s))
            return True

        # During settling, require a newer scan and measurable displacement
        # before handing control back to move_base.
        self.publish_zero(now)
        if now-started > ESCAPE_SETTLE + 1.2:
            self.stop('escape: standstill or scan timeout')
            return True
        if m.match_stamp is None or m.match_stamp <= stamp or m.position is None:
            return True
        near = self.near_contacts()
        dx = m.position[0]-m.escape_origin[0]
        dy = m.position[1]-m.escape_origin[1]
        if now-started < ESCAPE_SETTLE:
            return True
        if near or dx*direction[0] + dy*direction[1] < .04:
            self.stop('escape: clearance or displacement insufficient')
            return True
        m.escape = None
        m.stall = None
        self.result = 'clear: replanning'
        self.replan_goal(now, 'escape')
        return True

    def replan_goal(self, now, reason):
        """Resubmit the preserved map goal after escape or localization recovery."""
        if self.saved_goal is None or self.client is None:
            self.stop('%s: goal unavailable' % reason)
            return False
        try:
            self.saved_goal.target_pose.header.stamp = rospy.Time.now()
        except (AttributeError, TypeError):
            pass
        try:
            self.client.send_goal(self.saved_goal)
        except Exception as exc:
            rospy.logwarn('Navigation: replan failed: %s', exc)
            self.stop('%s: replan failed' % reason)
            return False
        self.sent = now
        self.monitor.hold_since = self.monitor.resume_stamp = None
        self.monitor.planner = None
        self.monitor.stall = None
        self.monitor.escape_origin = None
        self.result = '%s, replanning' % reason
        return True

    def _global_localization(self):
        """Call AMCL's global recovery service outside the 50 Hz control loop."""
        try:
            rospy.wait_for_service('/global_localization', timeout=1.0)
            rospy.ServiceProxy('/global_localization', Empty)()
            ok = True
        except Exception as exc:
            ok = False
            rospy.logwarn('Navigation: global localization unavailable: %s', exc)
        with self.lock:
            self.relocalize_requested = False
            self.relocalize_called = ok

    def start_relocalization(self, now, ros_now, reason):
        """Park, trigger AMCL global localization and preserve the user goal."""
        if self.relocalizing or self.saved_goal is None:
            return
        self.relocalizing = True
        self.relocalize_started = now
        self.relocalize_requested = True
        self.relocalize_called = False
        m = self.monitor
        m.escape = m.stall = None
        m.relocalize_attempts = 0
        m.hold_since = now
        m.resume_stamp = ros_now
        m.matches = 0
        m.recent_match.clear()
        self.publish_zero(now)
        if self.client.get_state() in (GoalStatus.PENDING, GoalStatus.ACTIVE):
            self.client.cancel_goal()
        self.result = 'relocalizing: %s' % reason
        rospy.logwarn('Navigation: localization lost, starting global recovery')
        thread = threading.Thread(target=self._global_localization)
        thread.daemon = True
        self.relocalize_thread = thread
        thread.start()

    def finish_relocalization(self, now, ros_now):
        if not self.relocalizing:
            return False
        m = self.monitor
        if now-self.relocalize_started > RELOCALIZE_TIMEOUT:
            self.stop('relocalization timeout')
            self.relocalizing = False
            return True
        # A service failure is retried once, then the vehicle remains stopped so
        # a bad map cannot turn into an unbounded blind drive.
        if (not self.relocalize_requested and not self.relocalize_called and
                now-self.relocalize_started > 1.0):
            if m.relocalize_attempts < RELOCALIZE_RETRIES:
                m.relocalize_attempts += 1
                self.relocalize_requested = True
                thread = threading.Thread(target=self._global_localization)
                thread.daemon = True
                self.relocalize_thread = thread
                thread.start()
            return True
        fresh = (m.pose_stamp is not None and -.05 <= ros_now-m.pose_stamp < 1.0)
        if (m.tracking and not m.uncertain() and m.matches >= RELOCALIZE_MATCHES and fresh):
            x, y = m.goal_xy
            if not m.grid.free(x, y, self.radius) or m.goal_clearance(x, y) < self.radius:
                self.stop('goal obstructed after relocalization')
                self.relocalizing = False
                return True
            m.hold_since = m.resume_stamp = None
            self.relocalizing = False
            self.relocalize_requested = False
            self.replan_goal(now, 'relocalized')
            return True
        self.publish_zero(now)
        return True

    def safety_reason(self, now, ros_now):
        """Return a motion-hold reason for an active goal, with short sensor grace."""
        m = self.monitor
        if m.uncertain() and m.matches >= 3:
            if m.hold_since is None:
                m.hold_since = now
            return HOLD_REASON
        if m.hold_since is not None:
            return HOLD_REASON
        if m.match_time is None or now-m.match_time >= SCAN_RX_TIMEOUT:
            return 'stale scan'
        if m.odom is None or now-m.odom >= FEEDBACK_TIMEOUT:
            return 'stale odom'
        if m.diag is None or now-m.diag >= FEEDBACK_TIMEOUT:
            return 'stale chassis'
        tf_stamp = getattr(self, 'tf_stamp', None)
        if tf_stamp is None or not -.05 <= ros_now-tf_stamp < SCAN_TIMEOUT:
            return 'stale map TF'
        return ''

    def velocity(self, msg):
        with self.lock:
            if self.sent is None:
                return
            if getattr(msg, '_connection_header', {}).get('callerid') != '/move_base':
                return
            now = clock()
            v = msg.linear.x, msg.linear.y, msg.angular.z
            if getattr(self, 'relocalizing', False) or self.monitor.escape is not None:
                return
            if not finite(*v):
                self.publish_zero(now)
                self.result = 'invalid planner velocity'
                return
            reason = self.safety_reason(now, rospy.get_time())
            speed = math.hypot(v[0], v[1])
            if reason:
                self.publish_zero(now)
                if reason not in (HOLD_REASON, 'stale scan', 'stale odom',
                                  'stale chassis', 'stale map TF'):
                    self.result = reason
                return
            if speed > MAX_TRANS:
                self.publish_zero(now)
                self.result = 'translation over limit'
                return
            if self.client.get_state() != GoalStatus.ACTIVE:
                return
            m = self.monitor
            m.planner = now, v
            distance, approach = None, MAX_TRANS
            if speed and m.goal_xy is not None and m.position is not None and m.match_stamp is not None:
                gx, gy = m.goal_xy
                x, y, _ = m.position
                distance = math.hypot(gx-x, gy-y)
                approach = approach_limit(distance, rospy.get_time()-m.match_stamp)
            score = min(m.score, m.min_match) if m.limited_start else m.score
            v, self.result = bounded_velocity(v, m.command, now, self.max_trans,
                                              self.max_yaw, score, m.min_match, approach)
            if m.limited_start and any(v) and m.start_motion is None:
                m.start_motion = now
            if self.result == 'approach' and distance is not None:
                self.result = 'approach %.2fm limit=%.2fm/s' % (distance, approach)
            out = Twist()
            out.linear.x, out.linear.y, out.angular.z = v
            # Never replay a cached nonzero Twist, even for a single control tick.
            self.out.publish(out)
            m.command = now, v
            self.last_motion = now if any(v) else None
            if any(v):
                m.last_drive = now, v

    def tick(self):
        with self.lock:
            now, ros_now = clock(), rospy.get_time()
            self.check_scan(ros_now)
            reason = self.reason(starting=self.sent is None)
            if self.sent is not None and self.client is not None:
                if getattr(self, 'relocalizing', False):
                    self.finish_relocalization(now, ros_now)
                    reason = 'relocalizing'
                else:
                    state = self.client.get_state()
                    safety = self.safety_reason(now, ros_now)
                    # A sustained AMCL uncertainty means the map pose is no
                    # longer trustworthy. Keep the map goal, stop the chassis,
                    # ask AMCL for a global recovery and resume automatically.
                    if (safety == HOLD_REASON and self.monitor.hold_since is not None and
                            now-self.monitor.hold_since >= RELOCALIZE_DELAY and
                            self.monitor.goal_xy is not None):
                        self.start_relocalization(now, ros_now, 'AMCL uncertainty')
                        reason = 'relocalizing'
                    elif state == GoalStatus.SUCCEEDED:
                        self.stop('arrived')
                    elif state not in (GoalStatus.PENDING, GoalStatus.ACTIVE):
                        detail = ' '.join(self.client.get_goal_status_text().split())
                        # Preserve the map goal for a small number of planner
                        # aborts. This recovers from transient obstacle layers,
                        # while a repeated failure ends the session clearly.
                        if (getattr(self, 'saved_goal', None) is not None and
                                'plan' in detail.lower() and
                                getattr(self, 'plan_retries', 0) < 2):
                            self.plan_retries = getattr(self, 'plan_retries', 0) + 1
                            self.replan_goal(now, 'planner recovery')
                        else:
                            result = 'ended (%d)' % state
                            if self.monitor.goal_xy is not None:
                                result += ' goal=(%.3f,%.3f)' % self.monitor.goal_xy
                            self.stop(result + (' ' + detail if detail else ''))
                    elif safety:
                        self.publish_zero(now)
                        self.result = safety
                        reason = safety
                    elif state == GoalStatus.ACTIVE and self.monitor.matches >= 3:
                        if not self.recover(now, ros_now):
                            reason = ''
                    elif state == GoalStatus.ACTIVE:
                        self.monitor.stall = None
            if now-self.last_status >= .5:
                m = self.monitor
                pose = '%.2f,%.2f,%.2f' % m.position if m.position else '-'
                sigma = '%.3f,%.3f,%.3f' % m.sigma if m.sigma else '-'
                state = reason or ('NAVIGATING' if self.sent is not None else 'READY')
                drive = ' | ' + m.drive_status(now) if self.sent is not None else ''
                if m.limited_start or (state == 'READY' and m.matches < 3):
                    drive += ' | limited start'
                result = ('last=' if self.sent is None else '') + self.result
                self.status.publish('%s | %s | %s | x,y,yaw=%s std=%s match=%.0f%%%s' %
                                    ('nav' if self.client else 'amcl', state, result,
                                     pose, sigma, 100*m.score, drive))
                self.last_status = now

    def initialize(self):
        # Service calls must not delay the control loop.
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
                if m.hold_since is not None:
                    if m.resume_stamp is None:
                        continue
                elif self.updates and m.seed is not None and m.estimates < 4:
                    self.updates -= 1
                elif not (m.goal_xy is None and m.matches < 3 and m.start_window_ok()
                          and m.idle_since is not None and not m.stable_start(rospy.get_time())):
                    continue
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
    set_cpu_affinity()
    rospy.init_node('navigation')
    Navigation().run()
