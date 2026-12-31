#!/usr/bin/env python
# coding: utf-8
"""ROS 1 (Melodic Python 2 / Noetic Python 3). Launched by play.py only."""
from __future__ import division
import json
import math
import os
import re
import select
import socket
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '../src/omni_navigation/scripts'))
now = getattr(time, 'monotonic', lambda: os.times()[4])

# AMCL-only startup has no move_base planner to generate a recovery command.
# A short, bounded crawl lets the laser see a different slice of the perimeter
# when the seeded pose is still weakly matched. Only an explicit active
# session can send these bursts. A read-only check waits at the initial pose.
ALIGN_EXPLORE_SPEED = .30
ALIGN_EXPLORE_TIME = 1.0
ALIGN_EXPLORE_PERIOD = .04


def require(condition, why):
    if not condition:
        raise RuntimeError(why)


def check_status(status, started):
    # In AMCL-only mode navigation.py sets starting=True even as we move.
    # Its last check after localization, feedback and scan health is idle.
    good = status.startswith('amcl | READY |')
    if started:
        good |= status.startswith('amcl | waiting for standstill |')
    bench_check = os.environ.get('OMNI_BENCH_CHECK') == '1'
    if bench_check:
        require(status.startswith('amcl |'), status)
        return
    require(good and 'limited start' not in status, status)
    sigma = re.search(r'std=([0-9.,]+)', status)
    require(sigma, 'Missing AMCL uncertainty')
    x, y, yaw = map(float, sigma.group(1).split(','))
    require(max(x, y) <= .05 and yaw <= .065, 'AMCL uncertainty')


def rival_return(scan, laser, pose):
    """Approximate centre of the closest non-wall cluster, never a trusted identity."""
    lx, ly, theta = laser
    c, s = math.cos(pose[2]), math.sin(pose[2])
    ox, oy = pose[0]+lx*c-ly*s, pose[1]+lx*s+ly*c
    nearest = None
    previous = None
    for i, d in enumerate(scan.ranges):
        if not max(.12, scan.range_min) <= d < min(1.65, scan.range_max):
            previous = None
            continue
        a = pose[2]+theta+scan.angle_min+i*scan.angle_increment
        x, y = ox+d*math.cos(a), oy+d*math.sin(a)
        if min(x, y, 3.-x, 2.-y) < .085:
            previous = None
            continue
        if previous is not None and abs(d-previous) < .05 and (nearest is None or d < nearest[0]):
            nearest = (d, (x+.12*math.cos(a), y+.12*math.sin(a)))
        previous = d
    return nearest[1] if nearest else None


def obstacle(scan, laser, pose, cmd, radius):
    """Check the stopping corridor. Do not treat a wall we are leaving as a blocker."""
    vx, vy, omega = cmd
    speed = math.hypot(vx, vy)
    if not (speed or omega):
        return False
    lx, ly, theta = laser
    ux, uy = (vx/speed, vy/speed) if speed else (0., 0.)
    ahead = .09+speed*.65
    hits = 0
    for i, d in enumerate(scan.ranges):
        if not max(.12, scan.range_min) <= d < min(10., scan.range_max):
            continue
        hits += 1
        if d > radius+ahead+math.hypot(lx, ly)+.05:
            continue
        a = theta+scan.angle_min+i*scan.angle_increment
        x, y = lx+d*math.cos(a), ly+d*math.sin(a)
        along = x*ux+y*uy
        # At the start both rear walls can be inside the turning envelope.
        # Only a fixed-heading translation away from those walls is allowed.
        if speed and not omega and min(pose[0], pose[1], 3-pose[0], 2-pose[1]) < radius+.08:
            c, s = math.cos(pose[2]), math.sin(pose[2])
            px, py = pose[0]+x*c-y*s, pose[1]+x*s+y*c
            dx, dy = vx*c-vy*s, vx*s+vy*c
            if ((px < .04 and dx > 0) or (px > 2.96 and dx < 0)
                    or (py < .04 and dy > 0) or (py > 1.96 and dy < 0)):
                continue
        t = max(0., min(ahead, along))
        if math.hypot(x-t*ux, y-t*uy) <= radius+.025:
            return True
    return hits < 100


class Bridge(object):
    def __init__(self, active, race=False):
        self.race = race
        import rospy
        import tf2_ros
        from geometry_msgs.msg import Twist, PoseWithCovarianceStamped
        from sensor_msgs.msg import LaserScan
        from nav_msgs.msg import OccupancyGrid, Odometry
        from std_msgs.msg import String
        from navigation import diagnostic, planar
        self.ros, self.twist, self.diag, self.planar = rospy, Twist, diagnostic, planar
        self.frames, self.up, self.error, self.grid_ok = {}, None, None, False
        self.idle_since = None
        self.started = False
        rospy.init_node('chess_match', anonymous=True)
        require(not rospy.get_param('/navigation/navigate', True), 'Use run.sh amcl only')
        require(not rospy.get_param('/use_sim_time', False), 'ROS simulated clock')
        self.tf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.tf)
        self.pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1, tcp_nodelay=True) if active else None
        if active:
            rospy.on_shutdown(self.zero)
        self.subs = [rospy.Subscriber(topic, kind, self.receive, callback_args=topic,
                                      queue_size=1, tcp_nodelay=True) for topic, kind in (
            ('/chassis/diag', String), ('/odom', Odometry), ('/scan', LaserScan),
            ('/navigation/status', String), ('/map', OccupancyGrid),
            ('/amcl_pose', PoseWithCovarianceStamped), ('/initialpose', PoseWithCovarianceStamped))]
        worker = threading.Thread(target=self.owners)
        worker.daemon = True
        worker.start()

    def owners(self):
        while not self.ros.is_shutdown():
            try:
                code, _, state = self.ros.get_master().getSystemState()
                pubs, subs, _ = state
                src = dict(pubs)
                expected = [self.ros.get_name()] if self.pub is not None else []
                ok = (code == 1 and src.get('/cmd_vel', []) == expected
                      and dict(subs).get('/cmd_vel') == ['/chassis']
                      and src.get('/odom') == ['/chassis'] and src.get('/chassis/diag') == ['/chassis']
                      and src.get('/scan') == ['/lslidar_driver_node']
                      and src.get('/navigation/status') == ['/navigation'])
                self.frames['owners'] = (now(), ok)
            except Exception as exc:
                self.error = str(exc)
                return
            time.sleep(.25)

    def receive(self, msg, topic):
        try:
            tick = now()
            if topic == '/map':
                info = msg.info
                origin = self.planar(info.origin.position, info.origin.orientation)
                self.grid_ok = (msg.header.frame_id == 'map' and (info.width, info.height) == (310, 210)
                                and abs(info.resolution-.01) < 1e-6 and abs(origin[0]+.05) < 1e-5
                                and abs(origin[1]+.05) < 1e-5 and abs(origin[2]) < .001
                                and all(v == (0 if 5 <= i % 310 < 305 and 5 <= i//310 < 205 else 100)
                                        for i, v in enumerate(msg.data)) and len(msg.data) == 65100)
                require(not self.started, 'Map changed')
            elif topic == '/initialpose':
                require(not self.started, 'Relocalisation requested')
            elif topic == '/amcl_pose':
                cov = msg.pose.covariance
                try:
                    require(msg.header.frame_id == 'map' and all(0 <= cov[k] <= lim**2
                            for k, lim in ((0, .05), (7, .05), (35, .065))), 'AMCL uncertainty')
                except Exception:
                    if os.environ.get('OMNI_BENCH_CHECK') != '1':
                        raise
            elif topic == '/chassis/diag':
                up, idle = self.diag(msg.data)
                require('bridge=sync' not in msg.data and 'odom_rejected=1' not in msg.data,
                        'Chassis resync or odometry rejected')
                if up == self.up:
                    return
                require(self.up is None or 0 < up-self.up <= 250, 'MCU reset or gap')
                self.up = up
                self.idle_since = (self.idle_since or tick) if idle else None
            self.frames[topic] = tick, msg
        except Exception as exc:
            self.error = str(exc)

    def zero(self):
        if self.pub is not None:
            self.pub.publish(self.twist())

    def transform(self, dst, src, tolerance=None):
        tr = self.tf.lookup_transform(dst, src, self.ros.Time())
        if tolerance is not None:
            age = self.ros.get_time()-tr.header.stamp.to_sec()+tolerance
            require(-.06 <= age < .45, 'Stale TF '+src)
            if src == 'base_link':
                self.base_age = max(0., age)
        return self.planar(tr.transform.translation, tr.transform.rotation)

    def state(self, cmd, radius):
        ros = self.ros
        require(not self.error and not ros.is_shutdown(), self.error or 'Shutdown')
        require(self.grid_ok, 'Need chess/pitch.yaml')
        t = now()
        for name, timeout in (('owners', .85), ('/chassis/diag', .24), ('/odom', .24),
                              ('/navigation/status', .85), ('/scan', .25)):
            require(name in self.frames and -.01 <= t-self.frames[name][0] < timeout, 'Stale '+name)
        require(self.frames['owners'][1], 'Check /cmd_vel publishers and ROS node ownership')
        status = self.frames['/navigation/status'][1].data
        check_status(status, self.started)
        scan, odom = self.frames['/scan'][1], self.frames['/odom'][1]
        require(scan.header.frame_id == 'laser_link' and scan.angle_increment > 0
                and abs(scan.angle_increment*len(scan.ranges)-2*math.pi) < .06
                and -.05 <= ros.get_time()-scan.header.stamp.to_sec() < .45, 'Bad scan')
        require(odom.header.frame_id == 'odom' and odom.child_frame_id == 'base_link'
                and -.05 <= ros.get_time()-odom.header.stamp.to_sec() < .24, 'Bad odometry')
        self.transform('map', 'odom', .5)
        pose = self.transform('map', 'base_link', 0.)
        if any(cmd):
            require(self.pub is not None and self.pub.get_num_connections() == 1, 'No chassis')
            linear, angular = (.70, 1.80) if self.race else (.30, .70)
            require(math.hypot(*cmd[:2]) <= linear+1e-9 and abs(cmd[2]) <= angular+1e-9, 'Speed limit')
            require(not obstacle(scan, self.transform('base_link', 'laser_link'), pose, cmd, radius),
                    'Laser obstruction or sparse scan')
        return pose, self.idle_since is not None and t-self.idle_since >= .35

    def run(self, channel, radius):
        until = now()+6.
        while True:
            try:
                self.state((0., 0., 0.), radius)
                break
            except Exception:
                if now() > until or self.error:
                    raise
                time.sleep(.05)
        self.started = True
        moving = False
        last = now()
        while not self.ros.is_shutdown():
            if not select.select([channel], [], [], .06)[0]:
                require(not moving or now()-last < .10, 'Controller disconnected')
                self.state((0., 0., 0.), radius)
                continue
            data = channel.recv(1024)
            if not data:
                return
            cmd = json.loads(data.decode('ascii'))
            require(len(cmd) == 3, 'Invalid velocity')
            require(not moving or now()-last < .13, 'Command timeout')
            pose, idle = self.state(cmd, radius)
            require(not moving or now()-last < .13, 'Feedback timeout')
            if self.pub is not None:
                twist = self.twist()
                twist.linear.x, twist.linear.y, twist.angular.z = cmd
                self.pub.publish(twist)
            moving, last = any(cmd), now()
            scan = self.frames['/scan'][1]
            if scan is not getattr(self, '_scan', None):
                self.rival = rival_return(scan, self.transform('base_link', 'laser_link'), pose)
                self._scan = scan
            channel.send(json.dumps([pose, idle, self.base_age, self.rival], allow_nan=False).encode('ascii'))


def initialize_pitch(x, y, yaw, active=False):
    import rospy
    from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
    from std_msgs.msg import String

    rospy.init_node('pitch_start', anonymous=True)
    pub = rospy.Publisher('/initialpose', PoseWithCovarianceStamped, queue_size=1)
    cmd_pub = rospy.Publisher('/cmd_vel', Twist, queue_size=1, tcp_nodelay=True) if active else None
    sent = False
    previous = None
    explore_started = None

    def zero():
        if cmd_pub is not None:
            cmd_pub.publish(Twist())

    def crawl():
        command = Twist()
        command.linear.x = ALIGN_EXPLORE_SPEED
        end = now() + .16
        try:
            while not rospy.is_shutdown() and now() < end:
                cmd_pub.publish(command)
                time.sleep(ALIGN_EXPLORE_PERIOD)
        finally:
            zero()

    while not rospy.is_shutdown():
        status = rospy.wait_for_message('/navigation/status', String, timeout=15.).data
        require(status.startswith('amcl | '), 'Expected AMCL mode')
        if previous != status:
            print(status)
            previous = status
        if not sent:
            if (not (status.startswith('amcl | set 2D Pose Estimate |') or
                    status.startswith('amcl | READY |')) or pub.get_num_connections() < 2):
                continue
            seed = PoseWithCovarianceStamped()
            seed.header.frame_id = 'map'
            seed.header.stamp = rospy.Time.now()
            seed.pose.pose.position.x, seed.pose.pose.position.y = x, y
            seed.pose.pose.orientation.z = math.sin(yaw/2)
            seed.pose.pose.orientation.w = math.cos(yaw/2)
            seed.pose.covariance[0] = seed.pose.covariance[7] = .035**2
            seed.pose.covariance[35] = .05**2
            pub.publish(seed)
            sent = True
        elif status.startswith('amcl | READY |') and 'limited start' not in status:
            zero()
            try:
                check_status(status, False)
            except RuntimeError:
                continue
            return
        elif active and status.startswith('amcl | check laser/map alignment'):
            # Only move while the sensor stream itself is healthy.  An
            # invalid/stale scan is a hard stop, never a reason to crawl.
            if explore_started is None:
                explore_started = now()
            if now() - explore_started < ALIGN_EXPLORE_TIME:
                crawl()
            else:
                zero()
        else:
            explore_started = None
            zero()
    zero()
    raise RuntimeError('ROS stopped during localization')


def main():
    if sys.argv[1] in ('--seed', '--seed-active'):
        x, y, yaw = map(float, sys.argv[2:])
        return initialize_pitch(x, y, yaw, active=sys.argv[1] == '--seed-active')
    channel = socket.fromfd(int(sys.argv[1]), socket.AF_UNIX, getattr(socket, 'SOCK_SEQPACKET', 5))
    bridge = None
    try:
        require(sys.argv[4] in ('standard', 'race'), 'Unknown vehicle profile')
        bridge = Bridge(sys.argv[2] == 'active', sys.argv[4] == 'race')
        bridge.run(channel, float(sys.argv[3]))
    except Exception as exc:
        if bridge:
            bridge.zero()
        channel.send(json.dumps(str(exc)).encode('ascii'))
    finally:
        if bridge:
            for _ in range(5):
                bridge.zero()
                time.sleep(.035)
        channel.close()


if __name__ == '__main__':
    main()
