#!/usr/bin/env python
# coding: utf-8
"""Melodic/Noetic integration test. Private master, synthetic room, no device nodes."""
from __future__ import print_function, division
import glob
import json
import math
import os
import shutil
import signal
import socket
import subprocess
import tempfile
import time
import xml.etree.ElementTree as ET

LASER_X = 0.09
NAV = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))


def prepare(folder):
    # Keep the production AMCL, static transforms, costmaps, action and topic routing.
    tree = ET.parse(os.path.join(NAV, 'launch/navigation.launch'))
    launch = tree.getroot()
    robot = ET.parse(os.path.join(os.path.dirname(NAV), 'omni_chassis/launch/robot.launch'))
    for name in ('laser_tf', 'imu_tf'):
        launch.append(robot.find("node[@name='%s']" % name))
    allowed = {'static_transform_publisher', 'map_server', 'amcl', 'navigation.py', 'move_base'}
    if any(n.get('type') not in allowed for n in launch.iter('node')) or launch.findall('.//include'):
        raise RuntimeError('unexpected node in simulation')
    tree.write(os.path.join(folder, 'sim.launch'))
    with open(os.path.join(folder, 'room.yaml'), 'w') as f:
        f.write('image: room.pgm\nresolution: 0.05\norigin: [-2.0,-1.5,0.0]\n'
                'negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    with open(os.path.join(folder, 'room.pgm'), 'wb') as f:
        f.write(b'P5\n100 80\n255\n')
        f.write(b'\0'*100 + (b'\0' + b'\xfe'*98 + b'\0')*78 + b'\0'*100)


def simulate():
    import rospy
    import tf2_ros
    from geometry_msgs.msg import TransformStamped, PoseStamped, PoseWithCovarianceStamped, Twist
    from sensor_msgs.msg import LaserScan
    from nav_msgs.msg import Odometry, Path
    from std_msgs.msg import String
    from std_srvs.srv import Trigger

    rospy.init_node('simulated_vehicle', anonymous=True)
    pub = lambda t, k: rospy.Publisher(t, k, queue_size=1)
    odom, scan = pub('/odom', Odometry), pub('/scan', LaserScan)
    diag = pub('/chassis/diag', String)
    seed = pub('/initialpose', PoseWithCovarianceStamped)
    goal = pub('/move_base_simple/goal', PoseStamped)
    tf = tf2_ros.TransformBroadcaster()
    status, commands, paths = [], [], []
    def record_path(msg):
        points = [p.pose.position for p in msg.poses]
        if len(points) >= 2:
            distance = lambda a, b: math.hypot(a.x-b.x, a.y-b.y)
            paths.append((distance(points[0], points[-1]),
                          sum(distance(a, b) for a, b in zip(points, points[1:]))))
    rospy.Subscriber('/move_base/GlobalPlanner/plan', Path, record_path, queue_size=1)
    rospy.Subscriber('/navigation/status', String, lambda m: status.append(m.data))
    rospy.Subscriber('/navigation/cmd_vel', Twist,
                     lambda m: commands.append((m.linear.x, m.linear.y, m.angular.z)))
    x = y = yaw = 0.
    start = last = time.time()
    last_scan = mcu_start = start
    pending_scan = None
    phase, since = 'starting', start
    mark = 0
    while time.time()-start < 60:
        now = time.time()
        dt, last = now-last, now
        u, v, w = commands[-1] if commands else (0., 0., 0.)
        x += dt*(math.cos(yaw)*u - math.sin(yaw)*v)
        y += dt*(math.sin(yaw)*u + math.cos(yaw)*v)
        yaw += w*dt
        o = Odometry()
        o.header.frame_id, o.child_frame_id = 'odom', 'base_link'
        o.header.stamp = rospy.Time.now()
        p = o.pose.pose
        p.position.x, p.position.y = x, y
        p.orientation.w, p.orientation.z = math.cos(yaw/2), math.sin(yaw/2)
        o.twist.twist.linear.x, o.twist.twist.linear.y, o.twist.twist.angular.z = u, v, w
        t = TransformStamped()
        t.header, t.child_frame_id = o.header, o.child_frame_id
        t.transform.translation.x, t.transform.translation.y = x, y
        t.transform.rotation = p.orientation
        tf.sendTransform(t)
        odom.publish(o)
        diag.publish('D,up=%d,track=5,imu=2,wd=200/0,hold=0,fault=0,ccr=0/0/0,'
                     'V=%f/%f/%f,M1=0/0/0/0,M2=0/0/0/0,M3=0/0/0/0' %
                     (int((now-mcu_start)*1000), u, v, w))
        if now-last_scan >= .115 and phase != 'lost_scan':
            last_scan = now
            # N10 timestamps the first ray and publishes a reversed full turn.
            # Synthesize the sweep from the previous pose to the current one.
            if pending_scan is not None:
                stamp, x0, y0, yaw0 = pending_scan
                s = LaserScan()
                s.header.frame_id, s.header.stamp = 'laser_link', stamp
                s.scan_time = (o.header.stamp-stamp).to_sec()
                s.time_increment = s.scan_time/560
                s.angle_min, s.angle_increment = 0., math.pi/280
                s.angle_max = 560*s.angle_increment
                s.range_min, s.range_max = .12, 10.
                for i in range(561):
                    f = (560-i)/560.
                    h = yaw0+f*(yaw-yaw0)
                    lx = x0+f*(x-x0)+LASER_X*math.cos(h)
                    ly = y0+f*(y-y0)+LASER_X*math.sin(h)
                    a = h+i*s.angle_increment
                    c, b = math.cos(a), math.sin(a)
                    dx = ((2.95 if c > 0 else -1.95)-lx)/c if abs(c) > 1e-6 else 1e6
                    dy = ((2.45 if b > 0 else -1.45)-ly)/b if abs(b) > 1e-6 else 1e6
                    s.ranges.append(min(dx, dy))
                scan.publish(s)
            pending_scan = o.header.stamp, x, y, yaw
        state = status[-1] if status else ''
        ready = '| READY |' in state
        previous = phase
        if phase == 'starting' and 'set 2D Pose Estimate' in state:
            g = PoseStamped()
            g.header.frame_id, g.header.stamp = 'map', rospy.Time.now()
            g.pose.orientation.w, g.pose.position.x = 1., .65
            goal.publish(g)
            phase = 'unlocalized'
        elif phase == 'unlocalized' and now-since > 1.:
            assert not any(any(cmd) for cmd in commands), 'moved without localization'
            init = PoseWithCovarianceStamped()
            init.header.frame_id, init.header.stamp = 'map', rospy.Time.now()
            init.pose.pose.orientation.w = 1.
            for i in (0, 7, 35):
                init.pose.covariance[i] = .04
            seed.publish(init)
            phase = 'initializing'
        elif phase in ('initializing', 'recover', 'cancelled', 'arrived', 'long_done') and ready and now-since > 1.:
            if phase != 'initializing':
                assert not any(any(cmd) for cmd in commands[mark:]), 'old goal resumed'
            g.header.stamp = rospy.Time.now()
            goals = {'cancelled': (.5, .35, .6), 'arrived': (2.30, .35, .6)}
            g.pose.position.x, g.pose.position.y, heading = goals.get(phase, (1.1, 0., 0.))
            g.pose.orientation.z, g.pose.orientation.w = math.sin(heading/2), math.cos(heading/2)
            goal.publish(g)
            phase = dict(initializing='moving', recover='second', cancelled='finish',
                         arrived='long_run', long_done='restart')[phase]
        elif phase == 'moving' and u > .03:
            phase = 'lost_scan'
        elif phase == 'lost_scan' and now-since > 1.05:
            assert not any(commands[-1]) and 'scan' in state, state
            phase, mark = 'recover', len(commands)
        elif phase == 'second' and u > .03:
            rospy.ServiceProxy('/navigation/cancel', Trigger)()
            phase = 'cancelling'
        elif phase == 'cancelling' and now-since > .4:
            assert not any(commands[-1]), state
            phase, mark = 'cancelled', len(commands)
        elif phase == 'finish' and 'arrived' in state:
            assert math.hypot(x-.5, y-.35) < .16 and abs(yaw-.6) < .21, (x,y,yaw,state)
            assert not any(commands[-1]), state
            phase, mark = 'arrived', len(commands)
        elif phase == 'long_run' and now-since > 1. and 'arrived' in state:
            assert math.hypot(x-2.30, y-.35) < .16 and abs(yaw-.6) < .21, (x,y,yaw,state)
            assert not any(commands[-1]), state
            phase, mark = 'long_done', len(commands)
        elif phase in ('finish', 'long_run') and now-since > 10.:
            raise RuntimeError('goal stalled: %s at %.3f, %.3f, %.3f' % (state,x,y,yaw))
        elif phase == 'restart' and abs(u)+abs(v) > .03:
            mcu_start, phase = now, 'reboot'
        elif phase == 'reboot' and now-since > 1.:
            assert not any(commands[-1]) and 'set 2D Pose Estimate' in state, state
            speeds = [math.hypot(a,b) for a,b,_ in commands if a or b]
            assert speeds and abs(speeds[0]-.48) < 1e-6, speeds
            # The norm of a diagonal scaled to 0.40 may round one ulp below it.
            assert min(speeds) >= .40-1e-12 and .48 < max(speeds) <= .70+1e-9, speeds
            assert max(abs(cmd[2]) for cmd in commands) <= .60+1e-9, commands
            for name, field, limit in [('max_trans','max_vel_trans',.70),
                                       ('max_yaw_rate','max_vel_theta',.60)]:
                assert abs(rospy.get_param('/navigation/'+name)-limit) < 1e-6
                assert abs(rospy.get_param('/move_base/DWAPlannerROS/'+field)-limit) < 1e-6
            # In the empty room the planner must not trace repeated loops.
            assert paths and all(length <= 1.5*direct+.15 for direct, length in paths), paths
            for param in ('navigation/radius', 'move_base/global_costmap/robot_radius',
                          'move_base/local_costmap/robot_radius',
                          'move_base/global_costmap/inflation/inflation_radius',
                          'move_base/local_costmap/inflation/inflation_radius'):
                assert abs(rospy.get_param('/'+param)-.10) < 1e-5, param
            print('Translation m/s: first %.3f min %.3f max %.3f' %
                  (speeds[0], min(speeds), max(speeds)))
            with open(glob.glob(os.path.join(os.environ['OMNI_LOG_DIR'], 'nav_drive_*.jsonl'))[0]) as f:
                traces = [json.loads(line) for line in f if line.endswith('\n')]
            moving = [r for r in traces if r['command'] and any(r['command'])]
            compensated = [r for r in moving if r['sweep_motion'] and
                           any(abs(d) > .01 for d in r['sweep_motion'][:3])]
            assert compensated, 'no moving scan was compensated'
            print('Moving feedback with deskew: %d/%d, minimum match %.1f%%' %
                  (len(compensated), len(moving), 100*min(r['match'] for r in compensated)))
            print('PASS: localization, scan loss, cancel, XY+yaw arrival, MCU restart')
            return
        if phase != previous:
            since = now
            print('%.2fs %s x=%.3f y=%.3f %s' % (now-start, phase, x, y, state))
        time.sleep(.045)
    raise RuntimeError('timeout in %s: %s' % (phase, status[-3:]))


def main():
    folder = tempfile.mkdtemp(prefix='omni-nav-')
    process = None
    success = False
    try:
        prepare(folder)
        sock = socket.socket()
        sock.bind(('127.0.0.1', 0))
        port = str(sock.getsockname()[1])
        sock.close()
        os.environ.update(ROS_MASTER_URI='http://127.0.0.1:'+port, ROS_IP='127.0.0.1',
                          ROS_HOME=folder, OMNI_LOG_DIR=folder, LASER_POSE='%.2f 0 0.15 0 0 0' % LASER_X)
        for key in ('ROS_HOSTNAME', 'NAV_SPEED', 'NAV_YAW_RATE', 'ROBOT_RADIUS'):
            os.environ.pop(key, None)
        with open(os.path.join(folder, 'test.log'), 'w') as log:
            process = subprocess.Popen(['roslaunch', '-p', port, folder+'/sim.launch',
                                        'mode:=nav', 'map:='+folder+'/room.yaml'],
                                       stdout=log, stderr=subprocess.STDOUT)
            import rosgraph
            end = time.time()+25.
            while not rosgraph.is_master_online():
                if process.poll() is not None or time.time() >= end:
                    raise RuntimeError('roslaunch failed')
                time.sleep(.25)
            simulate()
    except Exception:
        print('Inspect '+folder+'/test.log')
        raise
    else:
        success = True
    finally:
        if process and process.poll() is None:
            process.send_signal(signal.SIGINT)
            process.wait()
        if success:
            shutil.rmtree(folder)


if __name__ == '__main__':
    main()
