"""Offline checks for navigation. No ROS master, devices or GUI needed."""
import importlib.util
import json
import math
import os
from pathlib import Path
import sys
import tempfile
import threading
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch
from xml.etree import ElementTree as ET

from tests.test_full_range import CH, NAV, ROOT, mock_ros, read_module, twist
import nav_sim

modules = mock_ros()
modules.update({'actionlib': NS(), 'tf2_ros': NS(),
                'actionlib_msgs.msg': NS(GoalStatus=NS(PENDING=0, ACTIVE=1, SUCCEEDED=3)),
                'move_base_msgs.msg': NS(MoveBaseAction=object, MoveBaseGoal=NS),
                'sensor_msgs.msg': NS(LaserScan=object)})
modules['nav_msgs.msg'].OccupancyGrid = object
modules['std_srvs.srv'].Empty = object
modules['geometry_msgs.msg'].PoseStamped = object
modules['geometry_msgs.msg'].PoseWithCovarianceStamped = object
modules['rospy'].logwarn = modules['rospy'].loginfo = lambda *args: None
with patch.dict(sys.modules, modules):
    nav = read_module('navigation')


def pose(x=0., y=0., yaw=0.):
    return NS(position=NS(x=x, y=y, z=0.),
              orientation=NS(x=0., y=0., z=math.sin(yaw/2), w=math.cos(yaw/2)))


def header(t, frame='map'):
    return NS(stamp=NS(to_sec=lambda: t), frame_id=frame)


def grid():
    data = [0]*1600
    for i in range(40):
        data[i] = data[39*40+i] = data[i*40] = data[40*i+39] = 100
    return nav.Grid(NS(header=header(0), data=data,
                       info=NS(width=40, height=40, resolution=.1, origin=pose(-2, -2))))


def scan(t):
    return NS(header=header(t, 'laser_link'), angle_min=0., angle_increment=math.pi/90,
              range_min=.12, range_max=10.,
              ranges=[1.95/max(abs(math.cos(i*math.pi/90)), abs(math.sin(i*math.pi/90)))
                      for i in range(180)])


def diag(up):
    return ('D,up=%d,track=5,imu=2,wd=200/0,hold=0,fault=0,ccr=0/0/0,'
            'V=0/0/0,M1=0/0/0/0,M2=0/0/0/0,M3=0/0/0/0' % up)


def estimate(t, var=.01):
    return NS(header=header(t), pose=NS(covariance=[var]*36, pose=pose()))


def ready():
    m = nav.Monitor(.4, .25, .30)
    m.grid = grid()
    m.reset(9.)
    m.estimate(estimate(9.3))
    m.estimate(estimate(9.4))
    for i in range(11):
        m.feedback(diag(1000+i*50), 9.5+.05*i)
    m.odom = 10.
    for stamp in (9.7, 9.8, 9.9):
        m.observe(scan(stamp), (0,0,0), (0,0,0), stamp)
    return m


class NavigationTests(unittest.TestCase):
    def test_grid(self):
        g = grid()
        self.assertTrue(g.free(0, 0, .22))
        self.assertFalse(g.free(1.8, 0, .22))
        self.assertFalse(g.free(-2.01, 0))
        g.data[20*40+20] = -1
        self.assertFalse(g.free(0, 0))
        rotated = nav.Grid(NS(header=header(0), data=[0]*1600,
                              info=NS(width=40, height=40, resolution=.1,
                                      origin=pose(1, 3, math.pi/2))))
        self.assertEqual(rotated.cell(.65, 3.25), (2, 3))
        self.assertEqual(g.match(scan(9.), (0,0,0)), 1.)
        self.assertLess(g.match(scan(9.), (1.2,1.2,0)), .4)
        sparse = scan(9.)
        sparse.ranges = [float('nan'), float('inf'), 0.]*60
        self.assertEqual(g.match(sparse, (0,0,0)), 0.)

    def test_reject_latched_pose_and_repeated_scans(self):
        m = ready()
        m.reset(10.)
        m.estimate(estimate(9.99))
        self.assertIsNone(m.sigma)
        m.estimate(estimate(10.1))
        m.estimate(estimate(10.2))
        for _ in range(5):
            m.observe(scan(10.3), (0,0,0), (0,0,0), 10.3)
        self.assertEqual(m.matches, 1)
        m.estimate(estimate(10.4, float('nan')))
        self.assertIsNone(m.sigma)
        m = ready()
        m.observe(scan(10.5), (0,0,0), (0,0,0), 10.5)
        self.assertEqual(m.matches, 1)

    def test_recorded_n10_scans(self):
        # Use the first stationary scan as a reference, not a surveyed ground truth.
        g = nav.Grid(NS(header=header(0), data=[0]*400**2,
                        info=NS(width=400, height=400, resolution=.05, origin=pose(-10,-10))))
        with (ROOT/'calibration/t4.jsonl').open() as stream:
            rows = [r for r in map(json.loads, stream) if r[1] == 's' and r[0] < 0]
        ref = rows[0]
        for i, d in enumerate(ref[-1]):
            if 120 <= d < 8000:
                a = ref[3]+i*ref[4]
                x, y = g.cell(.03+math.cos(a)*.001*d, math.sin(a)*.001*d)
                g.data[x+400*y] = 100
        for row in rows[1:]:
            msg = NS(header=header(row[2],'laser_link'), angle_min=row[3], angle_increment=row[4],
                     range_min=.12, range_max=10., ranges=[.001*d for d in row[-1]])
            self.assertGreater(g.match(msg, (.03,0,0)), .9)
            self.assertLess(g.match(msg, (1.03,1.,.8)), .4)

    def test_stationary_amcl_and_freshness(self):
        m = ready()
        self.assertFalse(m.reason(10., 10., True))
        for i in range(1, 101):
            t = 10.+i*.1
            m.feedback(diag(1500+i*100), t)
            m.odom = t
            m.observe(scan(t), (0,0,0), (0,0,0), t)
            self.assertFalse(m.reason(t, t, True))
        self.assertIn('scan', m.reason(t, t+.5))
        m.estimate(estimate(t, .25))
        self.assertIn('uncertainty', m.reason(t, t))
        m.estimate(estimate(t+.01))
        m.feedback(diag(11500), t+.3)
        self.assertIn('chassis', m.reason(t+.3, t+.3))
        m.feedback(diag(100), t+.34)
        self.assertIsNone(m.seed)
        m = ready()
        m.feedback(diag(2000), 10.05)
        self.assertIsNone(m.seed)

    def test_diag(self):
        for old, bad in [('track=5', 'track=4'), ('wd=200/0', 'wd=200/1'), ('imu=2', 'imu=1'),
                         ('fault=0', 'fault=2'), ('M1=0/0', 'M1=0/inf')]:
            with self.assertRaises(ValueError):
                nav.diagnostic(diag(1234).replace(old, bad))
        self.assertFalse(nav.diagnostic(diag(1234).replace('0/0/0', '1/0/0'))[1])

    def test_drive_trace_keeps_command_and_feedback_separate(self):
        n = nav.Navigation.__new__(nav.Navigation)
        n.lock, n.monitor, n.sent = threading.RLock(), ready(), 10.
        m = n.monitor
        self.assertEqual(m.drive_status(10.), 'cmd=waiting')
        m.command = 10., (.048, 0., 0.)
        frame = (diag(1550).replace('V=0/', 'V=-0.048/').replace('ccr=0/0/0', 'ccr=0/-92/250')
                 .replace('M2=0/0/0/0', 'M2=-14.2/-0.8/-9.2%/-1 '))
        with patch.object(nav, 'clock', return_value=10.05):
            n.feedback(NS(data=frame))
        self.assertIn('cmd=0.048/0.000/0.000 V=-0.048/0/0 rpm=0/-0.8/0 ccr=0/-92/250',
                      m.drive_status(10.05))
        with patch.object(nav, 'clock', return_value=10.17):
            n.feedback(NS(data=diag(1650)))
        self.assertEqual(m.drive_status(10.17), 'cmd=waiting')
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/'logs'/'nav_drive_test.jsonl'
            nav.write_samples(str(path), m.samples)
            a, b = map(json.loads, path.read_text().splitlines())
            self.assertEqual(a['diag'], frame)
            self.assertEqual(a['command'], [.048, 0., 0.])
            self.assertIsNone(b['command'])
        m.command = 11., (0., 0., 0.)
        self.assertIn('feedback=stale', m.drive_status(11.))

    def test_serial_sync_invalidates_pose_even_with_short_mcu_gap(self):
        m = ready()
        m.feedback(diag(1550)+',bridge=sync',10.05)
        self.assertIsNone(m.seed)
        self.assertIsNone(m.idle_since)
        self.assertIn('reconnecting',m.reason(10.05,10.05))
        m.feedback(diag(1600),10.1)
        self.assertIn('scan/TF',m.reason(10.1,10.1))
        m.observe(scan(10.1),(0,0,0),(0,0,0),10.1)
        self.assertIn('2D Pose Estimate',m.reason(10.1,10.1))

    def test_velocity_gate_and_recovery(self):
        n = nav.Navigation.__new__(nav.Navigation)
        n.lock, n.monitor = threading.RLock(), ready()
        n.sent = n.last_motion = None
        n.tf_stamp = 9.9
        n.radius, n.connected = .10, True
        values, actions = [], []
        n.out = NS(publish=lambda cmd: values.append(cmd.linear.x), get_num_connections=lambda: 1)
        n.client = NS(send_goal=lambda goal: actions.append('sent'), get_state=lambda: 1,
                      cancel_goal=lambda: actions.append('cancel'))
        v = twist()
        v._connection_header = {'callerid': '/move_base'}
        v.linear.x = .48
        goal = NS(header=header(10), pose=pose(.5, .5))
        with patch.object(nav, 'clock', return_value=10), patch.object(nav.rospy, 'get_time',
                                                                      return_value=10, create=True):
            for bad in (NS(header=header(10), pose=pose(1.95,0)),
                        NS(header=header(6), pose=pose()), NS(header=header(10, 'odom'), pose=pose())):
                n.goal(bad)
            n.velocity(v)
            self.assertEqual((actions, values), ([], []))
            # A new object in a previously clear part of the saved map.
            n.monitor.matched_scan[0].ranges[0] = .50
            n.goal(NS(header=header(10), pose=pose(.50, .08)))
            self.assertIn('laser obstacle 0.080m', n.result)
            self.assertIsNone(n.sent)
            self.assertEqual(actions, [])
            n.goal(goal)
            n.velocity(v)
            self.assertEqual(n.monitor.command[1], (.48, 0., 0.))
            n.monitor.match_time = 9.4
            n.velocity(v)
            self.assertIsNone(n.monitor.command)
            n.monitor = ready()
            n.velocity(v)
            self.assertEqual(values, [.48, 0.])
            self.assertEqual(actions, ['sent', 'cancel'])
            n.goal(goal)
            n.velocity(v)
            n.last_motion -= .17
            n.velocity(v)
            self.assertEqual(values, [.48, 0., .48, 0.])
            n.goal(goal)
            n.velocity(v)
            n.feedback(NS(data=diag(50)))
            self.assertIsNone(n.sent)
            self.assertEqual(values[-1], 0.)
            self.assertEqual(actions, ['sent', 'cancel']*3)
            n.monitor = ready()
            n.tf_stamp = 9.4
            n.goal(goal)
            self.assertIn('stale map TF', n.result)
            n.tf_stamp = 9.9
            n.goal(goal)
            v._connection_header = {'callerid': '/other'}
            n.velocity(v)
            self.assertIsNone(n.sent)
            self.assertEqual(n.result, 'unexpected velocity publisher')

    def test_translation_limits_do_not_boost_slow_arcs_or_block_rotation(self):
        n = nav.Navigation.__new__(nav.Navigation)
        n.lock, n.monitor, n.sent = threading.RLock(), ready(), 10.
        n.last_motion, n.tf_stamp, n.connected = None, 9.9, True
        values = []
        n.out = NS(publish=lambda m: values.append((m.linear.x, m.linear.y, m.angular.z)),
                   get_num_connections=lambda: 1)
        n.client = NS(get_state=lambda: 1, cancel_goal=lambda: None)
        with patch.object(nav, 'clock', return_value=10.), patch.object(
                nav.rospy, 'get_time', return_value=10., create=True):
            for v in [(.048, 0., 0.), (.24, .24, .4), (0., 0., .5), (0., 0., 0.),
                      (-.40, 0., 0.), (.32, -.24, .1), (0., 1.5, 0.), (.9, -1.2, 0.),
                      (1.2, 1.2, 0.)]:
                msg = twist()
                msg._connection_header = {'callerid': '/move_base'}
                msg.linear.x, msg.linear.y, msg.angular.z = v
                n.velocity(msg)
                speed = math.hypot(*v[:2])
                self.assertEqual(values[-1], v if speed == 0 or .4 <= speed <= 1.5 else (0.,)*3)
        self.assertEqual(n.result, 'translation over limit')
        self.assertIsNone(n.sent)

    def test_n10_sweep_age_and_rx_timeout_are_independent(self):
        n = nav.Navigation.__new__(nav.Navigation)
        n.monitor, n.sent, n.tf_stamp, n.client = ready(), None, 9.95, None
        # N10 first ray at 9.739, received 134 ms later. Just before
        # the next sweep, the header is 261 ms old but RX is only 127 ms old.
        n.monitor.match_stamp, n.monitor.match_time = 9.739, 9.873
        with patch.object(nav, 'clock', return_value=10.), patch.object(
                nav.rospy, 'get_time', return_value=10., create=True):
            self.assertFalse(n.reason(starting=True))
            n.sent = 9.
            self.assertFalse(n.reason())
            n.monitor.match_time = 9.75
            self.assertIn('stale scan', n.reason())
            n.sent = None
            self.assertIn('stale scan', n.reason(starting=True))
            n.monitor.match_time, n.monitor.match_stamp = 9.99, 9.54
            self.assertEqual(n.reason(starting=True), 'invalid scan time')

    def test_tf_retry_and_duplicate_cannot_renew_scan(self):
        n = nav.Navigation.__new__(nav.Navigation)
        n.lock, n.monitor, n.tolerance = threading.RLock(), ready(), .5
        p = pose()
        transform = NS(header=header(10.55), transform=NS(
            translation=p.position, rotation=p.orientation))
        n.buffer = NS(lookup_transform=lambda *args: transform)
        msg = scan(9.95)
        with patch.object(nav.rospy, 'Time', return_value=None, create=True):
            with patch.object(nav, 'clock', return_value=10.07):
                n.laser(msg)
            n.check_scan(10.21)
            self.assertEqual(n.monitor.match_time, 10.07)
            with patch.object(nav, 'clock', return_value=10.22):
                n.laser(msg)
            n.check_scan(10.23)
            self.assertEqual(n.monitor.match_time, 10.07)
            transform.header = header(10.72)
            n.check_scan(10.24)
            self.assertAlmostEqual(n.tf_stamp, 10.22)
            self.assertEqual(n.monitor.match_time, 10.07)
        n.monitor.observe(scan(10.25), (0,0,0), (0,0,0), 10.35)
        self.assertEqual(n.monitor.matches, 1)

    @unittest.skipUnless(importlib.util.find_spec('yaml'), 'PyYAML needed for config parsing')
    def test_global_planner_and_radius(self):
        import yaml
        for launch in (CH/'launch/robot.launch', NAV/'launch/navigation.launch'):
            radius = ET.parse(str(launch)).find("arg[@name='radius']")
            self.assertEqual(radius.get('default'), '$(optenv ROBOT_RADIUS 0.10)')
        cfg = yaml.safe_load((NAV/'config/nav.yaml').read_text())
        for name in ('global_costmap', 'local_costmap'):
            self.assertEqual(cfg[name]['robot_radius'], '$(arg radius)')
            self.assertEqual(cfg[name]['inflation']['inflation_radius'], .10)
        self.assertEqual(cfg['base_global_planner'], 'global_planner/GlobalPlanner')
        self.assertTrue(cfg['GlobalPlanner']['use_grid_path'])
        self.assertTrue(cfg['GlobalPlanner']['old_navfn_behavior'])
        self.assertFalse(cfg['GlobalPlanner']['allow_unknown'])
        for name in ('navigation.rviz', 'robot.rviz'):
            manager = yaml.safe_load((NAV/'rviz'/name).read_text())['Visualization Manager']
            self.assertIn('/move_base/GlobalPlanner/plan',
                          [d.get('Topic') for d in manager['Displays'] if d['Class'] == 'rviz/Path'])

    @unittest.skipUnless(importlib.util.find_spec('yaml'), 'PyYAML needed for config parsing')
    def test_dwa_window_from_rest(self):
        import yaml
        cfg = yaml.safe_load((NAV/'config/nav.yaml').read_text())
        dwa = cfg['DWAPlannerROS']
        self.assertEqual(dwa['min_vel_trans'], nav.MIN_TRANS)
        self.assertGreater(dwa['min_vel_theta'], dwa['acc_lim_theta']/cfg['controller_frequency'])
        axes = []
        for axis in 'xy':
            edge = dwa['acc_lim_'+axis]/cfg['controller_frequency']
            count = dwa['v'+axis+'_samples']
            axes.append([edge*(2*i/(count-1)-1.) for i in range(count)])
        speeds = [math.hypot(x,y) for x in axes[0] for y in axes[1]]
        self.assertAlmostEqual(min(s for s in speeds if s >= nav.MIN_TRANS), .48)

    def test_bounds_and_routing(self):
        mod = read_module('dwa_bound')
        cfg = NS(min={'min_vel_y':-1.}, max={'max_vel_trans':.4,'max_vel_theta':2.})
        with patch.dict(os.environ, {}, clear=True):
            wide = NS(min={'min_vel_y':-math.inf}, max={'max_vel_trans':math.inf})
            self.assertEqual(mod.navigation_bound(wide,'max_vel_trans'), nav.MAX_TRANS)
            self.assertEqual(mod.navigation_bound(wide,'min_vel_y'), -nav.MAX_TRANS)
        with patch.dict(os.environ, NAV_SPEED='0.50', NAV_YAW_RATE='0.80'):
            self.assertEqual(mod.navigation_bound(cfg,'min_vel_y'), -.5)
            self.assertEqual(mod.navigation_bound(cfg,'max_vel_trans'), .4)
            self.assertEqual(mod.navigation_bound(cfg,'max_vel_theta'), .8)
            for bad in ('-1', '0', 'nan', 'inf', '0.47', '1.51'):
                os.environ['NAV_SPEED'] = bad
                with self.assertRaises(ValueError):
                    mod.navigation_bound(cfg, 'min_vel_y')
        tree = ET.parse(str(CH/'launch/robot.launch'))
        for node, topic in [('chassis','/navigation/cmd_vel'), ('move_base','/navigation/planner_cmd')]:
            if node == 'move_base':
                tree = ET.parse(str(NAV/'launch/navigation.launch'))
            target = tree.find(".//node[@name='%s']/remap[@from='/cmd_vel']" % node)
            self.assertEqual(target.get('to'), topic)
        with tempfile.TemporaryDirectory() as folder:
            nav_sim.prepare(folder)
            nodes = ET.parse(str(Path(folder)/'sim.launch')).findall('.//node')
            self.assertNotIn('chassis', [node.get('name') for node in nodes])
            self.assertNotIn('lslidar_driver', [node.get('pkg') for node in nodes])

    @unittest.skipUnless(importlib.util.find_spec('yaml'), 'PyYAML needed for map parsing')
    def test_map_selection(self):
        import nav_map
        with tempfile.TemporaryDirectory() as folder:
            with self.assertRaises(ValueError):
                nav_map.choose(folder, None)
            nav_sim.prepare(folder)
            site = Path(folder)/'site.yaml'
            room = Path(folder)/'room_20261225.yaml'
            for p in (site, room):
                p.write_bytes((Path(folder)/'room.yaml').read_bytes())
            os.utime(site, (1, 1))
            self.assertEqual(nav_map.choose(folder, None), str(room))
            self.assertEqual(nav_map.choose(folder, str(site)), str(site))
            room.write_text(room.read_text().replace('room.pgm','bad.pgm'))
            with self.assertRaises(ValueError):
                nav_map.choose(folder, None)
            self.assertEqual(nav_map.choose(folder, str(site)), str(site))
        self.assertTrue(nav_map.choose(str(ROOT/'calibration'), None).endswith('.yaml'))
