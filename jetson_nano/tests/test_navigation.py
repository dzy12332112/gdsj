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
                'actionlib_msgs.msg': NS(GoalStatus=NS(PENDING=0, ACTIVE=1, PREEMPTED=2, SUCCEEDED=3, ABORTED=4, RECALLED=8)),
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


class EscapeTests(unittest.TestCase):
    def setUp(self):
        n = self.n = nav.Navigation.__new__(nav.Navigation)
        n.lock, n.monitor, n.sent = threading.RLock(), ready(), 9.5
        n.radius, n.last_motion, n.last_status = .10, None, 10.
        n.monitor.grid.match = lambda *args: .95
        n.connected, n.max_trans, n.max_yaw = True, .70, .60
        n.check_scan = lambda t: None
        n.monitor.goal_xy = (1.5, 0.)
        n.result = 'active'
        self.values, self.actions = [], []
        n.out = NS(publish=lambda v: self.values.append((v.linear.x, v.linear.y, v.angular.z)),
                   get_num_connections=lambda: 1)
        n.client = NS(get_state=lambda: 1, cancel_goal=lambda: self.actions.append('cancel'))
        n.status = NS(publish=lambda msg: None)
        self.plan = twist()
        self.plan.linear.x = .7
        self.plan._connection_header = {'callerid': '/move_base'}

    def step(self, t, obstacle=0, rear=None, yaw=0., fresh=True):
        n, m = self.n, self.n.monitor
        m.odom = m.diag = n.tf_stamp = t
        if fresh:
            s = scan(t)
            if obstacle is not None:
                s.ranges[obstacle:obstacle+2] = [.20, .21]
            if rear is not None:
                if getattr(self, 'wide', False):
                    s.ranges[45:136] = [rear]*91
                else:
                    s.ranges[80:101] = [rear]*21
            base = (getattr(self, 'x', 0.), 0., yaw)
            m.observe(s, base, base, t)
        with patch.object(nav, 'clock', return_value=t), patch.object(
                nav.rospy, 'get_time', return_value=t, create=True):
            n.tick()
            n.velocity(self.plan)
        return self.values[-1]

    def alignment_step(self, i, score, estimate_now=False):
        t = 10.+i*.1
        m = self.n.monitor
        m.grid.match = lambda *args: score
        if estimate_now:
            m.estimate(estimate(t))
        with patch.object(nav.rospy, 'Time', NS(now=lambda: t), create=True):
            return self.step(t, None)

    def test_abort_reports_target_and_planner_reason_and_stops(self):
        n = self.n
        n.client.get_state = lambda: nav.GoalStatus.ABORTED
        n.client.get_goal_status_text = lambda: 'No valid plan\nfound'
        n.monitor.goal_xy = (.06666663, .03333348)
        self.assertEqual(self.step(10., None), (0., 0., 0.))
        self.assertEqual(n.result, 'ended (4) goal=(0.067,0.033) No valid plan found')
        self.assertIsNone(n.sent)
        self.assertFalse(self.actions)

    def parked_scan(self, i, score=.36, x=0., var=.0004, update=True):
        m = self.n.monitor
        t = 10.+i*.1
        m.odom = m.diag = self.n.tf_stamp = t
        if update:
            m.estimate(estimate(t, var))
        m.grid.match = lambda *args: score
        m.observe(scan(t), (x,0,0), (x,0,0), t)
        return m.reason(t, t, starting=m.goal_xy is None)

    def test_stable_departure_through_goal_and_velocity_gate(self):
        n = self.n
        n.stop('arrived')
        n.client.send_goal = lambda goal: self.actions.append('sent')
        for i, score in enumerate([.36,.36,.34,.37,.36,.38,.35,.37]):
            reason = self.parked_scan(i, score)
            self.assertEqual(reason, 'check laser/map alignment' if i < 7 else '')
        with patch.object(nav, 'clock', return_value=10.7), patch.object(
                nav.rospy, 'get_time', return_value=10.7, create=True):
            n.monitor.matched_scan[0].ranges[0] = .50
            n.goal(NS(header=header(10.7), pose=pose(.50, .08)))
            self.assertIn('laser obstacle', n.result)
            n.goal(NS(header=header(10.7), pose=pose(1., 1.)))
        self.assertTrue(n.monitor.limited_start)
        self.assertIn('sent', self.actions)
        self.assertEqual(self.alignment_step(8, .36), (.48,0.,0.))
        self.assertEqual(self.alignment_step(9, .34), (.48,0.,0.))
        for i in range(10,13):
            self.alignment_step(i, .65)
        self.assertFalse(n.monitor.limited_start)
        self.assertIsNone(n.monitor.hold_since)

    def test_weak_start_requires_prior_lock_fresh_estimate_and_stable_pose(self):
        for cause in ('initial','stale','uncertain','drift','low','gap','lost'):
            self.n.monitor = m = ready()
            if cause == 'initial':
                m.reset_start()
            for i in range(12):
                score = .34 if cause == 'low' else .36
                if cause == 'lost' and i == 0:
                    score = .15
                reason = self.parked_scan(i+3 if cause == 'gap' and i >= 6 else i,
                                          score, .02*i if cause == 'drift' else 0.,
                                          .01 if cause == 'uncertain' else .0004,
                                          cause != 'stale' or i == 0)
            self.assertEqual(reason, 'check laser/map alignment', cause)

    def test_limited_start_expires_or_pauses_on_bad_scan(self):
        for cause in ('distance','time','score','covariance'):
            self.n.monitor = m = ready()
            for i in range(8):
                self.parked_scan(i)
            m.goal_xy, m.limited_start = (1., 1.), True
            m.start_motion = 7.7 if cause == 'time' else 10.7
            reason = self.parked_scan(8, .31 if cause == 'score' else .36,
                                      .61 if cause == 'distance' else 0.,
                                      .01 if cause == 'covariance' else .0004)
            self.assertEqual(reason, nav.HOLD_REASON, cause)


    def test_manual_override_during_alignment_drops_saved_goal(self):
        self.alignment_step(0, .12)
        self.n.manual(None)
        for i in range(1, 10):
            self.assertEqual(self.alignment_step(i, .8, True), (0.,0.,0.))
        self.assertIsNone(self.n.saved_goal)
        self.assertIsNone(self.n.sent)





    def test_passing_close_by_and_stationary_without_commands(self):
        for i in range(10):
            self.x = i*.04
            self.assertGreater(self.step(10.+i*.1)[0], 0.)
        self.assertIsNone(self.n.monitor.escape)
        self.plan.linear.x = 0.
        self.x = .42
        for i in range(10):
            self.assertEqual(self.step(11.+i*.1), (0., 0., 0.))
        self.assertIsNone(self.n.monitor.escape)

    def test_viewer_process_identity(self):
        import io
        files = {'owners': '12 1000\n13 2000\n',
                 '/proc/12/stat': '12 (bash) S ' + '0 '*18 + '1000 0',
                 '/proc/13/stat': '13 (rviz) S ' + '0 '*18 + '2000 0'}
        with patch.dict(os.environ, OMNI_NAV_VIEWER='owners'), patch(
                'builtins.open', side_effect=lambda path: io.StringIO(files[path])):
            self.assertTrue(nav.viewer_alive())
            files['/proc/13/stat'] = files['/proc/13/stat'].replace('2000', '3000')
            self.assertFalse(nav.viewer_alive())
            files['owners'] = ''
            self.assertFalse(nav.viewer_alive())


class NavigationTests(unittest.TestCase):
    def test_amcl_only_waits_for_map_before_accepting_initial_pose(self):
        n = nav.Navigation.__new__(nav.Navigation)
        n.client = None
        n.monitor = nav.Monitor(.4, .25, .30)
        with patch.object(nav.rospy, 'get_time', return_value=10., create=True):
            self.assertEqual(n.reason(starting=True), 'waiting for map')
            n.monitor.grid = grid()
            self.assertEqual(n.reason(starting=True), 'set 2D Pose Estimate')
            n.monitor = ready()
            self.assertEqual(n.reason(starting=True), '')

    def test_mapping_status_reads_chassis_fields(self):
        messages = [NS(info=NS(width=40, height=40, resolution=.1)), scan(9.), NS(), NS(data=diag(10))]
        with patch.dict(sys.modules, modules), patch('builtins.print') as output:
            check = read_module('mapping_status')
            with patch.object(check.rospy, 'init_node', create=True), \
                    patch.object(check.rospy, 'wait_for_message', side_effect=messages, create=True):
                check.check(False)
            output.assert_any_call('imu=2  PWM=0/0/0  side=0  track=5')

    def test_n10_deskew_uses_reverse_order_and_odom_not_map_jumps(self):
        g = nav.Grid(NS(header=header(0), data=[0]*400**2,
                        info=NS(width=400, height=400, resolution=.05, origin=pose(-10,-10))))
        s = NS(header=header(10., 'laser_link'), angle_min=0., angle_increment=math.pi/280,
               time_increment=.125/560, scan_time=.125, range_min=.12, range_max=10., ranges=[])
        for i in range(561):
            f = 1-i/560.
            a = i*math.pi/280 + .075*f
            c, b = math.cos(a), math.sin(a)
            d = min((5.-math.copysign(.08*f,c))/max(abs(c),1e-8), 5./max(abs(b),1e-8))
            s.ranges.append(d)
            x,y = g.cell(.08*f+d*c, d*b)
            g.data[x+400*y] = 100
        n = nav.Navigation.__new__(nav.Navigation)
        def lookup(parent, child, stamp):
            self.assertEqual((parent, child), ('odom','laser_link'))
            end = stamp is None
            p = pose(0., .08 if end else 0., math.pi/2 + (.075 if end else 0.))
            return NS(header=header(10.125 if end else 10.),
                      transform=NS(translation=p.position, rotation=p.orientation))
        n.buffer = NS(lookup_transform=lookup)
        with patch.object(nav.rospy, 'Time', return_value=None, create=True):
            motion = n.scan_motion(s, (0,0,0))
            s.scan_time = .3
            self.assertIsNone(n.scan_motion(s, (0,0,0)))
        self.assertAlmostEqual(motion[0], .08)
        self.assertAlmostEqual(motion[2], .075)
        self.assertLess(g.match(s, (0,0,0)), .9)
        self.assertGreater(g.match(s, (0,0,0), motion), .99)
        self.assertAlmostEqual(nav.sweep_motion((0,0,0), (0,0,3.13), (0,0,-3.13), .125)[2],
                               2*math.pi-6.26)
        self.assertIsNone(nav.sweep_motion((0,0,0), (0,0,0), (1,0,0), .125))

    def test_incident_velocity_limits(self):
        def limit(v, last=None, score=1., yaw=.60):
            return nav.bounded_velocity(v, last, 10., .70, yaw, score, .40, 1.5)[0]
        diagonal = (1.2853, .7546, .6)
        self.assertAlmostEqual(math.hypot(*limit(diagonal)[:2]), .48)
        last = 9.92, (.48, 0., 0.)
        self.assertAlmostEqual(math.hypot(*limit(diagonal, last)[:2]), .524)
        self.assertAlmostEqual(math.hypot(*limit(diagonal, last, .47)[:2]), .48)
        self.assertAlmostEqual(limit((1.4,0.,0.), (9.92,(.70,0.,0.)), .55)[0], .59)
        self.assertAlmostEqual(limit((0.,0.,-2.2707))[2], -.60)
        self.assertAlmostEqual(limit((0.,0.,1.164), yaw=.35)[2], .35)
        self.assertEqual(limit((.41,0.,1.164)), (0.,0.,0.))
        self.assertEqual(limit((0.,0.,0.), last), (0.,0.,0.))
        self.assertEqual(limit((1.,0.,0.), (9.99,(0.,0.,.5)))[0], .48)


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


    def test_drive_trace_keeps_command_and_feedback_separate(self):
        n = nav.Navigation.__new__(nav.Navigation)
        n.lock, n.monitor, n.sent = threading.RLock(), ready(), 10.
        n.result = 'active'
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
            self.assertEqual((a['match'], a['streak'], a['scan_stamp']), (1., 3, 9.9))
            self.assertEqual(a['pose'], [0., 0., 0.])
            self.assertIsNone(b['command'])
        m.command = 11., (0., 0., 0.)
        self.assertIn('feedback=stale', m.drive_status(11.))

    def test_finished_action_releases_goal_lifecycle(self):
        n = nav.Navigation.__new__(nav.Navigation)
        n.lock, n.monitor, n.sent = threading.RLock(), ready(), 10.
        n.radius, n.last_motion, n.last_status = .10, None, 10.
        n.result = 'active'
        n.check_scan = lambda _stamp: None
        values, actions = [], []
        n.out = NS(publish=lambda m: values.append((m.linear.x, m.linear.y, m.angular.z)),
                   get_num_connections=lambda: 1)
        n.client = NS(get_state=lambda: nav.GoalStatus.ABORTED,
                      get_goal_status_text=lambda: 'No valid plan\nfound',
                      cancel_goal=lambda: actions.append('cancel'))
        n.monitor.goal_xy = (.06666663, .03333348)
        with patch.object(nav, 'clock', return_value=10.), patch.object(
                nav.rospy, 'get_time', return_value=10., create=True):
            n.tick()
        self.assertEqual(values, [(0., 0., 0.)])
        self.assertEqual(n.result, 'ended (4) goal=(0.067,0.033) No valid plan found')
        self.assertIsNone(n.sent)
        self.assertEqual(actions, [])


    def test_approach_curve(self):
        caps = [nav.approach_limit(i/100., .20) for i in range(301)]
        self.assertEqual(caps, sorted(caps))
        self.assertEqual(caps[0], nav.MIN_TRANS)
        self.assertAlmostEqual(caps[34], nav.MIN_TRANS)
        self.assertEqual(caps[200], nav.MAX_TRANS)
        self.assertLess(nav.approach_limit(1., .40), caps[100])
        for i in range(35, 177):
            speed = caps[i]
            self.assertAlmostEqual(.20 + .35*speed + (speed**2 - .40**2)/2, i/100.)

    def test_approach_with_delayed_scans(self):
        # Ideal tracking, 80 ms commands and 125 ms laser sweeps. Check
        # the command reaching the 10 cm XY tolerance, not physical braking.
        for start in (.28, .50, 1., 1.5, 2., 3.):
            for cruise in (.48, .50, .75, 1., 1.5):
                for delay in (125, 175, 225):
                    for phase in range(0, 125, 5):
                        remaining = [start] * 500
                        for t in range(0, 10000, 80):
                            age = delay + (t+phase) % 125
                            limit = nav.approach_limit(remaining[-1-age], age*.001)
                            speed = min(cruise, limit)
                            d = remaining[-1]
                            remaining.extend(d-speed*dt*.001 for dt in range(1, 81))
                            if remaining[-1] <= .10:
                                break
                        self.assertLessEqual(remaining[-1], .10)
                        self.assertAlmostEqual(speed, nav.MIN_TRANS)

    def test_navigation_slows_before_goal_and_never_delays_zero(self):
        n = nav.Navigation.__new__(nav.Navigation)
        n.max_trans, n.max_yaw = 1.50, .60
        n.lock, n.monitor, n.sent = threading.RLock(), ready(), None
        n.last_motion, n.tf_stamp, n.connected, n.radius = None, 9.9, True, .10
        values = []
        n.out = NS(publish=lambda m: values.append((m.linear.x, m.linear.y, m.angular.z)),
                   get_num_connections=lambda: 1)
        n.client = NS(send_goal=lambda goal: None, get_state=lambda: 1, cancel_goal=lambda: None)
        def drive(x, y, w):
            msg = twist()
            msg._connection_header = {'callerid': '/move_base'}
            msg.linear.x, msg.linear.y, msg.angular.z = x, y, w
            n.velocity(msg)
            self.assertEqual((msg.linear.x, msg.linear.y, msg.angular.z), (x, y, w))
            self.assertEqual(values[-1], n.monitor.command[1])
            return values[-1]
        with patch.object(nav, 'clock', return_value=10.), patch.object(
                nav.rospy, 'get_time', return_value=10., create=True):
            n.goal(NS(header=header(10), pose=pose(.60, -.80)))
            self.assertEqual(n.monitor.goal_xy, (.60, -.80))
            self.assertEqual(drive(.48, 0., 0.), (.48, 0., 0.))
            n.monitor.command = 9.95, (.9, -1.2, .45)
            for d in (1., .7, .50, .25, .12):
                n.monitor.position = (.60*(1-d), -.80*(1-d), 0.)
                cap = nav.approach_limit(d, .1)
                x, y, w = drive(.9, -1.2, .45)
                self.assertAlmostEqual(math.hypot(x, y), cap)
                self.assertAlmostEqual(x, .60*cap)
                self.assertAlmostEqual(y, -.80*cap)
                self.assertAlmostEqual(w, .30*cap)
                self.assertIn('approach', n.result)
            self.assertEqual(drive(0., 0., 0.), (0., 0., 0.))
            self.assertIsNone(n.last_motion)
            self.assertEqual(drive(0., 0., -.5), (0., 0., -.5))
            self.assertEqual(drive(.2, 0., .5), (0., 0., 0.))
            self.assertAlmostEqual(drive(-1.5, 0., 0.)[0], -.40)
            n.cancel(None)
            self.assertEqual(values[-1], (0., 0., 0.))
            self.assertIsNone(n.monitor.goal_xy)
            n.monitor.position = (0., 0., 0.)
            n.goal(NS(header=header(10), pose=pose(1.4, 1.4)))
            self.assertEqual(drive(1.5, 0., 0.), (.48, 0., 0.))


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
    def test_dwa_window_from_rest(self):
        import yaml
        cfg = yaml.safe_load((NAV/'config/nav.yaml').read_text(encoding='utf8'))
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
            self.assertEqual(mod.navigation_bound(wide,'max_vel_trans'), .70)
            self.assertEqual(mod.navigation_bound(wide,'min_vel_y'), -.70)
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
