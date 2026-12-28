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

    def test_jitter_is_limited_but_does_not_drop_goal(self):
        for i, score in enumerate([.37,.40,.42,.41,.39,.41,.38,.40]):
            self.assertEqual(self.alignment_step(i, score), (.48, 0., 0.))
        self.assertEqual(self.actions, [])
        self.assertEqual(self.alignment_step(8, .38), (0., 0., 0.))
        self.assertEqual(self.actions, ['cancel'])
        self.assertIsNotNone(self.n.sent)

    def test_wait_and_replan_once_after_stationary_amcl(self):
        n = self.n
        n.saved_goal = NS(target_pose=NS(header=header(9.5), pose=pose(1.5,0.,.6)))
        n.client.send_goal = lambda goal: self.actions.append(goal)
        self.assertEqual(self.alignment_step(0,.34), (0.,0.,0.))
        n.client.get_state = lambda: nav.GoalStatus.PREEMPTED
        for i in range(1, 61):
            self.assertEqual(self.alignment_step(i, .12), (0.,0.,0.))
        self.assertEqual(n.result, nav.HOLD_REASON)
        for i in range(61, 65):
            self.alignment_step(i, .60)
        self.assertEqual(self.actions, ['cancel'])
        self.alignment_step(65, .38, True)
        self.alignment_step(66, .60)
        self.alignment_step(67, .60)
        self.assertEqual(self.actions, ['cancel'])
        self.alignment_step(68, .60)
        self.assertEqual(self.actions, ['cancel', n.saved_goal])
        self.assertAlmostEqual(n.saved_goal.target_pose.header.stamp, 16.8)
        self.assertAlmostEqual(nav.pose_xyh(n.saved_goal.target_pose.pose)[2], .6)
        self.assertTrue(all(v == (0.,0.,0.) for v in self.values))
        n.client.get_state = lambda: nav.GoalStatus.ACTIVE
        self.assertEqual(self.alignment_step(69, .60), (.48,0.,0.))
        self.assertEqual(len(self.actions), 2)

    def test_measured_amcl_spike_holds_then_replans(self):
        n = self.n
        n.saved_goal = NS(target_pose=NS(header=header(9.5), pose=pose(1.5)))
        n.client.send_goal = lambda goal: self.actions.append('resumed')
        self.alignment_step(0, .22)
        n.monitor.sigma = (1.081, .623, .360)
        for i in range(1, 12):
            self.assertEqual(self.alignment_step(i, .18 if i < 6 else .91), (0.,0.,0.))
        self.assertIsNotNone(n.sent)
        self.assertEqual(self.actions, ['cancel'])
        for i in range(12, 15):
            self.alignment_step(i, .92, True)
        self.assertEqual(self.actions, ['cancel', 'resumed'])

    def test_rejected_odom_holds_instead_of_dropping_goal(self):
        m = self.n.monitor
        m.feedback(diag(1550)+',odom_rejected=1', 10.)
        self.assertEqual(m.reason(10.,10.), nav.HOLD_REASON)
        self.assertIsNone(m.idle_since)
        self.assertEqual(m.matches, 0)

    def test_manual_override_during_alignment_drops_saved_goal(self):
        self.alignment_step(0, .12)
        self.n.manual(None)
        for i in range(1, 10):
            self.assertEqual(self.alignment_step(i, .8, True), (0.,0.,0.))
        self.assertIsNone(self.n.saved_goal)
        self.assertIsNone(self.n.sent)

    def test_scan_loss_or_fault_during_hold_prevents_restart(self):
        for cause in ('scan', 'fault', 'cancel'):
            self.setUp()
            self.n.saved_goal = NS(target_pose=NS(header=header(9.5), pose=pose(1.5)))
            self.alignment_step(0, .20)
            if cause == 'scan':
                self.step(10.3, None, fresh=False)
            elif cause == 'fault':
                self.n.monitor.fault = 'fault=1'
                self.alignment_step(1, .50)
                self.n.monitor.fault = ''
            else:
                with patch.object(nav, 'TriggerResponse', lambda *args: args):
                    self.n.cancel(None)
            self.assertIsNone(self.n.saved_goal)
            self.assertIsNone(self.n.sent)
            for i in range(4, 12):
                self.assertEqual(self.alignment_step(i, .85, True), (0.,0.,0.))

    def test_blocked_goal_after_alignment(self):
        self.alignment_step(0, .12)
        self.n.monitor.grid.data[20*40+35] = 100
        for i in range(1, 10):
            self.alignment_step(i, .8, True)
        self.assertIsNone(self.n.sent)
        self.assertIn('goal obstructed', self.n.result)

    def stall(self, start, **kwargs):
        if start < 10.:
            self.n.monitor.match_stamp = self.n.monitor.match_time = start-.1
        for i in range(5):
            self.step(start+i*.1, **kwargs)

    def start(self, **kwargs):
        self.stall(9.5, **kwargs)
        for t in (10., 10.1, 10.2):
            self.assertEqual(self.step(t, **kwargs), (0., 0., 0.))
        return self.step(10.3, **kwargs)

    def test_back_away_from_mapped_wall_and_resume_once(self):
        self.n.monitor.grid.data[20*40+22] = 100
        self.assertEqual(self.start(), (-.4, 0., 0.))
        for t in (10.4, 10.5, 10.6):
            self.assertEqual(self.step(t, None), (-.4, 0., 0.))
        self.x = -.10
        for t in (10.64, 10.75, 10.85):
            self.assertEqual(self.step(t, None), (0., 0., 0.))
        self.assertEqual(self.step(10.95, None), (.48, 0., 0.))
        self.assertEqual(self.actions, [])
        self.stall(11.05)
        self.assertEqual(self.values[-1], (0., 0., 0.))
        self.assertEqual(self.actions, ['cancel'])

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

    def test_viewer_loss_cancels_without_exiting_and_can_reconnect(self):
        self.start()
        with patch.dict(os.environ, OMNI_NAV_VIEWER='missing-viewer'):
            self.assertEqual(self.step(10.4), (0., 0., 0.))
            self.assertEqual(self.n.result, 'viewer disconnected')
        self.assertIsNone(self.n.sent)
        with patch.object(nav, 'clock', return_value=10.41), patch.object(
                nav.rospy, 'get_time', return_value=10.41, create=True):
            self.n.client.send_goal = lambda goal: self.actions.append('sent')
            self.n.goal(NS(header=header(10.41), pose=pose(.5, .5)))
        self.assertEqual(self.actions, ['cancel', 'sent'])

    def test_dwa_zero_after_contact(self):
        self.step(10.)
        self.step(10.1)
        self.step(10.2)
        self.plan.linear.x = 0.
        for i in range(3, 9):
            self.step(10.+i*.1)
        self.assertEqual(self.values[-1], (-.4, 0., 0.))

    def test_lost_contact_during_braking_does_not_resume(self):
        self.stall(9.5)
        self.step(10.)
        for t in (10.1, 10.2, 10.3):
            self.assertEqual(self.step(t, None), (0., 0., 0.))
        self.assertIsNone(self.n.sent)

    def test_no_displacement_does_not_resume(self):
        self.start()
        for t in (10.4, 10.5, 10.6, 10.7, 10.8, 10.9, 11.):
            self.step(t, None)
        self.assertIn('displacement', self.n.result)
        self.assertIsNone(self.n.sent)

    def test_side_contact_rotated_base_and_manual_stop(self):
        vx, vy, wz = self.start(obstacle=45, yaw=math.pi/2)
        self.assertAlmostEqual(vx, 0.)
        self.assertAlmostEqual(vy, -.4)
        self.assertEqual(wz, 0.)
        self.n.manual(None)
        self.assertEqual(self.values[-1], (0., 0., 0.))
        self.assertIsNone(self.n.monitor.escape)
        self.assertIsNone(self.n.sent)

    def test_diagonal_escape_around_rear_obstacle(self):
        vx, vy, wz = self.start(rear=.32)
        self.assertLess(vx, 0.)
        self.assertGreater(abs(vy), .1)
        self.assertAlmostEqual(math.hypot(vx, vy), nav.MIN_TRANS)
        self.assertEqual(wz, 0.)

    def test_blocked_or_blind(self):
        for rear in (.32, float('inf')):
            self.setUp()
            self.wide = True
            self.assertEqual(self.start(rear=rear), (0., 0., 0.))
            self.assertIn('blocked', self.n.result)
            self.assertIsNone(self.n.sent)

    def test_unknown_map(self):
        for j in range(40):
            self.n.monitor.grid.data[j*40+17] = -1
        self.assertEqual(self.start(), (0., 0., 0.))
        self.assertIn('blocked', self.n.result)

    def test_new_obstacle_interrupts_escape(self):
        self.start()
        self.assertEqual(self.step(10.4, rear=.32), (0., 0., 0.))
        self.assertIsNone(self.n.sent)

    def test_stale_scan_interrupts_escape(self):
        self.start()
        for t in (10.4, 10.5, 10.56):
            self.step(t, fresh=False)
        self.assertEqual(self.values[-1], (0., 0., 0.))
        self.assertEqual(self.n.result, 'stale scan/TF')


class NavigationTests(unittest.TestCase):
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

    def test_alignment_pause_cannot_mask_faults(self):
        for cause in ('invalid cell','scan gap','stale TF','stale feedback'):
            m = ready()
            m.goal_xy = (1.,0.)
            def observe(t, score):
                m.grid.match = lambda *a: score
                m.odom = m.diag = t
                m.observe(scan(t), (0,0,0), (0,0,0), t)
            observe(10., .34)
            self.assertEqual(m.reason(10.,10.), nav.HOLD_REASON)
            if cause == 'invalid cell':
                m.grid.data[20*40+20] = -1
                observe(10.1, .55)
                self.assertEqual(m.reason(10.1,10.1), 'check laser/map alignment')
            elif cause == 'scan gap':
                observe(10.25, .55)
                self.assertEqual(m.reason(10.25,10.25), 'check laser/map alignment')
            elif cause == 'stale feedback':
                m.diag = 9.5
                self.assertEqual(m.reason(10.,10.), 'stale chassis')
            else:
                n = nav.Navigation.__new__(nav.Navigation)
                n.monitor, n.tf_stamp, n.client = m, 9.5, None
                with patch.object(nav, 'clock', return_value=10.), patch.object(
                        nav.rospy, 'get_time', return_value=10., create=True):
                    self.assertEqual(n.reason(), 'stale map TF')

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

    def test_wheel_response_faults_still_block_navigation(self):
        for code in (4, 5, 6):
            fault = 'fault=%d' % code
            with self.assertRaisesRegex(ValueError, fault + ' M%d ' % (code - 3)):
                nav.diagnostic(diag(1234).replace('fault=0', fault))
            m = ready()
            m.feedback(diag(1550).replace('fault=0', fault)+',bridge=sync',10.05)
            self.assertIn(fault + ' M%d ' % (code - 3), m.fault)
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

    def test_serial_sync_invalidates_pose_even_with_short_mcu_gap(self):
        m = ready()
        m.feedback(diag(1550)+',bridge=sync',10.05)
        self.assertIsNone(m.seed)
        self.assertIsNone(m.idle_since)
        self.assertIn('reconnecting',m.reason(10.05,10.05))
        m.feedback(diag(1575)+',bridge=sync,sync_reason=fault=6',10.07)
        self.assertIn('fault=6',m.reason(10.07,10.07))
        m.feedback(diag(1600),10.1)
        self.assertIn('scan/TF',m.reason(10.1,10.1))
        m.observe(scan(10.1),(0,0,0),(0,0,0),10.1)
        self.assertIn('2D Pose Estimate',m.reason(10.1,10.1))

    def test_velocity_gate_and_recovery(self):
        n = nav.Navigation.__new__(nav.Navigation)
        n.max_trans, n.max_yaw = .70, .60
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
        n.max_trans, n.max_yaw = 1.50, .60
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
                # Already cruising, so this isolates absolute speed checks from launch.
                n.monitor.command = 9.95, v
                n.velocity(msg)
                speed = math.hypot(*v[:2])
                self.assertEqual(values[-1], v if speed == 0 or .4 <= speed <= 1.5 else (0.,)*3)
        self.assertEqual(n.result, 'translation over limit')
        self.assertIsNone(n.sent)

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
        tree = ET.parse(str(NAV/'launch/navigation.launch'))
        for launch in (ET.parse(str(CH/'launch/robot.launch')), tree):
            radius = launch.find("arg[@name='radius']")
            self.assertEqual(radius.get('default'), '$(optenv ROBOT_RADIUS 0.10)')
        cfg = yaml.safe_load((NAV/'config/nav.yaml').read_text(encoding='utf8'))
        for node in tree.findall('node'):
            self.assertEqual(node.get('respawn'), 'true')
            self.assertNotEqual(node.get('required'), 'true')
        planner = tree.find("node[@name='move_base']")
        self.assertEqual(planner.find('rosparam').get('subst_value', 'false'), 'false')
        for name in ('global_costmap', 'local_costmap'):
            radius = planner.find("param[@name='%s/robot_radius']" % name)
            self.assertEqual(radius.get('value'), '$(arg radius)')
            self.assertEqual(radius.get('type'), 'double')
            self.assertNotIn('robot_radius', cfg[name])
            self.assertEqual(cfg[name]['inflation']['inflation_radius'], .10)
            displays = yaml.safe_load((NAV/'rviz/navigation.rviz').read_text())['Visualization Manager']['Displays']
            self.assertTrue(any(d.get('Topic') == '/move_base/'+name+'/costmap' and
                                d.get('Color Scheme') == 'costmap' and d['Enabled']
                                for d in displays))
        self.assertEqual(cfg['base_global_planner'], 'global_planner/GlobalPlanner')
        self.assertTrue(cfg['GlobalPlanner']['use_grid_path'])
        self.assertTrue(cfg['GlobalPlanner']['old_navfn_behavior'])
        self.assertFalse(cfg['GlobalPlanner']['allow_unknown'])
        self.assertFalse(cfg['recovery_behavior_enabled'])
        self.assertFalse(cfg['clearing_rotation_allowed'])
        self.assertEqual([p['type'] for p in cfg['global_costmap']['plugins']],
                         ['costmap_2d::StaticLayer', 'costmap_2d::InflationLayer'])
        self.assertNotIn('obstacles', cfg['global_costmap'])
        for name in ('navigation.rviz', 'robot.rviz'):
            manager = yaml.safe_load((NAV/'rviz'/name).read_text())['Visualization Manager']
            self.assertIn('/move_base/GlobalPlanner/plan',
                          [d.get('Topic') for d in manager['Displays'] if d['Class'] == 'rviz/Path'])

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
